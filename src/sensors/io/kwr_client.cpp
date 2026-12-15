#include "io/kwr_client.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/timerfd.h>
#include <unistd.h>

#include "io/net.hpp"
#include "io/tcp_diag.hpp"

namespace tase::io {

namespace {
constexpr unsigned char kStart[4] = {0x48, 0xaa, 0x0d, 0x0a};
constexpr unsigned char kStop[4] = {0x43, 0xaa, 0x0d, 0x0a};
constexpr std::size_t kFrameBytes = 28;

float little_float(const unsigned char* p) noexcept {
  const std::uint32_t bits = std::uint32_t(p[0]) | (std::uint32_t(p[1]) << 8) | (std::uint32_t(p[2]) << 16) |
                             (std::uint32_t(p[3]) << 24);
  float v;
  std::memcpy(&v, &bits, sizeof(v));
  return v;
}
}

const char* to_string(KwrFault f) noexcept {
  switch (f) {
    case KwrFault::None: return "none";
    case KwrFault::Setup: return "setup";
    case KwrFault::StartSend: return "start_send";
    case KwrFault::Receive: return "receive";
    case KwrFault::Disconnected: return "disconnected";
    case KwrFault::InitialTimeout: return "initial_timeout";
    case KwrFault::Ack: return "ack";
    case KwrFault::StopSend: return "stop_send";
    case KwrFault::Overflow: return "overflow";
    case KwrFault::NonFinite: return "nonfinite_frame";
    case KwrFault::StaleChunk: return "stale_chunk";
    case KwrFault::BadClock: return "bad_kernel_clock";
  }
  return "?";
}

KwrClient::~KwrClient() { stop(); }

void KwrClient::latch(KwrFault f) noexcept {
  if (fault_ == KwrFault::None) fault_ = f;
}

bool KwrClient::setup_socket(std::string* err) {
  const int one = 1, zero = 0;
  if (!set_nonblocking(fd_, true) || ::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one)) != 0 ||
      ::setsockopt(fd_, IPPROTO_TCP, TCP_QUICKACK, &zero, sizeof(zero)) != 0) {
    if (err) *err = std::string("KWR socket options: ") + std::strerror(errno);
    return false;
  }

  stamps_enabled_ = enable_kernel_timestamps(fd_);
  tfd_ = ::timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK | TFD_CLOEXEC);
  if (tfd_ < 0) {
    if (err) *err = std::string("KWR timerfd: ") + std::strerror(errno);
    return false;
  }
  return true;
}

bool KwrClient::open(const KwrConfig& cfg, std::string* err) {
  stop();
  const int fd = tcp_connect(cfg.host, cfg.port, cfg.connect_timeout_ms, err);
  if (fd < 0) return false;
  return adopt(fd, cfg, err);
}

bool KwrClient::adopt(int connected_fd, const KwrConfig& cfg, std::string* err) {
  if (fd_ >= 0) stop();
  cfg_ = cfg;
  fd_ = connected_fd;
  fault_ = KwrFault::None;
  stats_ = {};
  ack_trace_count_ = 0;
  dropped_at_last_frame_ = 0;
  started_ = peer_eof_ = has_frame_ = false;
  begun_ = last_receipt_ = pending_ack_ = last_kick_ = deadline_ = armed_ = -1;
  rx_len_ = n_frames_ = 0;
  recv_kernel_ns_ = -1;
  recv_length_ = 0;
  rx_oldest_kernel_ns_ = -1;
  latest_ = {};
  fault_chunk_ = {};
  if (fd_ < 0 || cfg_.ack_delay_ns < 0 || cfg_.max_kicks < 0 || !setup_socket(err)) {
    if (err && err->empty()) *err = "KWR invalid configuration";
    fault_ = KwrFault::Setup;
    stop();
    return false;
  }
  return true;
}

bool KwrClient::send_cmd(const unsigned char* bytes, KwrFault failure) noexcept {

  std::size_t sent = 0;
  while (sent < 4) {
    const ssize_t n = ::send(fd_, bytes + sent, 4 - sent, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (n > 0) { sent += static_cast<std::size_t>(n); continue; }
    if (n < 0 && errno == EINTR) continue;
    stats_.last_errno = n < 0 ? errno : EPIPE;
    break;
  }
  if (sent != 4) { latch(failure); return false; }
  return true;
}

bool KwrClient::start(MonoNs now) noexcept {
  if (fd_ < 0 || started_ || fault_ != KwrFault::None) { latch(KwrFault::Setup); return false; }
  ++stats_.start_sends;
  if (!send_cmd(kStart, KwrFault::StartSend)) return false;
  started_ = true;
  begun_ = now;
  rearm();
  return true;
}

void KwrClient::stop() noexcept {
  if (fd_ >= 0) {

    if (started_ && !peer_eof_) {
      ++stats_.stop_sends;
      send_cmd(kStop, KwrFault::StopSend);
    }
    close_fd(fd_);
  }
  close_fd(tfd_);
  started_ = false;
  deadline_ = armed_ = -1;
}

bool KwrClient::release_ack() noexcept {
  ++stats_.ack_attempts;
  const bool trace = cfg_.smoke_trace_ack_tcp_info && ack_trace_count_ < ack_trace_.size();
  TcpSegmentCounters before{}, after{};
  const MonoNs trace_start = trace ? mono_now() : -1;
  const bool before_ok = trace && tcp_segment_counters(fd_, before);
  const int one = 1, zero = 0;
  const bool on = ::setsockopt(fd_, IPPROTO_TCP, TCP_QUICKACK, &one, sizeof(one)) == 0;
  const bool off = on && ::setsockopt(fd_, IPPROTO_TCP, TCP_QUICKACK, &zero, sizeof(zero)) == 0;
  const int ack_errno = (!on || !off) ? errno : 0;
  if (trace) {
    const bool after_ok = tcp_segment_counters(fd_, after);
    const MonoNs trace_end = mono_now();
    auto& sample = ack_trace_[ack_trace_count_++];
    sample.after_ns = trace_end; sample.observation_ns = trace_end - trace_start;
    sample.valid = before_ok && after_ok;
    if (sample.valid) {
      sample.delta_segments = after.total - before.total;
      sample.delta_data_segments = after.data - before.data;
    }
  }
  if (!on || !off) {
    stats_.last_errno = ack_errno;
    latch(KwrFault::Ack);
    return false;
  }
  ++stats_.acks;
  return true;
}

void KwrClient::parse(MonoNs host_ns, MonoNs kernel_ns, std::size_t old_bytes, MonoNs old_kernel_ns) noexcept {
  unsigned char* const b = rx_.data();
  const std::size_t len = rx_len_;
  const std::size_t first_frame = n_frames_;
  std::size_t cursor = 0;
  while (len - cursor >= kFrameBytes) {
    std::size_t i = cursor;
    while (i + 1 < len && !(b[i] == 0x48 && b[i + 1] == 0xaa)) ++i;
    if (i + 1 >= len) {
      stats_.dropped_bytes += len - cursor - 1;
      cursor = len - 1;
      break;
    }
    stats_.dropped_bytes += i - cursor;
    cursor = i;
    if (len - cursor < kFrameBytes) break;
    if (b[cursor + 26] != 0x0d || b[cursor + 27] != 0x0a) {
      ++stats_.dropped_bytes;
      ++cursor;
      continue;
    }
    if (n_frames_ >= kFrameCap) { latch(KwrFault::Overflow); break; }
    KwrFrame& f = frames_[n_frames_];
    std::memcpy(f.wire.data(), b + cursor, kFrameBytes);
    f.wire_valid = true;
    f.recv_chunk = stats_.received_chunks;
    f.batch_index = static_cast<std::uint16_t>(n_frames_ - first_frame);
    f.dropped_bytes_before = stats_.dropped_bytes - dropped_at_last_frame_;
    dropped_at_last_frame_ = stats_.dropped_bytes;
    bool valid = true;
    for (int axis = 0; axis < 6; ++axis) {
      const float raw = little_float(b + cursor + 2 + 4 * axis);
      f.raw_kg[axis] = static_cast<double>(raw);
      f.wrench[axis] = f.raw_kg[axis] * kGravity;
      valid = valid && std::isfinite(f.wrench[axis]);
    }
    cursor += kFrameBytes;
    f.sequence = ++stats_.parsed_frames;

    if (cursor - kFrameBytes < old_bytes) {
      if (cursor <= old_bytes) f.kernel_rx_ns = old_kernel_ns;
      else f.kernel_rx_ns = old_kernel_ns >= 0 && kernel_ns >= 0 ? std::min(old_kernel_ns, kernel_ns) : -1;
    } else {
      f.kernel_rx_ns = kernel_ns;
    }
    f.recv_return_ns = host_ns;
    f.decoded_ns = mono_now();
    if (!valid) {

      ++n_frames_;
      latch(KwrFault::NonFinite);
      break;
    }
    ++n_frames_;
    latest_ = f;
    has_frame_ = true;
  }
  const auto completed = static_cast<std::uint16_t>(n_frames_ - first_frame);
  for (std::size_t i = first_frame; i < n_frames_; ++i) frames_[i].batch_count = completed;
  if (has_frame_ && latest_.recv_chunk == stats_.received_chunks) latest_.batch_count = completed;
  if (cursor) {
    std::memmove(b, b + cursor, len - cursor);
    rx_len_ = len - cursor;
  }
  if (rx_len_ == 0) rx_oldest_kernel_ns_ = -1;
  else if (cursor >= old_bytes) rx_oldest_kernel_ns_ = kernel_ns;
  else if (len <= old_bytes) rx_oldest_kernel_ns_ = old_kernel_ns;
  else rx_oldest_kernel_ns_ = old_kernel_ns >= 0 && kernel_ns >= 0 ? std::min(old_kernel_ns, kernel_ns) : -1;
}

void KwrClient::capture_last_chunk() noexcept {
  if (!recv_length_ || last_receipt_ < 0) return;
  fault_chunk_.host_ns = last_receipt_;
  fault_chunk_.kernel_ns = recv_kernel_ns_;
  fault_chunk_.recv_chunk = stats_.received_chunks;
  fault_chunk_.length = recv_length_;
  std::memcpy(fault_chunk_.bytes.data(), recv_bytes_.data(), recv_length_);
}

KwrFault KwrClient::on_readable(MonoNs) noexcept {
  if (fault_ != KwrFault::None || fd_ < 0) return fault_ == KwrFault::None ? KwrFault::Setup : fault_;
  for (;;) {
    RecvStamp st;
    const ssize_t n = recv_stamped(fd_, recv_bytes_.data(), kRxCap - rx_len_, &st);
    if (n < 0) {
      if (errno == EINTR) continue;
      if (errno == EAGAIN || errno == EWOULDBLOCK) break;
      stats_.last_errno = errno;
      if (errno == ECONNRESET || errno == EPIPE || errno == ETIMEDOUT) {
        peer_eof_ = true;
        latch(KwrFault::Disconnected);
      } else {
        latch(KwrFault::Receive);
      }
      break;
    }
    if (n == 0) {
      peer_eof_ = true;
      latch(KwrFault::Disconnected);
      break;
    }
    ++stats_.received_chunks;
    stats_.received_bytes += static_cast<std::uint64_t>(n);
    if (st.kernel_mono >= 0) ++stats_.kernel_stamps;
    const std::size_t old_bytes = rx_len_;
    const MonoNs old_kernel_ns = rx_oldest_kernel_ns_;
    const auto nbytes = static_cast<std::size_t>(n);
    std::memcpy(rx_.data() + old_bytes, recv_bytes_.data(), nbytes);
    rx_len_ += nbytes;
    last_receipt_ = st.host_ns;
    recv_kernel_ns_ = st.kernel_mono;
    recv_length_ = nbytes;

    parse(st.host_ns, st.kernel_mono, old_bytes, old_kernel_ns);
    if (fault_ != KwrFault::None) { capture_last_chunk(); break; }
    if (st.kernel_mono >= 0 && st.kernel_mono > st.host_ns) {
      capture_last_chunk();
      latch(KwrFault::BadClock);
      break;
    }
    if (cfg_.ack_pacing) {
      pending_ack_ = st.host_ns;
      if (st.kernel_mono >= 0 && st.host_ns - st.kernel_mono >= cfg_.ack_delay_ns) {
        if (!release_ack()) { capture_last_chunk(); break; }
        pending_ack_ = -1;
        ++stats_.ack_immediate;
      }
    } else {
      const int zero = 0;
      ::setsockopt(fd_, IPPROTO_TCP, TCP_QUICKACK, &zero, sizeof(zero));
    }
  }
  rearm();
  return fault_;
}

KwrFault KwrClient::on_timer(MonoNs now) noexcept {
  if (tfd_ >= 0) {
    std::uint64_t expirations;
    while (::read(tfd_, &expirations, sizeof(expirations)) < 0 && errno == EINTR) {}
    armed_ = -1;
  }
  ++stats_.timer_wakeups;
  return service(now);
}

KwrFault KwrClient::service(MonoNs now) noexcept {
  if (fault_ != KwrFault::None || fd_ < 0) { rearm(); return fault_; }
  if (started_ && !has_frame_ && now - begun_ >= cfg_.initial_timeout_ns) latch(KwrFault::InitialTimeout);
  if (fault_ == KwrFault::None && pending_ack_ >= 0 && now - pending_ack_ >= cfg_.ack_delay_ns) {
    if (release_ack()) { pending_ack_ = -1; ++stats_.ack_deferred; }
    else capture_last_chunk();
  }
  if (fault_ == KwrFault::None && pending_ack_ < 0 && last_receipt_ >= 0 && now - last_receipt_ >= cfg_.kick_silence_ns &&
      stats_.kicks < static_cast<std::uint64_t>(cfg_.max_kicks) &&
      (last_kick_ < 0 || now - last_kick_ >= cfg_.kick_spacing_ns)) {
    ++stats_.start_sends;
    if (send_cmd(kStart, KwrFault::StartSend)) {
      last_kick_ = now;
      ++stats_.kicks;
    }
  }
  rearm();
  return fault_;
}

void KwrClient::rearm() noexcept {
  MonoNs d = -1;
  auto take = [&](MonoNs t) { if (d < 0 || t < d) d = t; };
  if (fault_ == KwrFault::None && fd_ >= 0) {
    if (pending_ack_ >= 0) take(pending_ack_ + cfg_.ack_delay_ns);
    if (pending_ack_ < 0 && last_receipt_ >= 0 && stats_.kicks < static_cast<std::uint64_t>(cfg_.max_kicks))
      take(std::max(last_receipt_ + cfg_.kick_silence_ns, last_kick_ >= 0 ? last_kick_ + cfg_.kick_spacing_ns : 0));
    if (started_ && !has_frame_) take(begun_ + cfg_.initial_timeout_ns);
  }
  deadline_ = d;
  if (tfd_ < 0 || d == armed_) return;
  itimerspec its{};
  if (d >= 0) {
    const MonoNs t = std::max<MonoNs>(d, 1);
    its.it_value.tv_sec = t / 1000000000LL;
    its.it_value.tv_nsec = t % 1000000000LL;
  }
  if (::timerfd_settime(tfd_, TFD_TIMER_ABSTIME, &its, nullptr) == 0) armed_ = d;
}

bool KwrClient::fresh(MonoNs now, MonoNs limit) const noexcept {
  if (!has_frame_ || fault_ != KwrFault::None || now < latest_.recv_return_ns) return false;
  const MonoNs stamp = latest_.kernel_rx_ns >= 0 ? latest_.kernel_rx_ns : latest_.recv_return_ns;
  return now - stamp < limit;
}

}
