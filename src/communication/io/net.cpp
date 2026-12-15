#include "io/net.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

namespace tase::io {

static MonoNs clock_ns(clockid_t id) noexcept {
  timespec t{};
  if (::clock_gettime(id, &t) != 0) return -1;
  return static_cast<MonoNs>(t.tv_sec) * 1000000000LL + t.tv_nsec;
}
MonoNs mono_now() noexcept { return clock_ns(CLOCK_MONOTONIC); }
MonoNs real_now() noexcept { return clock_ns(CLOCK_REALTIME); }

int ms_until(MonoNs deadline) noexcept {
  const MonoNs left = deadline - mono_now();
  if (left <= 0) return 0;
  return static_cast<int>(std::min<MonoNs>((left + 999999) / 1000000, 1 << 30));
}

void close_fd(int& fd) noexcept {
  if (fd >= 0) { ::close(fd); fd = -1; }
}

bool set_nonblocking(int fd, bool on) noexcept {
  const int fl = ::fcntl(fd, F_GETFL, 0);
  if (fl < 0) return false;
  return ::fcntl(fd, F_SETFL, on ? (fl | O_NONBLOCK) : (fl & ~O_NONBLOCK)) == 0;
}

bool enable_kernel_timestamps(int fd) noexcept {
  const int one = 1;
  return ::setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &one, sizeof(one)) == 0;
}

static void set_err(std::string* err, const std::string& what, int e) {
  if (err) *err = what + (e ? std::string(": ") + std::strerror(e) : std::string());
}

static bool service_ok(const IoService& service) noexcept {
  if (!service) return true;
  try { if (service()) return true; } catch (...) {}
  errno = ECANCELED;
  return false;
}
int tcp_connect(const std::string& host, std::uint16_t port, int timeout_ms, std::string* err, bool nodelay,
                const char* bind_ip, const IoService& service) {
  if (!service_ok(service)) { set_err(err, "connect cancelled by service", ECANCELED); errno = ECANCELED; return -1; }
  sockaddr_in peer{};
  peer.sin_family = AF_INET;
  peer.sin_port = htons(port);
  if (!port || timeout_ms <= 0 || ::inet_pton(AF_INET, host.c_str(), &peer.sin_addr) != 1) {
    set_err(err, "invalid numeric IPv4 endpoint/timeout " + host, 0);
    return -1;
  }
  int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd < 0) { set_err(err, "socket", errno); return -1; }
  if (bind_ip) {
    sockaddr_in local{};
    local.sin_family = AF_INET;
    if (::inet_pton(AF_INET, bind_ip, &local.sin_addr) != 1 ||
        ::bind(fd, reinterpret_cast<sockaddr*>(&local), sizeof(local)) != 0) {
      set_err(err, std::string("bind local ") + bind_ip, errno);
      close_fd(fd);
      return -1;
    }
  }
  const MonoNs deadline = mono_now() + static_cast<MonoNs>(timeout_ms) * 1000000LL;
  int rc = ::connect(fd, reinterpret_cast<sockaddr*>(&peer), sizeof(peer));
  if (rc < 0 && errno != EINPROGRESS) {
    set_err(err, "connect " + host + ":" + std::to_string(port), errno);
    close_fd(fd);
    return -1;
  }
  if (rc < 0) {
    for (;;) {
      if (!service_ok(service)) { set_err(err, "connect cancelled by service", ECANCELED); close_fd(fd); errno = ECANCELED; return -1; }
      const int ms = ms_until(deadline);
      if (ms <= 0) { set_err(err, "connect timeout " + host + ":" + std::to_string(port), 0); close_fd(fd); return -1; }
      pollfd p{fd, POLLOUT, 0};
      const int r = ::poll(&p, 1, service ? std::min(ms, 2) : ms);
      if (r < 0 && errno == EINTR) continue;
      if (r < 0) { set_err(err, "connect poll", errno); close_fd(fd); return -1; }
      if (r > 0) break;
    }
    int e = 0;
    socklen_t n = sizeof(e);
    if (::getsockopt(fd, SOL_SOCKET, SO_ERROR, &e, &n) != 0 || e) {
      set_err(err, "connect " + host + ":" + std::to_string(port), e ? e : errno);
      close_fd(fd);
      return -1;
    }
  }
  if (nodelay) {
    const int one = 1;
    if (::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one)) != 0) {
      set_err(err, "TCP_NODELAY", errno);
      close_fd(fd);
      return -1;
    }
  }
  if (!service_ok(service)) { set_err(err, "connect cancelled by service", ECANCELED); close_fd(fd); errno = ECANCELED; return -1; }
  return fd;
}

int tcp_listen(const std::string& ip, std::uint16_t port, int backlog, std::uint16_t* bound, std::string* err) {
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  if (::inet_pton(AF_INET, ip.c_str(), &a.sin_addr) != 1) { set_err(err, "invalid listen IPv4 " + ip, 0); return -1; }
  int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd < 0) { set_err(err, "socket", errno); return -1; }
  const int one = 1;
  if (::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) != 0 ||
      ::bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0 || ::listen(fd, backlog) != 0) {
    set_err(err, "listen " + ip + ":" + std::to_string(port), errno);
    close_fd(fd);
    return -1;
  }
  socklen_t n = sizeof(a);
  if (::getsockname(fd, reinterpret_cast<sockaddr*>(&a), &n) != 0) { set_err(err, "getsockname", errno); close_fd(fd); return -1; }
  if (bound) *bound = ntohs(a.sin_port);
  return fd;
}

ssize_t recv_stamped(int fd, void* buf, std::size_t len, RecvStamp* st) noexcept {
  alignas(cmsghdr) unsigned char control[CMSG_SPACE(sizeof(timespec)) + 64];
  iovec iov{buf, len};
  msghdr msg{};
  msg.msg_iov = &iov;
  msg.msg_iovlen = 1;
  msg.msg_control = control;
  msg.msg_controllen = sizeof(control);
  const MonoNs mono_before = mono_now(), real_before = real_now();
  const ssize_t n = ::recvmsg(fd, &msg, MSG_DONTWAIT);
  const MonoNs mono_after = mono_now(), real_after = real_now();
  if (!st) return n;
  st->host_ns = mono_after;
  st->kernel_mono = -1;
  st->kernel_mono_lower = -1;
  st->ctrunc = (msg.msg_flags & MSG_CTRUNC) != 0;
  if (n <= 0) return n;
  for (cmsghdr* c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
    if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS && c->cmsg_len >= CMSG_LEN(sizeof(timespec))) {
      timespec t{};
      std::memcpy(&t, CMSG_DATA(c), sizeof(t));
      if (t.tv_sec < 0 || t.tv_nsec < 0 || t.tv_nsec >= 1000000000L) continue;
      const MonoNs real_kernel = static_cast<MonoNs>(t.tv_sec) * 1000000000LL + t.tv_nsec;

      const MonoNs off_low = std::min(real_before - mono_after, real_after - mono_after);
      const MonoNs off_high = std::max(real_before - mono_before, real_after - mono_before);
      st->kernel_mono = real_kernel - off_low;
      st->kernel_mono_lower = real_kernel - off_high;

      if (st->kernel_mono > mono_after) st->kernel_mono = mono_after;
    }
  }
  return n;
}

bool send_all_timeout(int fd, const void* data, std::size_t n, int timeout_ms, std::size_t* written,
                      const IoService& service) noexcept {
  const auto* p = static_cast<const unsigned char*>(data);
  std::size_t done = 0;
  const MonoNs deadline = mono_now() + static_cast<MonoNs>(timeout_ms) * 1000000LL;
  bool ok = true;
  while (done < n) {
    if (!service_ok(service)) { ok = false; break; }
    const ssize_t w = ::send(fd, p + done, n - done, MSG_DONTWAIT | MSG_NOSIGNAL);
    if (w > 0) { done += static_cast<std::size_t>(w); continue; }
    if (w < 0 && errno == EINTR) continue;
    if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      const int ms = ms_until(deadline);
      if (ms <= 0) { ok = false; break; }
      pollfd pf{fd, POLLOUT, 0};
      const int r = ::poll(&pf, 1, service ? std::min(ms, 2) : ms);
      if (r < 0 && errno == EINTR) continue;
      if (r == 0 && service) continue;
      if (r <= 0 || (pf.revents & (POLLERR | POLLHUP | POLLNVAL))) { ok = false; break; }
      continue;
    }
    ok = false;
    break;
  }
  if (written) *written = done;
  return ok && done == n;
}

int wait_readable(int fd, int timeout_ms, const IoService& service) noexcept {
  const auto deadline = mono_now() + MonoNs(std::max(0, timeout_ms)) * 1000000LL;
  for (;;) {
    if (!service_ok(service)) return -1;
    pollfd p{fd, POLLIN, 0};
    const int r = ::poll(&p, 1, service ? std::min(ms_until(deadline), 2) : std::max(0, timeout_ms));
    if (r < 0 && errno == EINTR) continue;
    if (r < 0) return -1;
    if (r == 0) { if (service && ms_until(deadline) > 0) continue; return 0; }
    if (p.revents & (POLLIN | POLLHUP | POLLERR)) return 1;
    return -1;
  }
}

}
