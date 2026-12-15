#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>

#include "core/types.hpp"

namespace tase::io {

struct KwrConfig {
  std::string host;
  std::uint16_t port = 0;
  int connect_timeout_ms = 2000;
  MonoNs ack_delay_ns = 1'500'000;
  MonoNs kick_silence_ns = 4'000'000;
  MonoNs kick_spacing_ns = 2'000'000;
  int max_kicks = 4;
  MonoNs initial_timeout_ns = 2'000'000'000;

  bool ack_pacing = true;
  bool smoke_trace_ack_tcp_info = false;
};

enum class KwrFault : std::uint8_t {
  None, Setup, StartSend, Receive, Disconnected, InitialTimeout, Ack, StopSend, Overflow, NonFinite,
  StaleChunk, BadClock
};
const char* to_string(KwrFault f) noexcept;

struct KwrStats {
  std::uint64_t received_chunks = 0, received_bytes = 0, parsed_frames = 0, dropped_bytes = 0;
  std::uint64_t acks = 0, ack_attempts = 0, ack_immediate = 0, ack_deferred = 0;
  std::uint64_t kicks = 0, start_sends = 0, stop_sends = 0;
  std::uint64_t kernel_stamps = 0, timer_wakeups = 0;
  int last_errno = 0;
};

struct KwrAckTrace {
  MonoNs after_ns = -1, observation_ns = -1;
  std::uint32_t delta_segments = 0, delta_data_segments = 0;
  bool valid = false;
};

struct KwrFaultChunk {
  MonoNs host_ns = -1, kernel_ns = -1;
  std::uint64_t recv_chunk = 0;
  std::size_t length = 0;
  std::array<unsigned char, 8192> bytes{};
};

class KwrClient {
 public:
  static constexpr std::size_t kFrameCap = 512;
  static constexpr std::size_t kRxCap = 8192;

  KwrClient() = default;
  ~KwrClient();
  KwrClient(const KwrClient&) = delete;
  KwrClient& operator=(const KwrClient&) = delete;

  bool open(const KwrConfig& cfg, std::string* err);

  bool start(MonoNs now) noexcept;

  void stop() noexcept;

  int fd() const noexcept { return fd_; }
  int timer_fd() const noexcept { return tfd_; }
  MonoNs next_deadline() const noexcept { return deadline_; }

  KwrFault on_readable(MonoNs now) noexcept;
  KwrFault on_timer(MonoNs now) noexcept;
  KwrFault service(MonoNs now) noexcept;

  std::span<const KwrFrame> frames() const noexcept { return {frames_.data(), n_frames_}; }
  void drain() noexcept { n_frames_ = 0; }
  bool has_frame() const noexcept { return has_frame_; }
  const KwrFrame& latest() const noexcept { return latest_; }

  bool fresh(MonoNs now, MonoNs limit) const noexcept;

  KwrFault fault() const noexcept { return fault_; }
  const KwrFaultChunk& fault_chunk() const noexcept { return fault_chunk_; }
  const KwrStats& stats() const noexcept { return stats_; }
  std::span<const KwrAckTrace> ack_trace() const noexcept { return {ack_trace_.data(), ack_trace_count_}; }
  bool kernel_timestamps_enabled() const noexcept { return stamps_enabled_; }
  std::size_t unparsed_bytes() const noexcept { return rx_len_; }
  bool peer_eof() const noexcept { return peer_eof_; }

  bool adopt(int connected_fd, const KwrConfig& cfg, std::string* err);

 private:
  bool setup_socket(std::string* err);
  bool send_cmd(const unsigned char* b, KwrFault failure) noexcept;
  bool release_ack() noexcept;
  void parse(MonoNs host_ns, MonoNs kernel_ns, std::size_t old_bytes, MonoNs old_kernel_ns) noexcept;
  void capture_last_chunk() noexcept;
  void latch(KwrFault f) noexcept;
  void rearm() noexcept;

  KwrConfig cfg_{};
  int fd_ = -1, tfd_ = -1;
  bool started_ = false, stamps_enabled_ = false, peer_eof_ = false;
  KwrFault fault_ = KwrFault::None;
  MonoNs begun_ = -1, last_receipt_ = -1, pending_ack_ = -1, last_kick_ = -1;
  MonoNs deadline_ = -1, armed_ = -1;
  std::array<unsigned char, kRxCap + 64> rx_{};
  std::array<unsigned char, kRxCap> recv_bytes_{};
  MonoNs recv_kernel_ns_ = -1;
  std::size_t recv_length_ = 0;
  std::size_t rx_len_ = 0;
  MonoNs rx_oldest_kernel_ns_ = -1;
  std::array<KwrFrame, kFrameCap> frames_{};
  std::size_t n_frames_ = 0;
  KwrFrame latest_{};
  bool has_frame_ = false;
  KwrStats stats_{};
  std::array<KwrAckTrace, 32> ack_trace_{};
  std::size_t ack_trace_count_ = 0;
  std::uint64_t dropped_at_last_frame_ = 0;
  KwrFaultChunk fault_chunk_{};
};

}
