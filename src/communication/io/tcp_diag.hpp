#pragma once
#include <cstdint>
namespace tase::io {

struct TcpSegmentCounters { std::uint32_t total = 0, data = 0; };
bool tcp_segment_counters(int fd, TcpSegmentCounters& out) noexcept;
struct TcpAcceptObservation {
  std::uint32_t data_age_ms = 0;
  std::uint32_t data_segments = 0;
  std::uint32_t rtt_us = 0;
  std::uint32_t total_retransmissions = 0;
};
bool tcp_accept_observation(int fd, TcpAcceptObservation& out) noexcept;
}
