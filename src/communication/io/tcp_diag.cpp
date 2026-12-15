#include "io/tcp_diag.hpp"
#include <cstddef>
#include <linux/tcp.h>
#include <netinet/in.h>
#include <sys/socket.h>
namespace tase::io {
bool tcp_segment_counters(int fd, TcpSegmentCounters& out) noexcept {
  tcp_info info{}; socklen_t size = sizeof info;
  if (::getsockopt(fd, IPPROTO_TCP, TCP_INFO, &info, &size) != 0 ||
      size < offsetof(tcp_info, tcpi_data_segs_out) + sizeof(info.tcpi_data_segs_out)) return false;
  out.total = info.tcpi_segs_out; out.data = info.tcpi_data_segs_out;
  return true;
}

bool tcp_accept_observation(int fd, TcpAcceptObservation& out) noexcept {
  tcp_info info{};
  socklen_t size = sizeof info;
  if (::getsockopt(fd, IPPROTO_TCP, TCP_INFO, &info, &size) != 0 ||
      size < offsetof(tcp_info, tcpi_data_segs_in) + sizeof(info.tcpi_data_segs_in)) return false;
  out = {info.tcpi_last_data_recv, info.tcpi_data_segs_in, info.tcpi_rtt, info.tcpi_total_retrans};
  return true;
}
}
