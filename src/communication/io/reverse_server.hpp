#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "core/types.hpp"

namespace tase::io {

enum class ReverseStatus : std::uint8_t {
  Written,
  NotConnected,
  Unsent,
  Partial,
  Disconnected,
  Invalid,
};
const char* to_string(ReverseStatus s) noexcept;

enum class AcceptResult : std::uint8_t { None, Accepted, Rejected, Error };

struct ReverseStats {
  std::uint64_t accepted = 0, rejected_peer = 0, rejected_busy = 0;
  std::uint64_t records = 0, bytes = 0, faults = 0, disconnects = 0, bytes_from_peer = 0;
  int last_errno = 0;
  std::uint32_t last_rejected_ip = 0;
};

class ReverseServer {
 public:
  ReverseServer() = default;
  ~ReverseServer();
  ReverseServer(const ReverseServer&) = delete;
  ReverseServer& operator=(const ReverseServer&) = delete;

  bool open(const std::string& bind_ipv4, std::uint16_t port, const std::string& allowed_peer_ipv4, std::string* err);
  void close() noexcept;
  std::uint16_t port() const noexcept { return port_; }

  int listen_fd() const noexcept { return listen_fd_; }
  int client_fd() const noexcept { return client_fd_; }
  bool connected() const noexcept { return client_fd_ >= 0; }
  MonoNs connected_since() const noexcept { return connected_ns_; }

  AcceptResult on_listen_readable(MonoNs now) noexcept;
  ReverseStatus on_client_readable(MonoNs now) noexcept;
  ReverseStatus send_packet(const char* data, std::size_t n, MonoNs now) noexcept;
  void close_client() noexcept;

  const ReverseStats& stats() const noexcept { return stats_; }
  MonoNs last_send_ns() const noexcept { return last_send_ns_; }

 private:
  int listen_fd_ = -1, client_fd_ = -1;
  std::uint16_t port_ = 0;
  std::uint32_t allowed_ = 0;
  MonoNs connected_ns_ = 0, last_send_ns_ = 0;
  ReverseStats stats_{};
};

}
