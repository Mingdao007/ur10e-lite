#include "io/reverse_server.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include "io/net.hpp"

namespace tase::io {

const char* to_string(ReverseStatus s) noexcept {
  switch (s) {
    case ReverseStatus::Written: return "written";
    case ReverseStatus::NotConnected: return "not_connected";
    case ReverseStatus::Unsent: return "unsent";
    case ReverseStatus::Partial: return "partial";
    case ReverseStatus::Disconnected: return "disconnected";
    case ReverseStatus::Invalid: return "invalid";
  }
  return "?";
}

ReverseServer::~ReverseServer() { close(); }

bool ReverseServer::open(const std::string& bind_ip, std::uint16_t port, const std::string& peer, std::string* err) {
  close();
  in_addr a{};
  if (::inet_pton(AF_INET, peer.c_str(), &a) != 1 || a.s_addr == htonl(INADDR_ANY)) {
    if (err) *err = "reverse: allowed peer must be a specific IPv4: " + peer;
    return false;
  }
  allowed_ = a.s_addr;
  listen_fd_ = tcp_listen(bind_ip, port, 4, &port_, err);
  stats_ = {};
  return listen_fd_ >= 0;
}

void ReverseServer::close_client() noexcept {
  if (client_fd_ >= 0) {
    ::shutdown(client_fd_, SHUT_RDWR);
    close_fd(client_fd_);
  }
}

void ReverseServer::close() noexcept {
  close_client();
  close_fd(listen_fd_);
}

AcceptResult ReverseServer::on_listen_readable(MonoNs now) noexcept {
  if (listen_fd_ < 0) return AcceptResult::Error;
  AcceptResult result = AcceptResult::None;
  for (;;) {
    sockaddr_in peer{};
    socklen_t n = sizeof(peer);
    int fd = ::accept4(listen_fd_, reinterpret_cast<sockaddr*>(&peer), &n, SOCK_NONBLOCK | SOCK_CLOEXEC);
    if (fd < 0) {
      if (errno == EINTR || errno == ECONNABORTED) continue;
      if (errno == EAGAIN || errno == EWOULDBLOCK) return result;
      stats_.last_errno = errno;
      return AcceptResult::Error;
    }
    const bool right_peer = n >= sizeof(sockaddr_in) && peer.sin_family == AF_INET && peer.sin_addr.s_addr == allowed_;
    if (!right_peer || client_fd_ >= 0) {
      if (!right_peer) { ++stats_.rejected_peer; stats_.last_rejected_ip = peer.sin_addr.s_addr; }
      else ++stats_.rejected_busy;
      ::shutdown(fd, SHUT_RDWR);
      close_fd(fd);
      if (result == AcceptResult::None) result = AcceptResult::Rejected;
      continue;
    }
    const int one = 1;
    if (::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one)) != 0) {
      stats_.last_errno = errno;
      close_fd(fd);
      return AcceptResult::Error;
    }
    client_fd_ = fd;
    connected_ns_ = now;
    ++stats_.accepted;
    result = AcceptResult::Accepted;
  }
}

ReverseStatus ReverseServer::on_client_readable(MonoNs) noexcept {
  if (client_fd_ < 0) return ReverseStatus::NotConnected;
  char sink[512];
  for (;;) {
    const ssize_t n = ::recv(client_fd_, sink, sizeof(sink), MSG_DONTWAIT);
    if (n > 0) { stats_.bytes_from_peer += static_cast<std::uint64_t>(n); continue; }
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return ReverseStatus::Written;
    stats_.last_errno = n < 0 ? errno : 0;
    ++stats_.disconnects;
    close_client();
    return ReverseStatus::Disconnected;
  }
}

ReverseStatus ReverseServer::send_packet(const char* data, std::size_t len, MonoNs now) noexcept {
  if (!data || len == 0 || len > (1u << 16)) return ReverseStatus::Invalid;
  if (client_fd_ < 0) return ReverseStatus::NotConnected;
  ssize_t n;
  do n = ::send(client_fd_, data, len, MSG_DONTWAIT | MSG_NOSIGNAL);
  while (n < 0 && errno == EINTR);
  if (n == static_cast<ssize_t>(len)) {
    ++stats_.records;
    stats_.bytes += len;
    last_send_ns_ = now;
    return ReverseStatus::Written;
  }

  stats_.last_errno = n < 0 ? errno : 0;
  ++stats_.faults;
  const bool peer_gone = n < 0 && (errno == EPIPE || errno == ECONNRESET || errno == ENOTCONN);
  close_client();
  if (peer_gone) { ++stats_.disconnects; return ReverseStatus::Disconnected; }
  return n > 0 ? ReverseStatus::Partial : ReverseStatus::Unsent;
}

}
