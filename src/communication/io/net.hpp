#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <sys/types.h>

#include "core/types.hpp"

namespace tase::io {

using IoService = std::function<bool()>;

MonoNs mono_now() noexcept;
MonoNs real_now() noexcept;

int tcp_connect(const std::string& ipv4, std::uint16_t port, int timeout_ms, std::string* err,
                bool nodelay = true, const char* bind_ipv4 = nullptr, const IoService& service = {});

int tcp_listen(const std::string& ipv4, std::uint16_t port, int backlog, std::uint16_t* bound_port,
               std::string* err);

bool set_nonblocking(int fd, bool on) noexcept;
bool enable_kernel_timestamps(int fd) noexcept;

struct RecvStamp {
  MonoNs host_ns = -1;
  MonoNs kernel_mono = -1;
  MonoNs kernel_mono_lower = -1;
  bool ctrunc = false;
};
ssize_t recv_stamped(int fd, void* buf, std::size_t len, RecvStamp* st) noexcept;

bool send_all_timeout(int fd, const void* data, std::size_t n, int timeout_ms, std::size_t* written = nullptr,
                      const IoService& service = {}) noexcept;

int wait_readable(int fd, int timeout_ms, const IoService& service = {}) noexcept;

int ms_until(MonoNs deadline_ns) noexcept;

void close_fd(int& fd) noexcept;

}
