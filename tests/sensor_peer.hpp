#pragma once

#include <algorithm>
#include <array>
#include <cstring>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>
#include <system_error>
#include <sys/socket.h>

namespace kwr_test {
namespace sensor_detail {

using Command = std::array<unsigned char, 4>;
inline constexpr Command kwr_start{0x48, 0xaa, 0x0d, 0x0a};
inline constexpr Command kwr_stop{0x43, 0xaa, 0x0d, 0x0a};

[[noreturn]] inline void io_error(const char* operation, int error) {
    throw std::runtime_error(std::string(operation) + ": " + std::generic_category().message(error));
}

inline std::size_t read_some(int fd, std::span<unsigned char> buffer) {
    for (;;) {
        const auto n = ::recv(fd, buffer.data(), buffer.size(), 0);
        if (n >= 0) return static_cast<std::size_t>(n);
        if (errno != EINTR) io_error("sensor peer recv", errno);
    }
}

inline void write_all(int fd, std::span<const unsigned char> bytes) {
    while (!bytes.empty()) {
        const auto n = ::send(fd, bytes.data(), bytes.size(), MSG_NOSIGNAL);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) io_error("sensor peer send", n == 0 ? EPIPE : errno);
        bytes = bytes.subspan(static_cast<std::size_t>(n));
    }
}

inline Command read_kwr_command(int fd) {
    Command command{};
    std::span<unsigned char> remaining(command);
    while (!remaining.empty()) {
        const auto n = read_some(fd, remaining);
        if (!n) throw std::runtime_error("EOF before complete KWR command");
        remaining = remaining.subspan(n);
    }
    return command;
}

}

inline void begin_kwr(int fd) {
    if (sensor_detail::read_kwr_command(fd) != sensor_detail::kwr_start)
        throw std::runtime_error("expected KWR START");
}

inline std::array<unsigned char, 28> kwr_frame(const std::array<float, 6>& v) {
  std::array<unsigned char, 28> f{};
  f[0] = 0x48; f[1] = 0xaa; f[26] = 0x0d; f[27] = 0x0a;
  for (int a = 0; a < 6; ++a) {
    std::uint32_t bits;
    std::memcpy(&bits, &v[a], 4);
    for (int j = 0; j < 4; ++j) f[2 + 4 * a + j] = static_cast<unsigned char>((bits >> (8 * j)) & 0xff);
  }
  return f;
}


inline void end_kwr(int fd) {
    for (;;) {
        const auto command = sensor_detail::read_kwr_command(fd);
        if (command == sensor_detail::kwr_stop) return;
        if (command != sensor_detail::kwr_start)
            throw std::runtime_error("expected KWR STOP or repeated START");
    }
}

}
