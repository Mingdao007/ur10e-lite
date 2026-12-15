#pragma once

#include <cstdint>
#include <initializer_list>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "io/net.hpp"

namespace tase::io {

struct DashboardConfig {
  std::string host = "127.0.0.1";
  std::uint16_t port = 29999;
  int connect_timeout_ms = 2000;
  int reply_timeout_ms = 3000;
  std::size_t max_line_bytes = 8192;
  IoService service{};
};

enum class DashStatus : std::uint8_t {
  Ok,
  Refused,
  Timeout,
  Disconnected,
  NotConnected,
};
const char* to_string(DashStatus s) noexcept;

struct DashReply {
  DashStatus status = DashStatus::NotConnected;
  std::string line;

  std::size_t written = 0, expected = 0;
  bool ok() const noexcept { return status == DashStatus::Ok; }
};

template <class T>
struct DashValue {
  DashReply reply;
  std::optional<T> value;
  bool ok() const noexcept { return reply.ok() && value.has_value(); }
};

enum class ProgramState : std::uint8_t { Stopped, Playing, Paused };

class DashboardClient {
 public:
  DashboardClient() = default;
  ~DashboardClient();
  DashboardClient(const DashboardClient&) = delete;
  DashboardClient& operator=(const DashboardClient&) = delete;

  bool connect(const DashboardConfig& cfg, std::string* err);
  void close() noexcept;
  bool connected() const noexcept { return fd_ >= 0; }
  const std::string& greeting() const noexcept { return greeting_; }

  DashReply command(std::string_view cmd, std::initializer_list<std::string_view> ok_prefixes, int timeout_ms = -1);
  DashReply command(std::string_view cmd, const std::vector<std::string>& ok_prefixes, int timeout_ms = -1);

  DashReply load(std::string_view urp);
  DashReply play();
  DashReply stop();
  DashReply pause();
  DashReply power_on();
  DashReply power_off();
  DashReply brake_release();
  DashValue<std::string> robotmode();
  DashValue<std::string> safetystatus();
  DashValue<std::string> safetymode();
  DashValue<ProgramState> program_state();
  DashValue<bool> running();
  DashValue<std::string> loaded_program();
  DashValue<std::string> serial_number();
  DashValue<bool> is_in_remote_control();
  DashValue<std::string> polyscope_version();

  static int robotmode_number(std::string_view mode) noexcept;
  static int safetymode_number(std::string_view mode) noexcept;

 private:
  bool read_line(std::string& out, int timeout_ms, DashStatus& why);
  DashValue<std::string> after_prefix(std::string_view cmd, std::string_view prefix);
  DashboardConfig cfg_{};
  int fd_ = -1;
  std::string buf_, greeting_;
};

}
