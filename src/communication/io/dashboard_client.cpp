#include "io/dashboard_client.hpp"

#include <algorithm>
#include <cerrno>
#include <sys/socket.h>
#include <unistd.h>

#include "io/net.hpp"

namespace tase::io {

namespace {
bool starts(std::string_view a, std::string_view b) { return a.substr(0, b.size()) == b; }
std::string trim(std::string_view x) {
  const auto a = x.find_first_not_of(" \t\r\n");
  if (a == std::string_view::npos) return {};
  return std::string(x.substr(a, x.find_last_not_of(" \t\r\n") - a + 1));
}
}

const char* to_string(DashStatus s) noexcept {
  switch (s) {
    case DashStatus::Ok: return "ok";
    case DashStatus::Refused: return "refused";
    case DashStatus::Timeout: return "timeout";
    case DashStatus::Disconnected: return "disconnected";
    case DashStatus::NotConnected: return "not_connected";
  }
  return "?";
}

DashboardClient::~DashboardClient() { close(); }

void DashboardClient::close() noexcept {
  close_fd(fd_);
  buf_.clear();
}

bool DashboardClient::read_line(std::string& out, int timeout_ms, DashStatus& why) {
  const MonoNs deadline = mono_now() + static_cast<MonoNs>(timeout_ms) * 1000000LL;
  for (;;) {
    const auto nl = buf_.find('\n');
    if (nl != std::string::npos) {
      out = trim(std::string_view(buf_).substr(0, nl));
      buf_.erase(0, nl + 1);
      return true;
    }
    if (buf_.size() >= cfg_.max_line_bytes) { why = DashStatus::Disconnected; return false; }
    const int ms = ms_until(deadline);
    if (ms <= 0) { why = DashStatus::Timeout; return false; }
    const int r = wait_readable(fd_, ms, cfg_.service);
    if (r < 0) { why = DashStatus::Disconnected; return false; }
    if (r == 0) continue;
    char chunk[2048];
    const ssize_t n = ::recv(fd_, chunk, sizeof(chunk), MSG_DONTWAIT);
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) continue;
    if (n <= 0) { why = DashStatus::Disconnected; return false; }
    buf_.append(chunk, static_cast<std::size_t>(n));
  }
}

bool DashboardClient::connect(const DashboardConfig& cfg, std::string* err) {
  close();
  cfg_ = cfg;
  fd_ = tcp_connect(cfg_.host, cfg_.port, cfg_.connect_timeout_ms, err, true, nullptr, cfg_.service);
  if (fd_ < 0) return false;
  DashStatus why{};
  if (!read_line(greeting_, cfg_.reply_timeout_ms, why)) {
    if (err) *err = std::string("Dashboard greeting: ") + to_string(why);
    close();
    return false;
  }
  if (!starts(greeting_, "Connected: Universal Robots Dashboard Server")) {
    if (err) *err = "Dashboard greeting differs: " + greeting_;
    close();
    return false;
  }
  return true;
}

DashReply DashboardClient::command(std::string_view cmd, const std::vector<std::string>& prefixes, int timeout_ms) {
  DashReply r;
  if (fd_ < 0) return r;
  if (cmd.empty() || cmd.find_first_of("\r\n\0", 0, 3) != std::string_view::npos) {
    r.status = DashStatus::Refused;
    return r;
  }
  if (timeout_ms < 0) timeout_ms = cfg_.reply_timeout_ms;
  if (!buf_.empty()) {
    r.status = DashStatus::Disconnected;
    r.line = "unsolicited bytes: " + trim(buf_);
    close();
    return r;
  }
  std::string line(cmd);
  line += '\n';
  r.expected = line.size();
  if (!send_all_timeout(fd_, line.data(), line.size(), timeout_ms, &r.written, cfg_.service)) {
    r.status = DashStatus::Disconnected;
    close();
    return r;
  }
  DashStatus why{};
  if (!read_line(r.line, timeout_ms, why)) {
    r.status = why;
    close();
    return r;
  }
  r.status = DashStatus::Refused;
  if (prefixes.empty()) r.status = DashStatus::Ok;
  for (const auto& p : prefixes)
    if (starts(r.line, p)) { r.status = DashStatus::Ok; break; }
  return r;
}

DashReply DashboardClient::command(std::string_view cmd, std::initializer_list<std::string_view> p, int timeout_ms) {
  std::vector<std::string> v;
  for (auto x : p) v.emplace_back(x);
  return command(cmd, v, timeout_ms);
}

DashReply DashboardClient::load(std::string_view urp) {
  std::string c = "load ";
  c += urp;
  return command(c, {"Loading program:"});
}
DashReply DashboardClient::play() { return command("play", {"Starting program"}); }
DashReply DashboardClient::stop() { return command("stop", {"Stopped"}); }
DashReply DashboardClient::pause() { return command("pause", {"Pausing program"}); }
DashReply DashboardClient::power_on() { return command("power on", {"Powering on"}); }
DashReply DashboardClient::power_off() { return command("power off", {"Powering off"}); }
DashReply DashboardClient::brake_release() { return command("brake release", {"Brake releasing"}); }
DashValue<std::string> DashboardClient::after_prefix(std::string_view cmd, std::string_view prefix) {
  DashValue<std::string> v;
  v.reply = command(cmd, {prefix});
  if (v.reply.ok()) v.value = trim(std::string_view(v.reply.line).substr(prefix.size()));
  return v;
}
DashValue<std::string> DashboardClient::robotmode() { return after_prefix("robotmode", "Robotmode:"); }
DashValue<std::string> DashboardClient::safetystatus() { return after_prefix("safetystatus", "Safetystatus:"); }
DashValue<std::string> DashboardClient::safetymode() { return after_prefix("safetymode", "Safetymode:"); }

DashValue<ProgramState> DashboardClient::program_state() {
  DashValue<ProgramState> v;
  v.reply = command("programState", {"STOPPED", "PLAYING", "PAUSED"});
  if (v.reply.ok()) {
    const std::string_view l = v.reply.line;
    v.value = starts(l, "PLAYING") ? ProgramState::Playing : starts(l, "PAUSED") ? ProgramState::Paused : ProgramState::Stopped;
  }
  return v;
}

DashValue<bool> DashboardClient::running() {
  DashValue<bool> v;
  v.reply = command("running", {"Program running:"});
  if (v.reply.ok()) {
    const std::string w = trim(std::string_view(v.reply.line).substr(16));
    if (w == "true" || w == "false") v.value = w == "true";
    else v.reply.status = DashStatus::Refused;
  }
  return v;
}

DashValue<std::string> DashboardClient::loaded_program() {
  DashValue<std::string> v;
  v.reply = command("get loaded program", {"Loaded program:", "No program loaded"});
  if (v.reply.ok())
    v.value = starts(v.reply.line, "Loaded program:") ? trim(std::string_view(v.reply.line).substr(15)) : std::string();
  return v;
}

DashValue<std::string> DashboardClient::serial_number() {
  DashValue<std::string> v;
  v.reply = command("get serial number", {});
  if (!v.reply.ok()) return v;
  const auto& serial = v.reply.line;
  if (serial.empty() || serial.size() > 24 ||
      !std::all_of(serial.begin(), serial.end(), [](unsigned char c) { return c >= '0' && c <= '9'; })) {
    v.reply.status = DashStatus::Refused;
    return v;
  }
  v.value = serial;
  return v;
}

DashValue<bool> DashboardClient::is_in_remote_control() {
  DashValue<bool> v;
  v.reply = command("is in remote control", {"true", "false"});
  if (v.reply.ok()) {
    if (v.reply.line == "true" || v.reply.line == "false") v.value = v.reply.line == "true";
    else v.reply.status = DashStatus::Refused;
  }
  return v;
}

DashValue<std::string> DashboardClient::polyscope_version() {
  DashValue<std::string> v;
  v.reply = command("PolyscopeVersion", {"URSoftware"});
  if (v.reply.ok()) v.value = v.reply.line;
  return v;
}

int DashboardClient::robotmode_number(std::string_view m) noexcept {
  static constexpr std::pair<std::string_view, int> k[] = {
      {"NO_CONTROLLER", -1}, {"DISCONNECTED", 0}, {"CONFIRM_SAFETY", 1}, {"BOOTING", 2}, {"POWER_OFF", 3},
      {"POWER_ON", 4}, {"IDLE", 5}, {"BACKDRIVE", 6}, {"RUNNING", 7}, {"UPDATING_FIRMWARE", 8}};
  for (const auto& [name, n] : k)
    if (m == name) return n;
  return -100;
}

int DashboardClient::safetymode_number(std::string_view m) noexcept {
  static constexpr std::pair<std::string_view, int> k[] = {
      {"NORMAL", 1}, {"REDUCED", 2}, {"PROTECTIVE_STOP", 3}, {"RECOVERY", 4}, {"SAFEGUARD_STOP", 5},
      {"SYSTEM_EMERGENCY_STOP", 6}, {"ROBOT_EMERGENCY_STOP", 7}, {"VIOLATION", 8}, {"FAULT", 9},
      {"VALIDATE_JOINT_ID", 10}, {"UNDEFINED_SAFETY_MODE", 11}, {"AUTOMATIC_MODE_SAFEGUARD_STOP", 12},
      {"SYSTEM_THREE_POSITION_ENABLING_STOP", 13}};
  for (const auto& [name, n] : k)
    if (m == name) return n;
  return -100;
}

}
