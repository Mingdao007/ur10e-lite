#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "core/types.hpp"
#include "io/rtde_protocol.hpp"

namespace tase::io {

struct RtdeConfig {
  std::string host = "127.0.0.1";
  std::uint16_t port = 30004;
  double frequency_hz = 500.0;
  std::vector<std::string> outputs;
  std::vector<std::string> inputs;
  int timeout_ms = 2000;

  bool strict_outputs = true;
};

struct RtdeVersion { std::uint32_t major = 0, minor = 0, bugfix = 0, build = 0; };

enum class RtdeStatus : std::uint8_t {
  Ok,
  Closed,
  IoError,
  ProtocolError,
  NotStarted,
  WouldBlock,
};
const char* to_string(RtdeStatus s) noexcept;

struct RtdeStats {
  std::uint64_t data_packages = 0;
  std::uint64_t decode_errors = 0;
  std::uint64_t text_messages = 0;
  std::uint64_t other_frames = 0;
  std::uint64_t recv_calls = 0;
  std::uint64_t states_overwritten = 0;
  std::uint64_t timestamp_repeats = 0;
  std::uint64_t kernel_stamps = 0;
  std::uint64_t inputs_sent = 0;
};

class RtdeClient {
 public:
  static constexpr std::size_t kMaxBatch = 32;
  static constexpr std::size_t kRxCap = 1 << 17;

  RtdeClient() = default;
  ~RtdeClient();
  RtdeClient(const RtdeClient&) = delete;
  RtdeClient& operator=(const RtdeClient&) = delete;

  bool open(const RtdeConfig& cfg, std::string* err);
  bool start(std::string* err);
  bool pause(std::string* err);
  void close() noexcept;

  int fd() const noexcept { return fd_; }
  RtdeStatus on_readable(MonoNs now) noexcept;
  std::span<const RobotState> states() const noexcept { return {batch_.data(), batch_n_}; }
  bool has_state() const noexcept { return has_state_; }
  const RobotState& latest() const noexcept { return latest_; }
  MonoNs latest_host_recv_ns() const noexcept { return latest_host_ns_; }
  RtdeStatus fault() const noexcept { return fault_; }
  const RtdeStats& stats() const noexcept { return stats_; }
  bool started() const noexcept { return started_; }

  int input_index(std::string_view name) const noexcept;

  rtde::Type input_type(int index) const noexcept {
    return index >= 0 && static_cast<std::size_t>(index) < in_types_.size() ? in_types_[index] : rtde::Type::NotFound;
  }
  bool set_input(int index, double value) noexcept;
  bool set_input_int(int index, std::int64_t value) noexcept;
  RtdeStatus send_inputs() noexcept;

  const RtdeVersion& version() const noexcept { return version_; }
  std::uint8_t output_recipe_id() const noexcept { return out_id_; }
  std::uint8_t input_recipe_id() const noexcept { return in_id_; }
  const std::vector<std::string>& output_names() const noexcept { return out_names_; }
  const std::vector<rtde::Type>& output_types() const noexcept { return out_types_; }
  std::size_t output_payload_size() const noexcept { return out_size_; }

  int output_index(std::string_view name) const noexcept;
  bool latest_double(int index, double& v) const noexcept;
  bool latest_vector6_double(int index, Arr6& v) const noexcept;
  bool latest_int(int index, std::int64_t& v) const noexcept;

  bool latest_vector6_int32(int index, std::array<std::int32_t, 6>& v) const noexcept;
  const char* last_text() const noexcept { return last_text_.data(); }

 private:
  enum class Op : std::uint8_t { F64, V3, V6, I32, U32 };
  struct Decode { std::uint32_t off; Op op; void* dst; };
  bool send_control(std::uint8_t type, const std::uint8_t* payload, std::size_t n, std::string* err);
  bool wait_frame(std::uint8_t type, std::vector<std::uint8_t>& payload, std::string* err);
  bool recv_some_blocking(MonoNs deadline, std::string* err);
  void note_text(const std::uint8_t* p, std::size_t n) noexcept;
  bool decode_data(const std::uint8_t* frame, std::size_t n, MonoNs stamp, bool kernel_stamp) noexcept;
  void append_stamp(std::size_t n, MonoNs stamp, bool kernel_stamp) noexcept;
  void consume_stamps(std::size_t n) noexcept;
  bool frame_stamp(std::size_t offset, std::size_t n, MonoNs& stamp, bool& kernel_stamp) const noexcept;
  bool build_plan(std::string* err);
  void latch(RtdeStatus s) noexcept;

  RtdeConfig cfg_{};
  int fd_ = -1;
  bool started_ = false;
  RtdeStatus fault_ = RtdeStatus::Ok;
  RtdeVersion version_{};
  std::uint8_t out_id_ = 0, in_id_ = 0;
  std::vector<std::string> out_names_, in_names_;
  std::vector<rtde::Type> out_types_, in_types_;
  std::vector<std::uint32_t> out_offsets_, in_offsets_;
  std::size_t out_size_ = 0;
  std::vector<Decode> plan_;
  std::vector<std::uint8_t> rx_;
  std::size_t rx_len_ = 0;
  struct RxStampSpan { std::size_t size = 0; MonoNs stamp = 0; bool kernel = false; };

  std::array<RxStampSpan, 2> rx_stamps_{};
  std::size_t rx_stamp_count_ = 0;
  std::vector<std::uint8_t> tx_;
  std::vector<std::uint8_t> last_payload_;
  RobotState scratch_{};
  RobotState latest_{};
  MonoNs latest_host_ns_ = 0;
  bool has_state_ = false;
  std::array<RobotState, kMaxBatch> batch_{};
  std::size_t batch_n_ = 0;
  RtdeStats stats_{};
  std::array<char, 256> last_text_{};
};

}
