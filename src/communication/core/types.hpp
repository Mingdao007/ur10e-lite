#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <Eigen/Core>

namespace tase {

using Vec3 = Eigen::Matrix<double, 3, 1>;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat3 = Eigen::Matrix<double, 3, 3>;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using Arr6 = std::array<double, 6>;

using MonoNs = std::int64_t;

struct RobotState {
  MonoNs received_ns = 0;
  bool received_kernel_timestamp = false;
  double robot_timestamp = 0;
  Arr6 q{}, qd{}, target_qd{}, tcp_pose{}, tcp_speed{}, tcp_offset{};
  Arr6 actual_current{}, current_as_torque{}, target_moment{};
  Arr6 target_current{}, ft_raw_wrench{}, ft_wrench_offset_from_zeroing{}, ft_expected_wrench_from_gravity{};
  bool actual_current_present=false, target_current_present=false, ft_raw_wrench_present=false;
  bool ft_wrench_offset_from_zeroing_present=false, ft_expected_wrench_from_gravity_present=false;
  double payload_mass = 0;
  std::array<double, 3> payload_cog{};
  double speed_scaling = 0;
  double target_speed_fraction = std::numeric_limits<double>::quiet_NaN();
  std::int32_t robot_mode = 0, safety_mode = 0, runtime_state = 0;
  std::array<std::int32_t, 11> out_int{};
  double out_double24 = 0;
  std::array<double, 8> out_double40{};
  std::array<std::int32_t, 8> out_int35{};

  Arr6 joint_temperatures{};
  std::uint8_t joint_temperatures_valid_mask=0;
  bool joint_temperatures_present=false;
  std::int32_t robot_status_bits=0;
  bool robot_status_bits_present=false;
  bool tcp_offset_present=false;
  bool target_qd_present=false;

  Arr6 target_q{};
  bool target_q_present=false;
  Arr6 target_tcp_pose{};
  bool target_tcp_pose_present=false;

  std::int32_t tp_epoch() const { return out_int[0]; }
  std::int32_t tp_ordinal() const { return out_int[1]; }
  std::int32_t tp_state() const { return out_int[2]; }
  std::int32_t tp_token() const { return out_int[3]; }
  std::int32_t tp_reason() const { return out_int[4]; }
  std::int32_t tp_consumed_session_seq() const { return out_int[5]; }
  std::int32_t tp_kind() const { return out_int[6]; }
  std::int32_t tp_return_guard() const { return out_int[7]; }
};

struct KwrFrame {
  std::uint64_t sequence = 0;
  MonoNs kernel_rx_ns = -1;
  MonoNs recv_return_ns = 0;
  MonoNs decoded_ns = -1;
  std::uint64_t recv_chunk = 0;
  std::uint64_t dropped_bytes_before = 0;
  std::uint16_t batch_index = 0, batch_count = 0;
  std::array<std::uint8_t, 28> wire{};
  bool wire_valid = false;
  std::array<double, 6> raw_kg{};
  std::array<double, 6> wrench{};
};

constexpr double kGravity = 9.80665;

}
