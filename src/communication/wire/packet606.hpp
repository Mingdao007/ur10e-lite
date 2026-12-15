#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace tase::wire {

#define TASE_PACKET606_SLOTS(X)                     \
  X(normal_load_n, 0, D, "N")                       \
  X(force_norm_n, 1, D, "N")                        \
  X(heartbeat, 2, D, "")                            \
  X(sensor_fresh, 3, D, "bool")                     \
  X(stop_request, 4, D, "bool")                     \
  X(eoat_get_ack, 5, D, "bool")                     \
  X(torque_norm_nm, 6, D, "N*m")                    \
  X(wrench_fx_n, 7, D, "N")                         \
  X(wrench_fy_n, 8, D, "N")                         \
  X(wrench_fz_n, 9, D, "N")                         \
  X(wrench_mx_nm, 10, D, "N*m")                     \
  X(wrench_my_nm, 11, D, "N*m")                     \
  X(wrench_mz_nm, 12, D, "N*m")                     \
  X(qdot_0, 13, D, "rad/s")                         \
  X(qdot_1, 14, D, "rad/s")                         \
  X(qdot_2, 15, D, "rad/s")                         \
  X(qdot_3, 16, D, "rad/s")                         \
  X(qdot_4, 17, D, "rad/s")                         \
  X(qdot_5, 18, D, "rad/s")                         \
  X(cmd_valid, 19, D, "bool")                       \
  X(internal_setpoint_n, 20, D, "N")                \
  X(filtered_normal_n, 21, D, "N")                  \
  X(packet_sequence, 22, D, "")                     \
  X(layout_tag, 23, D, "")                          \
  X(baseline_successes, 24, I, "")                  \
  X(command_mode, 25, I, "")                        \
  X(one_newton_latched, 26, I, "")                  \
  X(session_command, 27, I, "")                     \
  X(session_sequence, 28, I, "")                    \
  X(session_epoch, 29, I, "")                       \
  X(attempt_ordinal, 30, I, "")                     \
  X(attempt_kind, 31, I, "")                        \
  X(candidate_token, 32, I, "")                     \
  X(source_robot_timestamp, 33, M, "s")             \
  X(prepared_host_s, 34, M, "s")                    \
  X(path_end_ordinal, 35, I, "")

enum Slot : int {
#define TASE_SLOT_ENUM(name, slot, kind, unit) name = slot,
  TASE_PACKET606_SLOTS(TASE_SLOT_ENUM)
#undef TASE_SLOT_ENUM
};
constexpr int kSlots = 36;
constexpr int kQdot = qdot_0;
constexpr double kLayoutTag = 606.0;
enum class CommandMode : int { Hold = 0, Baseline = 1, Stop = 4 };
enum class SessionCommand : int { Hold = 0, Arm = 1, Stop = 3 };
enum class AttemptKind : int { BatchA = 2 };
constexpr int kHostPreparationTpCapability = 618008;
enum TpState : int { kBaseline = 21, kReadyHomeNext = 78, kStopped = 90 };

struct SlotInfo { const char* name; int slot; char kind; const char* unit; };
extern const std::array<SlotInfo, kSlots> kSlotTable;

using Packet = std::array<double, kSlots>;

constexpr std::size_t kMaxWire = 2048;
std::size_t encode_ascii30(const Packet& c, char* out, std::size_t cap) noexcept;

using TpInbox = std::array<double, 34>;
bool tp_decode(const std::array<double, 30>& raw, TpInbox& inbox) noexcept;
bool parse_ascii30(const char* s, std::size_t n, std::array<double, 30>& raw) noexcept;

}
