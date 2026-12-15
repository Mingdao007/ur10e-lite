#include "io/rtde_client.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <sys/socket.h>
#include <unistd.h>

#include "io/net.hpp"

namespace tase::io {

using namespace rtde;

const char* to_string(RtdeStatus s) noexcept {
  switch (s) {
    case RtdeStatus::Ok: return "ok";
    case RtdeStatus::Closed: return "closed";
    case RtdeStatus::IoError: return "io_error";
    case RtdeStatus::ProtocolError: return "protocol_error";
    case RtdeStatus::NotStarted: return "not_started";
    case RtdeStatus::WouldBlock: return "would_block";
  }
  return "?";
}

RtdeClient::~RtdeClient() { close(); }

void RtdeClient::append_stamp(std::size_t n, MonoNs stamp, bool kernel_stamp) noexcept {
  if (rx_stamp_count_ == 2) {

    rx_stamps_[0].size += rx_stamps_[1].size;
    rx_stamps_[0].stamp = std::min(rx_stamps_[0].stamp, rx_stamps_[1].stamp);
    rx_stamps_[0].kernel = rx_stamps_[0].kernel && rx_stamps_[1].kernel;
    rx_stamp_count_ = 1;
  }
  rx_stamps_[rx_stamp_count_++] = {n, stamp, kernel_stamp};
}

void RtdeClient::consume_stamps(std::size_t n) noexcept {
  while (n && rx_stamp_count_) {
    if (n < rx_stamps_[0].size) { rx_stamps_[0].size -= n; return; }
    n -= rx_stamps_[0].size;
    if (rx_stamp_count_ == 2) rx_stamps_[0] = rx_stamps_[1];
    --rx_stamp_count_;
  }
}

bool RtdeClient::frame_stamp(std::size_t offset, std::size_t n, MonoNs& stamp, bool& kernel_stamp) const noexcept {
  bool found = false;
  stamp = 0; kernel_stamp = true;
  for (std::size_t i = 0; i < rx_stamp_count_ && n; ++i) {
    const auto& span = rx_stamps_[i];
    if (offset >= span.size) { offset -= span.size; continue; }
    const std::size_t used = std::min(n, span.size - offset);
    if (used) {
      stamp = found ? std::min(stamp, span.stamp) : span.stamp;
      kernel_stamp = kernel_stamp && span.kernel;
      found = true; n -= used; offset = 0;
    }
  }
  return found && n == 0 && stamp > 0;
}

void RtdeClient::close() noexcept {
  started_ = false;
  close_fd(fd_);
}

void RtdeClient::latch(RtdeStatus s) noexcept {
  if (fault_ == RtdeStatus::Ok) fault_ = s;
  started_ = false;
}

bool RtdeClient::send_control(std::uint8_t type, const std::uint8_t* payload, std::size_t n, std::string* err) {
  if (n > kMaxFrame - kHeader) { if (err) *err = "RTDE control frame too large"; return false; }
  const auto f = make_frame(type, payload, n);
  if (!send_all_timeout(fd_, f.data(), f.size(), cfg_.timeout_ms)) {
    if (err) *err = std::string("RTDE send '") + char(type) + "' failed: " + std::strerror(errno);
    return false;
  }
  return true;
}

bool RtdeClient::recv_some_blocking(MonoNs deadline, std::string* err) {
  for (;;) {
    const int ms = ms_until(deadline);
    if (ms <= 0) { if (err) *err = "RTDE response timeout"; return false; }
    const int r = wait_readable(fd_, ms);
    if (r < 0) { if (err) *err = "RTDE poll failed"; return false; }
    if (r == 0) continue;
    if (rx_len_ >= rx_.size()) { if (err) *err = "RTDE rx overflow"; return false; }
    RecvStamp st;
    const ssize_t n = recv_stamped(fd_, rx_.data() + rx_len_, rx_.size() - rx_len_, &st);
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) continue;
    if (n <= 0) { if (err) *err = n == 0 ? "RTDE peer closed" : std::string("RTDE recv: ") + std::strerror(errno); return false; }
    append_stamp(static_cast<std::size_t>(n), st.kernel_mono >= 0 ? st.kernel_mono : st.host_ns, st.kernel_mono >= 0);
    rx_len_ += static_cast<std::size_t>(n);

    latest_host_ns_ = st.host_ns;
    scratch_.received_ns = st.kernel_mono >= 0 ? st.kernel_mono : st.host_ns;
    scratch_.received_kernel_timestamp = st.kernel_mono >= 0;
    return true;
  }
}

void RtdeClient::note_text(const std::uint8_t* p, std::size_t n) noexcept {
  ++stats_.text_messages;

  std::size_t out = 0;
  auto put = [&](const std::uint8_t* s, std::size_t k) {
    for (std::size_t i = 0; i < k && out + 1 < last_text_.size(); ++i) last_text_[out++] = static_cast<char>(s[i]);
  };
  if (n >= 1 && 1u + p[0] <= n) {
    const std::size_t ml = p[0];
    const std::uint8_t* msg = p + 1;
    if (1 + ml + 1 <= n && 1 + ml + 1 + p[1 + ml] <= n) {
      put(p + 2 + ml, p[1 + ml]);
      put(reinterpret_cast<const std::uint8_t*>(": "), 2);
    }
    put(msg, ml);
  } else {
    put(p, n);
  }
  last_text_[out] = 0;
}

bool RtdeClient::wait_frame(std::uint8_t type, std::vector<std::uint8_t>& payload, std::string* err) {
  const MonoNs deadline = mono_now() + static_cast<MonoNs>(cfg_.timeout_ms) * 1000000LL;
  for (;;) {
    while (rx_len_ >= kHeader) {
      const std::size_t len = get_u16(rx_.data());
      if (len < kHeader) { if (err) *err = "RTDE invalid frame length"; return false; }
      if (rx_len_ < len) break;
      const std::uint8_t t = rx_[2];
      const bool match = t == type;
      if (match) payload.assign(rx_.begin() + kHeader, rx_.begin() + static_cast<std::ptrdiff_t>(len));
      else if (t == kTextMessage) note_text(rx_.data() + kHeader, len - kHeader);
      else if (t != kDataPackage) ++stats_.other_frames;
      std::memmove(rx_.data(), rx_.data() + len, rx_len_ - len);
      rx_len_ -= len;
      consume_stamps(len);
      if (match) return true;
    }
    if (!recv_some_blocking(deadline, err)) return false;
  }
}

bool RtdeClient::build_plan(std::string* err) {
  plan_.clear();
  out_offsets_.clear();
  std::uint32_t off = 1;
  struct Want { const char* name; Type type; Op op; void* dst; };
  RobotState& s = scratch_;
  std::vector<Want> wants = {
      {"timestamp", Type::Double, Op::F64, &s.robot_timestamp},
      {"actual_q", Type::Vector6d, Op::V6, s.q.data()},
      {"target_q", Type::Vector6d, Op::V6, s.target_q.data()},
      {"actual_qd", Type::Vector6d, Op::V6, s.qd.data()},
      {"target_qd", Type::Vector6d, Op::V6, s.target_qd.data()},
      {"actual_TCP_pose", Type::Vector6d, Op::V6, s.tcp_pose.data()},
      {"actual_TCP_speed", Type::Vector6d, Op::V6, s.tcp_speed.data()},
      {"target_TCP_pose", Type::Vector6d, Op::V6, s.target_tcp_pose.data()},
      {"tcp_offset", Type::Vector6d, Op::V6, s.tcp_offset.data()},
      {"actual_current", Type::Vector6d, Op::V6, s.actual_current.data()},
      {"target_current", Type::Vector6d, Op::V6, s.target_current.data()},
      {"ft_raw_wrench", Type::Vector6d, Op::V6, s.ft_raw_wrench.data()},
      {"ft_wrench_offset_from_zeroing", Type::Vector6d, Op::V6, s.ft_wrench_offset_from_zeroing.data()},
      {"ft_expected_wrench_from_gravity", Type::Vector6d, Op::V6, s.ft_expected_wrench_from_gravity.data()},
      {"actual_current_as_torque", Type::Vector6d, Op::V6, s.current_as_torque.data()},
      {"target_moment", Type::Vector6d, Op::V6, s.target_moment.data()},
      {"joint_temperatures", Type::Vector6d, Op::V6, s.joint_temperatures.data()},
      {"robot_status_bits", Type::Uint32, Op::U32, &s.robot_status_bits},
      {"payload", Type::Double, Op::F64, &s.payload_mass},
      {"payload_cog", Type::Vector3d, Op::V3, s.payload_cog.data()},
      {"speed_scaling", Type::Double, Op::F64, &s.speed_scaling},
      {"target_speed_fraction", Type::Double, Op::F64, &s.target_speed_fraction},
      {"robot_mode", Type::Int32, Op::I32, &s.robot_mode},
      {"safety_mode", Type::Int32, Op::I32, &s.safety_mode},
      {"runtime_state", Type::Uint32, Op::U32, &s.runtime_state},
      {"output_double_register_24", Type::Double, Op::F64, &s.out_double24},
  };
  std::vector<std::string> names;names.reserve(32);
  for (int i = 24; i <= 34; ++i) names.push_back("output_int_register_" + std::to_string(i));
  for (int i = 35; i <= 42; ++i) names.push_back("output_int_register_" + std::to_string(i));
  for (int i = 40; i <= 47; ++i) names.push_back("output_double_register_" + std::to_string(i));
  for (int i = 0; i < 11; ++i) wants.push_back({names[i].c_str(), Type::Int32, Op::I32, &s.out_int[i]});
  for (int i = 0; i < 8; ++i) wants.push_back({names[11 + i].c_str(), Type::Int32, Op::I32, &s.out_int35[i]});
  for (int i = 0; i < 8; ++i) wants.push_back({names[19 + i].c_str(), Type::Double, Op::F64, &s.out_double40[i]});
  for (std::size_t i = 0; i < out_names_.size(); ++i) {
    const Type t = out_types_[i];
    out_offsets_.push_back(off);
    if (t == Type::NotFound || t == Type::InUse || t == Type::Unknown) {
      if (cfg_.strict_outputs) {
        if (err) *err = "RTDE output field " + out_names_[i] + " -> " + type_name(t);
        return false;
      }
      continue;
    }
    for (const auto& w : wants) {
      if (out_names_[i] != w.name) continue;
      if (t != w.type) {
        if (err) *err = "RTDE output field " + out_names_[i] + " type " + type_name(t) + " != " + type_name(w.type);
        return false;
      }
      plan_.push_back({off, w.op, w.dst});
      if(out_names_[i]=="joint_temperatures")s.joint_temperatures_present=true;
      if(out_names_[i]=="robot_status_bits")s.robot_status_bits_present=true;
      if(out_names_[i]=="tcp_offset")s.tcp_offset_present=true;
      if(w.dst==s.actual_current.data())s.actual_current_present=true;
      if(w.dst==s.target_current.data())s.target_current_present=true;
      if(w.dst==s.ft_raw_wrench.data())s.ft_raw_wrench_present=true;
      if(w.dst==s.ft_wrench_offset_from_zeroing.data())s.ft_wrench_offset_from_zeroing_present=true;
      if(w.dst==s.ft_expected_wrench_from_gravity.data())s.ft_expected_wrench_from_gravity_present=true;
      if(out_names_[i]=="target_q")s.target_q_present=true;
      if(out_names_[i]=="target_TCP_pose")s.target_tcp_pose_present=true;
      if(out_names_[i]=="target_qd")s.target_qd_present=true;
    }
    off += static_cast<std::uint32_t>(type_size(t));
  }
  out_size_ = off;
  return true;
}

bool RtdeClient::open(const RtdeConfig& cfg, std::string* err) {
  close();
  cfg_ = cfg;
  scratch_ = {}; latest_ = {};
  fault_ = RtdeStatus::Ok;
  stats_ = {};
  has_state_ = false;
  batch_n_ = 0;
  last_text_[0] = 0;
  if (cfg_.outputs.empty() || !(cfg_.frequency_hz > 0) || cfg_.timeout_ms <= 0) {
    if (err) *err = "RTDE config: empty outputs or bad frequency/timeout";
    return false;
  }
  rx_.assign(kRxCap, 0);
  rx_len_ = 0;
  rx_stamp_count_ = 0;
  fd_ = tcp_connect(cfg_.host, cfg_.port, cfg_.timeout_ms, err);
  if (fd_ < 0) return false;
  enable_kernel_timestamps(fd_);
  auto fail = [&](const std::string& m) { if (err && !m.empty()) *err = m; close(); return false; };
  std::vector<std::uint8_t> p;

  std::uint8_t ver[2];
  put_u16(ver, 2);
  if (!send_control(kRequestProtocolVersion, ver, 2, err) || !wait_frame(kRequestProtocolVersion, p, err)) return fail("");
  if (p.size() != 1 || p[0] != 1) return fail("RTDE protocol v2 refused");

  if (!send_control(kGetUrcontrolVersion, nullptr, 0, err) || !wait_frame(kGetUrcontrolVersion, p, err)) return fail("");
  if (p.size() != 16) return fail("RTDE URControl version reply size " + std::to_string(p.size()));
  version_ = {get_u32(p.data()), get_u32(p.data() + 4), get_u32(p.data() + 8), get_u32(p.data() + 12)};

  {
    const std::string names = join_csv(cfg_.outputs);
    std::vector<std::uint8_t> payload(8 + names.size());
    put_f64(payload.data(), cfg_.frequency_hz);
    std::memcpy(payload.data() + 8, names.data(), names.size());
    if (!send_control(kSetupOutputs, payload.data(), payload.size(), err) || !wait_frame(kSetupOutputs, p, err)) return fail("");
    if (p.empty()) return fail("RTDE setup outputs reply empty");
    out_id_ = p[0];
    out_names_ = cfg_.outputs;
    out_types_.clear();
    for (const auto& s : split_csv(std::string_view(reinterpret_cast<const char*>(p.data()) + 1, p.size() - 1)))
      out_types_.push_back(parse_type(s));
    if (out_types_.size() != out_names_.size())
      return fail("RTDE setup outputs: " + std::to_string(out_types_.size()) + " types for " +
                  std::to_string(out_names_.size()) + " names");
    if (out_id_ == 0 && cfg_.strict_outputs) {
      std::string bad;
      for (std::size_t i = 0; i < out_types_.size(); ++i)
        if (type_size(out_types_[i]) == 0) bad += out_names_[i] + "=" + type_name(out_types_[i]) + " ";
      return fail("RTDE setup outputs refused (recipe id 0) " + bad);
    }
    if (!build_plan(err)) return fail("");
    last_payload_.assign(out_size_, 0);
  }

  in_names_.clear(); in_types_.clear(); in_offsets_.clear(); tx_.clear(); in_id_ = 0;
  if (!cfg_.inputs.empty()) {
    const std::string names = join_csv(cfg_.inputs);
    if (!send_control(kSetupInputs, reinterpret_cast<const std::uint8_t*>(names.data()), names.size(), err) ||
        !wait_frame(kSetupInputs, p, err))
      return fail("");
    if (p.empty()) return fail("RTDE setup inputs reply empty");
    in_id_ = p[0];
    in_names_ = cfg_.inputs;
    for (const auto& s : split_csv(std::string_view(reinterpret_cast<const char*>(p.data()) + 1, p.size() - 1)))
      in_types_.push_back(parse_type(s));
    if (in_types_.size() != in_names_.size()) return fail("RTDE setup inputs type count mismatch");
    std::string bad;
    std::uint32_t off = kHeader + 1;
    for (std::size_t i = 0; i < in_types_.size(); ++i) {
      in_offsets_.push_back(off);
      if (type_size(in_types_[i]) == 0) bad += in_names_[i] + "=" + type_name(in_types_[i]) + " ";
      off += static_cast<std::uint32_t>(type_size(in_types_[i]));
    }
    if (in_id_ == 0 || !bad.empty()) return fail("RTDE setup inputs refused: " + bad);
    tx_.assign(off, 0);
    put_u16(tx_.data(), static_cast<std::uint16_t>(off));
    tx_[2] = kDataPackage;
    tx_[3] = in_id_;
  }
  return true;
}

bool RtdeClient::start(std::string* err) {
  if (fd_ < 0) { if (err) *err = "RTDE not open"; return false; }
  std::vector<std::uint8_t> p;
  if (!send_control(kStart, nullptr, 0, err) || !wait_frame(kStart, p, err)) return false;
  if (p.size() != 1 || p[0] != 1) { if (err) *err = "RTDE start refused"; return false; }
  started_ = true;

  return true;
}

bool RtdeClient::pause(std::string* err) {
  if (fd_ < 0) { if (err) *err = "RTDE not open"; return false; }
  std::vector<std::uint8_t> p;
  started_ = false;
  if (!send_control(kPause, nullptr, 0, err) || !wait_frame(kPause, p, err)) return false;
  if (p.size() != 1 || p[0] != 1) { if (err) *err = "RTDE pause refused"; return false; }
  return true;
}

bool RtdeClient::decode_data(const std::uint8_t* f, std::size_t n, MonoNs stamp, bool kernel_stamp) noexcept {

  if (n != kHeader + out_size_ || f[kHeader] != out_id_) return false;
  const std::uint8_t* p = f + kHeader;
  for (const auto& d : plan_) {
    const std::uint8_t* src = p + d.off;
    switch (d.op) {
      case Op::F64: *static_cast<double*>(d.dst) = get_f64(src); break;
      case Op::V3: for (int i = 0; i < 3; ++i) static_cast<double*>(d.dst)[i] = get_f64(src + 8 * i); break;
      case Op::V6: for (int i = 0; i < 6; ++i) static_cast<double*>(d.dst)[i] = get_f64(src + 8 * i); break;
      case Op::I32: *static_cast<std::int32_t*>(d.dst) = get_i32(src); break;
      case Op::U32: *static_cast<std::int32_t*>(d.dst) = static_cast<std::int32_t>(get_u32(src)); break;
    }
  }
  scratch_.joint_temperatures_valid_mask=0;
  if(scratch_.joint_temperatures_present)
    for(int j=0;j<6;++j)if(std::isfinite(scratch_.joint_temperatures[j]))
      scratch_.joint_temperatures_valid_mask|=std::uint8_t(1u<<j);
  std::memcpy(last_payload_.data(), p, out_size_);
  scratch_.received_ns = stamp;
  scratch_.received_kernel_timestamp = kernel_stamp;
  if (has_state_ && !(scratch_.robot_timestamp > latest_.robot_timestamp)) ++stats_.timestamp_repeats;
  latest_ = scratch_;
  has_state_ = true;
  if (batch_n_ < kMaxBatch) batch_[batch_n_++] = scratch_;
  else { batch_[kMaxBatch - 1] = scratch_; ++stats_.states_overwritten; }
  ++stats_.data_packages;
  return true;
}

RtdeStatus RtdeClient::on_readable(MonoNs ) noexcept {
  batch_n_ = 0;
  if (fault_ != RtdeStatus::Ok) return fault_;
  if (fd_ < 0) return RtdeStatus::NotStarted;
  for (;;) {

    std::size_t pos = 0;
    while (rx_len_ - pos >= kHeader) {
      const std::size_t len = get_u16(rx_.data() + pos);
      if (len < kHeader) { ++stats_.decode_errors; latch(RtdeStatus::ProtocolError); return fault_; }
      if (rx_len_ - pos < len) break;
      const std::uint8_t t = rx_[pos + 2];
      if (t == kDataPackage) {
        MonoNs stamp; bool kernel_stamp;
        if (!frame_stamp(pos, len, stamp, kernel_stamp) || !decode_data(rx_.data() + pos, len, stamp, kernel_stamp)) {
          ++stats_.decode_errors;
          latch(RtdeStatus::ProtocolError);
          return fault_;
        }
      } else if (t == kTextMessage) {
        note_text(rx_.data() + pos + kHeader, len - kHeader);
      } else {
        ++stats_.other_frames;
      }
      pos += len;
    }
    if (pos) {
      std::memmove(rx_.data(), rx_.data() + pos, rx_len_ - pos);
      rx_len_ -= pos;
      consume_stamps(pos);
    }
    RecvStamp st;
    const ssize_t n = recv_stamped(fd_, rx_.data() + rx_len_, rx_.size() - rx_len_, &st);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) return RtdeStatus::Ok;
      if (errno == EINTR) continue;
      latch(RtdeStatus::IoError);
      return fault_;
    }
    if (n == 0) { latch(RtdeStatus::Closed); return fault_; }
    ++stats_.recv_calls;
    append_stamp(static_cast<std::size_t>(n), st.kernel_mono >= 0 ? st.kernel_mono : st.host_ns, st.kernel_mono >= 0);
    rx_len_ += static_cast<std::size_t>(n);
    latest_host_ns_ = st.host_ns;
    if (st.kernel_mono >= 0) { scratch_.received_ns = st.kernel_mono; ++stats_.kernel_stamps; }
    else scratch_.received_ns = st.host_ns;
    scratch_.received_kernel_timestamp = st.kernel_mono >= 0;
  }
}

int RtdeClient::input_index(std::string_view name) const noexcept {
  for (std::size_t i = 0; i < in_names_.size(); ++i)
    if (in_names_[i] == name) return static_cast<int>(i);
  return -1;
}

int RtdeClient::output_index(std::string_view name) const noexcept {
  for (std::size_t i = 0; i < out_names_.size(); ++i)
    if (out_names_[i] == name) return static_cast<int>(i);
  return -1;
}

bool RtdeClient::latest_double(int i, double& v) const noexcept {
  if (i < 0 || static_cast<std::size_t>(i) >= out_types_.size() || out_types_[i] != Type::Double || !has_state_) return false;
  v = get_f64(last_payload_.data() + out_offsets_[i]);
  return true;
}

bool RtdeClient::latest_int(int i, std::int64_t& v) const noexcept {
  if (i < 0 || static_cast<std::size_t>(i) >= out_types_.size() || !has_state_) return false;
  const std::uint8_t* p = last_payload_.data() + out_offsets_[i];
  switch (out_types_[i]) {
    case Type::Bool: case Type::Uint8: v = p[0]; return true;
    case Type::Int32: v = get_i32(p); return true;
    case Type::Uint32: v = get_u32(p); return true;
    case Type::Uint64: v = static_cast<std::int64_t>(get_u64(p)); return true;
    default: return false;
  }
}

bool RtdeClient::latest_vector6_double(int i, Arr6& v) const noexcept {
  if (i < 0 || static_cast<std::size_t>(i) >= out_types_.size() || !has_state_ ||
      out_types_[i] != Type::Vector6d) return false;
  const std::uint8_t* p = last_payload_.data() + out_offsets_[i];
  for (std::size_t k = 0; k < v.size(); ++k) v[k] = get_f64(p + k * sizeof(double));
  return true;
}

bool RtdeClient::latest_vector6_int32(int i, std::array<std::int32_t, 6>& v) const noexcept {
  if (i < 0 || static_cast<std::size_t>(i) >= out_types_.size() || !has_state_ ||
      out_types_[i] != Type::Vector6Int32) return false;
  const std::uint8_t* p = last_payload_.data() + out_offsets_[i];
  for (std::size_t k = 0; k < v.size(); ++k) v[k] = get_i32(p + k * sizeof(std::int32_t));
  return true;
}

bool RtdeClient::set_input(int i, double v) noexcept {
  if (i < 0 || static_cast<std::size_t>(i) >= in_types_.size()) return false;
  if (!std::isfinite(v)) return false;
  if (in_types_[i] == Type::Double) { put_f64(tx_.data() + in_offsets_[i], v); return true; }
  if (v < -0x1p63 || v >= 0x1p63 || v != std::floor(v)) return false;
  return set_input_int(i, static_cast<std::int64_t>(v));
}

bool RtdeClient::set_input_int(int i, std::int64_t v) noexcept {
  if (i < 0 || static_cast<std::size_t>(i) >= in_types_.size()) return false;
  std::uint8_t* p = tx_.data() + in_offsets_[i];
  switch (in_types_[i]) {
    case Type::Bool: if (v != 0 && v != 1) return false; p[0] = static_cast<std::uint8_t>(v); return true;
    case Type::Uint8: if (v < 0 || v > 255) return false; p[0] = static_cast<std::uint8_t>(v); return true;
    case Type::Int32: if (v < INT32_MIN || v > INT32_MAX) return false; put_i32(p, static_cast<std::int32_t>(v)); return true;
    case Type::Uint32: if (v < 0 || v > UINT32_MAX) return false; put_u32(p, static_cast<std::uint32_t>(v)); return true;
    case Type::Uint64: if (v < 0) return false; put_u64(p, static_cast<std::uint64_t>(v)); return true;
    case Type::Double: put_f64(p, static_cast<double>(v)); return true;
    default: return false;
  }
}

RtdeStatus RtdeClient::send_inputs() noexcept {
  if (fault_ != RtdeStatus::Ok) return fault_;
  if (fd_ < 0 || tx_.empty()) return RtdeStatus::NotStarted;
  ssize_t n;
  do n = ::send(fd_, tx_.data(), tx_.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
  while (n < 0 && errno == EINTR);
  if (n == static_cast<ssize_t>(tx_.size())) { ++stats_.inputs_sent; return RtdeStatus::Ok; }
  if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return RtdeStatus::WouldBlock;

  latch(RtdeStatus::IoError);
  ::shutdown(fd_, SHUT_RDWR);
  return fault_;
}

}
