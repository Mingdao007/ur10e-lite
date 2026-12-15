#pragma once

#include "core/types.hpp"
#include "io/rtde_protocol.hpp"
#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <ostream>
#include <span>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <vector>

namespace wire_test {
namespace rtde_detail {
namespace rt = tase::io::rtde;
using Bytes = std::vector<std::uint8_t>;
inline constexpr std::uint8_t recipe_id = 1;

inline void transfer(int fd, std::span<std::uint8_t> bytes, bool writing) {
    while (!bytes.empty()) {
        const auto n = writing ? ::send(fd, bytes.data(), bytes.size(), MSG_NOSIGNAL)
                               : ::recv(fd, bytes.data(), bytes.size(), 0);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) throw std::runtime_error(writing ? "RTDE send failed" : "RTDE receive failed");
        bytes = bytes.subspan(static_cast<std::size_t>(n));
    }
}

inline auto reply(int fd, std::uint8_t command, const Bytes& data) {
    auto frame = rt::make_frame(command, data.data(), data.size());
    transfer(fd, frame, true);
    return frame;
}

inline void fields(const tase::RobotState& s, auto emit) {
    using rt::Type;
    const auto vector6 = [](std::uint8_t* p, const tase::Arr6& v) {
        for (double x : v) { rt::put_f64(p, x); p += sizeof(double); }
    };
    emit("timestamp", Type::Double, rt::put_f64, s.robot_timestamp);
    emit("actual_q", Type::Vector6d, vector6, s.q);
    emit("actual_qd", Type::Vector6d, vector6, s.qd);
    emit("actual_current", Type::Vector6d, vector6, s.actual_current);
    emit("target_current", Type::Vector6d, vector6, s.target_current);
    emit("actual_current_as_torque", Type::Vector6d, vector6, s.current_as_torque);
    emit("ft_raw_wrench", Type::Vector6d, vector6, s.ft_raw_wrench);
    emit("ft_wrench_offset_from_zeroing", Type::Vector6d, vector6, s.ft_wrench_offset_from_zeroing);
    emit("ft_expected_wrench_from_gravity", Type::Vector6d, vector6, s.ft_expected_wrench_from_gravity);
    emit("actual_TCP_speed", Type::Vector6d, vector6, s.tcp_speed);
    emit("target_qd", Type::Vector6d, vector6, s.target_qd);
    emit("actual_TCP_pose", Type::Vector6d, vector6, s.tcp_pose);
    emit("robot_mode", Type::Int32, rt::put_i32, s.robot_mode);
    emit("safety_mode", Type::Int32, rt::put_i32, s.safety_mode);
    emit("safety_status", Type::Int32, rt::put_i32, s.safety_mode);
    emit("runtime_state", Type::Uint32, rt::put_u32, static_cast<std::uint32_t>(s.runtime_state));
    emit("speed_scaling", Type::Double, rt::put_f64, s.speed_scaling);
    emit("target_speed_fraction", Type::Double, rt::put_f64, s.target_speed_fraction);
    emit("output_double_register_24", Type::Double, rt::put_f64, s.out_double24);
    for (std::size_t reg = 24; reg <= 42; ++reg) {
        const auto value = reg < 35 ? s.out_int[reg - 24] : s.out_int35[reg - 35];
        emit("output_int_register_" + std::to_string(reg), Type::Int32, rt::put_i32, value);
    }
    for (std::size_t i = 0; i < s.out_double40.size(); ++i)
        emit("output_double_register_" + std::to_string(40 + i), Type::Double, rt::put_f64, s.out_double40[i]);
}
}

inline std::vector<std::string> outputs() {
    std::vector<std::string> names;
    rtde_detail::fields({}, [&](const auto& name, auto, auto, const auto&) { names.emplace_back(name); });
    return names;
}

inline double handshake(int fd,bool passive) {
    using namespace rtde_detail;
    const auto expect = [fd](std::uint8_t command, std::size_t size = 0) {
        std::uint8_t header[rt::kHeader];
        transfer(fd, header, false);
        if (header[2] != command || rt::get_u16(header) != rt::kHeader + size)
            throw std::runtime_error("RTDE unexpected command or length");
        Bytes data(size);
        transfer(fd, data, false);
        return data;
    };
    const auto version = expect(rt::kRequestProtocolVersion, 2);
    if (rt::get_u16(version.data()) != 2) throw std::runtime_error("RTDE v2 required");
    reply(fd, rt::kRequestProtocolVersion, {1});

    expect(rt::kGetUrcontrolVersion);
    Bytes controller(16);
    rt::put_u32(controller.data(), 5);
    reply(fd, rt::kGetUrcontrolVersion, controller);

    const auto names = rt::join_csv(outputs());
    const auto setup = expect(rt::kSetupOutputs, sizeof(double) + names.size());
    if (rt::get_f64(setup.data()) != 500.0) throw std::runtime_error("RTDE frequency mismatch");
    if (std::memcmp(setup.data() + sizeof(double), names.data(), names.size()) != 0)
        throw std::runtime_error("RTDE outputs mismatch");
    std::vector<std::string> types;
    fields({}, [&](const auto&, rt::Type type, auto, const auto&) { types.emplace_back(rt::type_name(type)); });
    const auto csv = rt::join_csv(types);
    Bytes recipe{recipe_id};
    recipe.insert(recipe.end(), csv.begin(), csv.end());
    reply(fd, rt::kSetupOutputs, recipe);
    constexpr std::uint8_t inputId=2;
    if(!passive) {
        const std::string name="input_double_register_47";
        const auto request=expect(rt::kSetupInputs,name.size());
        if(!std::equal(request.begin(),request.end(),name.begin())) throw std::runtime_error("RTDE watchdog recipe");
        reply(fd,rt::kSetupInputs,{inputId,'D','O','U','B','L','E'});
    }
    expect(rt::kStart);
    reply(fd, rt::kStart, {1});
    if(passive) return 0.;
    const auto data=expect(rt::kDataPackage,1+sizeof(double));
    if(data[0]!=inputId) throw std::runtime_error("RTDE watchdog input id");
    return rt::get_f64(data.data()+1);
}

inline auto stateFrame(const tase::RobotState& state) {
    using namespace rtde_detail;
    Bytes data{recipe_id};
    fields(state, [&](const auto&, rt::Type type, auto put, const auto& value) {
        const auto offset = data.size();
        data.resize(offset + rt::type_size(type));
        put(data.data() + offset, value);
    });
    return rt::make_frame(rt::kDataPackage, data.data(), data.size());
}

inline void report(int fd, const tase::RobotState& state, std::ostream& raw) {
    auto frame = stateFrame(state);
    rtde_detail::transfer(fd, frame, true);
    raw.write(reinterpret_cast<const char*>(frame.data()), static_cast<std::streamsize>(frame.size()));
}
}
