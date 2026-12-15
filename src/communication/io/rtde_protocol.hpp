#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <endian.h>
#include <string>
#include <string_view>
#include <vector>

namespace tase::io::rtde {

constexpr std::uint8_t kRequestProtocolVersion = 'V';
constexpr std::uint8_t kGetUrcontrolVersion = 'v';
constexpr std::uint8_t kTextMessage = 'M';
constexpr std::uint8_t kDataPackage = 'U';
constexpr std::uint8_t kSetupOutputs = 'O';
constexpr std::uint8_t kSetupInputs = 'I';
constexpr std::uint8_t kStart = 'S';
constexpr std::uint8_t kPause = 'P';
constexpr std::size_t kHeader = 3;
constexpr std::size_t kMaxFrame = 65535;

enum class Type : std::uint8_t {
  Bool, Uint8, Uint32, Uint64, Int32, Double, Vector3d, Vector6d, Vector6Int32, Vector6Uint32, NotFound, InUse, Unknown
};

Type parse_type(std::string_view s) noexcept;
const char* type_name(Type t) noexcept;
std::size_t type_size(Type t) noexcept;

inline void put_u16(std::uint8_t* p, std::uint16_t v) noexcept { v = htobe16(v); std::memcpy(p, &v, 2); }
inline void put_u32(std::uint8_t* p, std::uint32_t v) noexcept { v = htobe32(v); std::memcpy(p, &v, 4); }
inline void put_u64(std::uint8_t* p, std::uint64_t v) noexcept { v = htobe64(v); std::memcpy(p, &v, 8); }
inline void put_i32(std::uint8_t* p, std::int32_t v) noexcept { std::uint32_t u; std::memcpy(&u, &v, 4); put_u32(p, u); }
inline void put_f64(std::uint8_t* p, double v) noexcept { std::uint64_t u; std::memcpy(&u, &v, 8); put_u64(p, u); }
inline std::uint16_t get_u16(const std::uint8_t* p) noexcept { std::uint16_t v; std::memcpy(&v, p, 2); return be16toh(v); }
inline std::uint32_t get_u32(const std::uint8_t* p) noexcept { std::uint32_t v; std::memcpy(&v, p, 4); return be32toh(v); }
inline std::uint64_t get_u64(const std::uint8_t* p) noexcept { std::uint64_t v; std::memcpy(&v, p, 8); return be64toh(v); }
inline std::int32_t get_i32(const std::uint8_t* p) noexcept { const std::uint32_t u = get_u32(p); std::int32_t v; std::memcpy(&v, &u, 4); return v; }
inline double get_f64(const std::uint8_t* p) noexcept { const std::uint64_t u = get_u64(p); double v; std::memcpy(&v, &u, 8); return v; }

std::vector<std::string> split_csv(std::string_view s);
std::string join_csv(const std::vector<std::string>& v);

bool load_recipe_file(const std::string& path, std::vector<std::string>& out, std::string* err);

std::vector<std::uint8_t> make_frame(std::uint8_t type, const std::uint8_t* payload, std::size_t n);

}
