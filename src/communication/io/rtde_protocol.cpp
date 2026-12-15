#include "io/rtde_protocol.hpp"

#include <fstream>

namespace tase::io::rtde {

namespace {
struct TypeInfo { Type t; const char* name; std::size_t size; };
constexpr TypeInfo kTypes[] = {
    {Type::Bool, "BOOL", 1},           {Type::Uint8, "UINT8", 1},
    {Type::Uint32, "UINT32", 4},       {Type::Uint64, "UINT64", 8},
    {Type::Int32, "INT32", 4},         {Type::Double, "DOUBLE", 8},
    {Type::Vector3d, "VECTOR3D", 24},  {Type::Vector6d, "VECTOR6D", 48},
    {Type::Vector6Int32, "VECTOR6INT32", 24}, {Type::Vector6Uint32, "VECTOR6UINT32", 24},
    {Type::NotFound, "NOT_FOUND", 0},  {Type::InUse, "IN_USE", 0},
};
}

Type parse_type(std::string_view s) noexcept {
  for (const auto& t : kTypes)
    if (s == t.name) return t.t;
  return Type::Unknown;
}
const char* type_name(Type t) noexcept {
  for (const auto& x : kTypes)
    if (x.t == t) return x.name;
  return "UNKNOWN";
}
std::size_t type_size(Type t) noexcept {
  for (const auto& x : kTypes)
    if (x.t == t) return x.size;
  return 0;
}

std::vector<std::string> split_csv(std::string_view s) {
  std::vector<std::string> out;
  std::size_t start = 0;
  if (s.empty()) return out;
  for (;;) {
    const auto comma = s.find(',', start);
    out.emplace_back(s.substr(start, comma == std::string_view::npos ? std::string_view::npos : comma - start));
    if (comma == std::string_view::npos) break;
    start = comma + 1;
  }
  return out;
}

std::string join_csv(const std::vector<std::string>& v) {
  std::string out;
  for (const auto& x : v) {
    if (!out.empty()) out += ',';
    out += x;
  }
  return out;
}

bool load_recipe_file(const std::string& path, std::vector<std::string>& out, std::string* err) {
  std::ifstream f(path);
  if (!f) {
    if (err) *err = "cannot open recipe " + path;
    return false;
  }
  out.clear();
  std::string line;
  while (std::getline(f, line)) {
    const auto hash = line.find('#');
    if (hash != std::string::npos) line.resize(hash);
    const auto a = line.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) continue;
    const auto b = line.find_last_not_of(" \t\r\n");
    out.push_back(line.substr(a, b - a + 1));
  }
  if (out.empty()) {
    if (err) *err = "empty recipe " + path;
    return false;
  }
  return true;
}

std::vector<std::uint8_t> make_frame(std::uint8_t type, const std::uint8_t* payload, std::size_t n) {
  if (n > kMaxFrame - kHeader || (n && !payload)) return {};
  std::vector<std::uint8_t> f(kHeader + n);
  put_u16(f.data(), static_cast<std::uint16_t>(kHeader + n));
  f[2] = type;
  if (n) std::memcpy(f.data() + kHeader, payload, n);
  return f;
}

}
