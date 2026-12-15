#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <type_traits>

namespace tase::log {

struct FieldInfo {
  const char* name;
  const char* ctype;
  std::uint32_t rows;
  std::uint32_t cols;
  std::uint32_t size;
  std::uint32_t offset;
  const char* unit;
  const char* doc;
  char kind;
};

template <class T> constexpr const char* ctype_name();
template <> constexpr const char* ctype_name<double>() { return "f64"; }
template <> constexpr const char* ctype_name<float>() { return "f32"; }
template <> constexpr const char* ctype_name<std::int64_t>() { return "i64"; }
template <> constexpr const char* ctype_name<std::uint64_t>() { return "u64"; }
template <> constexpr const char* ctype_name<std::int32_t>() { return "i32"; }
template <> constexpr const char* ctype_name<std::uint32_t>() { return "u32"; }
template <> constexpr const char* ctype_name<std::int16_t>() { return "i16"; }
template <> constexpr const char* ctype_name<std::uint16_t>() { return "u16"; }
template <> constexpr const char* ctype_name<std::int8_t>() { return "i8"; }
template <> constexpr const char* ctype_name<std::uint8_t>() { return "u8"; }
template <> constexpr const char* ctype_name<char>() { return "char"; }

struct RecordPrefix {
  std::uint64_t seq;
  std::uint64_t drops;
};
static_assert(sizeof(RecordPrefix) == 16);

template <class R> std::string schema_json(const std::string& meta_json = {});
std::string schema_json_impl(const char* record, const char* stream, int schema_version,
                             std::size_t struct_size, const FieldInfo* fields, std::size_t n,
                             const std::string& meta_json);

template <class R>
std::string schema_json(const std::string& meta_json) {
  const auto& f = R::kFields;
  return schema_json_impl(R::kRecordName, R::kStream, R::kSchemaVersion, sizeof(R), f.data(), f.size(),
                          meta_json);
}

}

#define TASE_LR_DECL_S(T, name, unit, doc) T name{};
#define TASE_LR_DECL_A(T, name, n, unit, doc) std::array<T, n> name{};
#define TASE_LR_DECL_M(T, name, r, c, unit, doc) std::array<T, (r) * (c)> name{};
#define TASE_LR_SIZE_S(T, name, unit, doc) +sizeof(T)
#define TASE_LR_SIZE_A(T, name, n, unit, doc) +sizeof(T) * (n)
#define TASE_LR_SIZE_M(T, name, r, c, unit, doc) +sizeof(T) * (r) * (c)
#define TASE_LR_COUNT_S(T, name, unit, doc) +1
#define TASE_LR_COUNT_A(T, name, n, unit, doc) +1
#define TASE_LR_COUNT_M(T, name, r, c, unit, doc) +1
#define TASE_LR_INFO_S(T, name, unit, doc) \
  ::tase::log::FieldInfo{#name, ::tase::log::ctype_name<T>(), 1, 1, sizeof(T), offsetof(Self, name), unit, doc, 'S'},
#define TASE_LR_INFO_A(T, name, n, unit, doc)                                                              \
  ::tase::log::FieldInfo{#name, ::tase::log::ctype_name<T>(), 1, (n), sizeof(T) * (n), offsetof(Self, name), \
                         unit, doc, 'A'},
#define TASE_LR_INFO_M(T, name, r, c, unit, doc)                                                       \
  ::tase::log::FieldInfo{#name, ::tase::log::ctype_name<T>(), (r), (c), sizeof(T) * (r) * (c),          \
                         offsetof(Self, name), unit, doc, 'M'},

#define TASE_LOG_RECORD(Name, stream, version, FIELDS)                                                \
  struct Name {                                                                                       \
    FIELDS(TASE_LR_DECL_S, TASE_LR_DECL_A, TASE_LR_DECL_M)                                            \
    static constexpr const char* kStream = stream;                                                   \
    static constexpr const char* kRecordName = #Name;                                                \
    static constexpr int kSchemaVersion = version;                                                   \
    static constexpr std::size_t kFieldCount = 0 FIELDS(TASE_LR_COUNT_S, TASE_LR_COUNT_A, TASE_LR_COUNT_M); \
    static constexpr std::size_t kPackedSize = 0 FIELDS(TASE_LR_SIZE_S, TASE_LR_SIZE_A, TASE_LR_SIZE_M);    \
    static const std::array<::tase::log::FieldInfo, kFieldCount> kFields;                             \
  };                                                                                                  \
  inline const std::array<::tase::log::FieldInfo, Name::kFieldCount> Name::kFields = [] {             \
    using Self = Name;                                                                                \
    return std::array<::tase::log::FieldInfo, Name::kFieldCount>{                                     \
        {FIELDS(TASE_LR_INFO_S, TASE_LR_INFO_A, TASE_LR_INFO_M)}};                                    \
  }();                                                                                                \
  static_assert(std::is_trivially_copyable_v<Name>, #Name " must be trivially copyable");            \
  static_assert(std::is_standard_layout_v<Name>, #Name " must be standard layout");                  \
  static_assert(sizeof(Name) == Name::kPackedSize, #Name " has implicit padding: reorder/pad fields"); \
  static_assert(sizeof(Name) % 8 == 0, #Name " size must be a multiple of 8");
