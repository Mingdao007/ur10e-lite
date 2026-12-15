#include "wire/packet606.hpp"

#include <charconv>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace tase::wire {

const std::array<SlotInfo, kSlots> kSlotTable = {{
#define TASE_SLOT_INFO(name, slot, kind, unit) {#name, slot, #kind[0], unit},
    TASE_PACKET606_SLOTS(TASE_SLOT_INFO)
#undef TASE_SLOT_INFO
}};

static bool is_id(double x) { return std::isfinite(x) && x == std::floor(x) && x >= 0 && x < 2147483648.; }

std::size_t encode_ascii30(const Packet& c, char* out, std::size_t cap) noexcept {
  if (!out || cap < 4) return 0;
  for (int i = 0; i < 33; ++i)
    if (!std::isfinite(c[i])) return 0;
  for (int i = 24; i < 33; ++i)
    if (!is_id(c[i])) return 0;
  if (!is_id(c[35]) || c[24] > 3 || c[25] > 4 || c[26] > 1 || c[27] > 3 || c[31] > 5) return 0;
  const double packed = c[24] + 4 * (c[25] + 5 * (c[26] + 2 * (c[27] + 4 * c[31])));
  std::array<double, 30> v{};
  for (int i = 0; i < 24; ++i) v[i] = c[i];
  v[24] = packed; v[25] = c[28]; v[26] = c[29]; v[27] = c[30]; v[28] = c[32]; v[29] = c[35];
  char* p = out;
  char* const end = out + cap;
  *p++ = '(';
  for (std::size_t i = 0; i < v.size(); ++i) {
    if (p >= end - 2) return 0;
    auto r = std::to_chars(p, end - 2, v[i], std::chars_format::general, std::numeric_limits<double>::max_digits10);
    if (r.ec != std::errc()) return 0;
    p = r.ptr;
    *p++ = (i + 1 == v.size()) ? ')' : ',';
  }
  *p++ = '\n';
  return std::size_t(p - out);
}

bool parse_ascii30(const char* s, std::size_t n, std::array<double, 30>& raw) noexcept {
  if (!s) return false;
  const char* p = s;
  const char* end = s + n;
  if (p == end || *p++ != '(') return false;
  for (std::size_t i = 0; i < raw.size(); ++i) {
    auto r = std::from_chars(p, end, raw[i]);
    if (r.ec != std::errc()) return false;
    if (!std::isfinite(raw[i])) return false;
    p = r.ptr;
    if (p == end || *p++ != (i + 1 == raw.size() ? ')' : ',')) return false;
  }
  return p == end || (end - p == 1 && *p == '\n');
}

bool tp_decode(const std::array<double, 30>& r, TpInbox& in) noexcept {

  for (double value : r) if (!std::isfinite(value)) return false;
  const double e = r[24];
  if (!is_id(e) || e > 959) return false;
  for (int j = 25; j < 30; ++j)
    if (!is_id(r[j])) return false;
  for (int i = 0; i < 24; ++i) in[i] = r[i];
  in[24] = e - 4 * std::floor(e / 4);
  in[25] = std::floor(e / 4) - 5 * std::floor(e / 20);
  in[26] = std::floor(e / 20) - 2 * std::floor(e / 40);
  in[27] = std::floor(e / 40) - 4 * std::floor(e / 160);
  in[28] = r[25]; in[29] = r[26]; in[30] = r[27];
  in[31] = std::floor(e / 160);
  in[32] = r[28]; in[33] = r[29];
  return true;
}

}
