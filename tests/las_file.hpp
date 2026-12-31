#pragma once
// LAS files made by hand, for tests.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace las_file {

template <class T>
void put(std::string& to, std::size_t at, T value) {
  std::memcpy(&to[at], &value, sizeof value);
}

struct P {
  double x, y, z;
  std::uint8_t cls = 0;
  std::uint16_t red = 0;
};

// LAS 1.2, point format 2 (with colour), with a WKT record if `wkt` is given.
inline std::string las(const std::vector<P>& points, const std::string& wkt = "") {
  constexpr std::size_t kHeader = 227, kPoint = 26;
  const std::size_t vlr = wkt.empty() ? 0 : 54 + wkt.size() + 1;
  std::string out(kHeader + vlr + kPoint * points.size(), '\0');
  out.replace(0, 4, "LASF");
  out[24] = 1, out[25] = 2;
  put<std::uint16_t>(out, 94, kHeader);
  put<std::uint32_t>(out, 96, std::uint32_t(kHeader + vlr));
  put<std::uint32_t>(out, 100, wkt.empty() ? 0 : 1);
  out[104] = 2;
  put<std::uint16_t>(out, 105, kPoint);
  put<std::uint32_t>(out, 107, std::uint32_t(points.size()));
  for (int k = 0; k < 3; ++k) put(out, 131 + 8 * k, 0.001), put(out, 155 + 8 * k, 0.0);
  double low[3] = {1e300, 1e300, 1e300}, high[3] = {-1e300, -1e300, -1e300};
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double v[3] = {points[i].x, points[i].y, points[i].z};
    const std::size_t at = kHeader + vlr + kPoint * i;
    for (int k = 0; k < 3; ++k) {
      put<std::int32_t>(out, at + 4 * k, std::int32_t(std::llround(v[k] / 0.001)));
      low[k] = std::min(low[k], v[k]), high[k] = std::max(high[k], v[k]);
    }
    put<std::uint16_t>(out, at + 12, std::uint16_t(100 + i));
    out[at + 15] = char(points[i].cls);
    put<std::uint16_t>(out, at + 20, points[i].red);
  }
  for (int k = 0; k < 3; ++k) put(out, 179 + 16 * k, high[k]), put(out, 187 + 16 * k, low[k]);
  if (!wkt.empty()) {
    out.replace(kHeader + 2, 15, "LASF_Projection");
    put<std::uint16_t>(out, kHeader + 18, 2112);
    put<std::uint16_t>(out, kHeader + 20, std::uint16_t(wkt.size() + 1));
    out.replace(kHeader + 54, wkt.size(), wkt);
  }
  return out;
}

// The same with GeoTIFF keys, each a number held in the key itself.
inline std::string las(const std::vector<P>& points, const std::vector<std::pair<std::uint16_t, std::uint16_t>>& keys) {
  std::string out = las(points);
  std::string record(54 + 8 * (keys.size() + 1), '\0');
  record.replace(2, 15, "LASF_Projection");
  put<std::uint16_t>(record, 18, 34735);
  put<std::uint16_t>(record, 20, std::uint16_t(record.size() - 54));
  put<std::uint16_t>(record, 54, 1), put<std::uint16_t>(record, 56, 1);
  put<std::uint16_t>(record, 60, std::uint16_t(keys.size()));
  for (std::size_t i = 0; i < keys.size(); ++i) {
    const std::size_t at = 62 + 8 * i;
    put(record, at, keys[i].first), put<std::uint16_t>(record, at + 4, 1), put(record, at + 6, keys[i].second);
  }
  put<std::uint32_t>(out, 96, std::uint32_t(227 + record.size()));
  put<std::uint32_t>(out, 100, 1);
  out.insert(227, record);
  return out;
}

}  // namespace las_file
