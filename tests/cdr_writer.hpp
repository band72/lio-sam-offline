#pragma once
// Builds little-endian ROS 2 CDR payloads for tests.
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

struct CdrWriter {
  std::vector<std::byte> bytes{std::byte{0}, std::byte{1}, std::byte{0}, std::byte{0}};
  template <class T>
  CdrWriter& put(T v) {
    while ((bytes.size() - 4) % sizeof(T)) bytes.push_back(std::byte{0});
    return raw(&v, sizeof v);
  }
  CdrWriter& raw(const void* p, std::size_t n) {
    auto b = static_cast<const std::byte*>(p);
    bytes.insert(bytes.end(), b, b + n);
    return *this;
  }
  CdrWriter& str(const std::string& s) {
    put<std::uint32_t>(s.size() + 1);
    return raw(s.c_str(), s.size() + 1);
  }
  CdrWriter& header(std::int32_t sec, std::uint32_t ns, const std::string& frame) { return put(sec).put(ns).str(frame); }
};

inline std::vector<std::byte> imuMessage(std::int32_t sec, std::uint32_t ns) {
  CdrWriter w;
  w.header(sec, ns, "imu");
  for (double q : {0.0, 0.0, 0.6, 0.8}) w.put(q);  // x y z w
  for (int i = 0; i < 9; ++i) w.put(0.0);
  for (double v : {1.0, 2.0, 3.0}) w.put(v);
  for (int i = 0; i < 9; ++i) w.put(0.0);
  for (double v : {4.0, 5.0, 9.8}) w.put(v);
  for (int i = 0; i < 9; ++i) w.put(0.0);
  return w.bytes;
}

struct Field {
  std::string name;
  std::uint32_t offset;
  std::uint8_t type;
};

// `data` holds `count` points of `step` bytes each.
inline std::vector<std::byte> cloudMessage(std::int32_t sec, const std::vector<Field>& fields, std::uint32_t step,
                                           const std::vector<std::byte>& data, std::int64_t rowStep = -1) {
  CdrWriter w;
  w.header(sec, 0, "lidar").put<std::uint32_t>(1).put<std::uint32_t>(data.size() / step);
  w.put<std::uint32_t>(fields.size());
  for (auto& f : fields) w.str(f.name).put(f.offset).put(f.type).put<std::uint32_t>(1);
  w.put<std::uint8_t>(0).put(step).put<std::uint32_t>(rowStep < 0 ? data.size() : rowStep);
  w.put<std::uint32_t>(data.size()).raw(data.data(), data.size()).put<std::uint8_t>(1);
  return w.bytes;
}

template <class T>
void poke(std::vector<std::byte>& b, std::size_t at, T v) {
  std::memcpy(b.data() + at, &v, sizeof v);
}

// One point (1,2,3), intensity 7, ring 5, 0.05 s into the scan.
inline std::vector<std::byte> velodyneCloud(std::int32_t sec) {
  std::vector<std::byte> d(22);
  poke(d, 0, 1.f);
  poke(d, 4, 2.f);
  poke(d, 8, 3.f);
  poke(d, 12, 7.f);
  poke<std::uint16_t>(d, 16, 5);
  poke(d, 18, .05f);
  return cloudMessage(sec, {{"x", 0, 7}, {"y", 4, 7}, {"z", 8, 7}, {"intensity", 12, 7}, {"ring", 16, 4}, {"time", 18, 7}}, 22,
                      d);
}
