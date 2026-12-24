#pragma once
#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>

#include "lio_sam_offline/messages.hpp"

namespace lio_sam_offline {

// Reads messages. ROS 2 uses little-endian CDR: values align to their size, counted from the end of the 4-byte
// encapsulation header. ROS 1 packs them without gaps or header.
class Cdr {
 public:
  Cdr(const std::byte* data, std::size_t size, Encoding encoding)
      : data_(data), size_(size), pos_(encoding == Encoding::Ros1 ? 0 : 4), ros1_(encoding == Encoding::Ros1) {
    if (ros1_) return;
    if (size < 4) throw std::runtime_error("message is truncated");
    if (data[1] != std::byte{1}) throw std::runtime_error("message is not little-endian CDR");
  }

  template <class T>
  T get() {
    if (!ros1_) pos_ = 4 + (pos_ - 4 + sizeof(T) - 1) / sizeof(T) * sizeof(T);
    T v;
    std::memcpy(&v, bytes(sizeof v), sizeof v);
    return v;
  }

  const std::byte* bytes(std::size_t n) {
    if (pos_ > size_ || n > size_ - pos_) throw std::runtime_error("message is truncated");
    const std::byte* p = data_ + pos_;
    pos_ += n;
    return p;
  }

  std::string string() {
    const auto n = get<std::uint32_t>();
    std::string s(reinterpret_cast<const char*>(bytes(n)), n);
    if (!ros1_ && !s.empty()) s.pop_back();  // stored with its terminating NUL
    return s;
  }

  std::int64_t headerStamp() {
    if (ros1_) get<std::uint32_t>();  // seq
    const auto sec = get<std::int32_t>();
    const auto ns = get<std::uint32_t>();
    string();  // frame_id
    return std::int64_t{sec} * 1000000000 + ns;
  }

  Eigen::Vector3d vector3() {
    const double x = get<double>(), y = get<double>(), z = get<double>();
    return {x, y, z};
  }

  void skipCovariance() {
    for (int i = 0; i < 9; ++i) get<double>();
  }

 private:
  const std::byte* data_;
  std::size_t size_, pos_;
  bool ros1_;
};

}  // namespace lio_sam_offline
