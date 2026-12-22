#pragma once

#include <chrono>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>

namespace rover_interfaces
{
inline const std::string & face_clock_epoch()
{
  static const std::string epoch = [] {
    std::ifstream file("/proc/sys/kernel/random/boot_id");
    std::string value;
    if (!(file >> value)) {
      throw std::runtime_error("face clock needs the host boot epoch");
    }
    return value;
  }();
  return epoch;
}

inline int64_t face_clock_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace rover_interfaces
