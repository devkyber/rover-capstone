#include "scan_geometry.hpp"

#include <limits>
#include <stdexcept>

int main()
{
  constexpr double pi = 3.14159265358979323846;
  const std::vector<float> grid{0, 1, 2, 3, 4, 5, 6, 7};
  const float first = static_cast<float>(-pi), last = static_cast<float>(pi * 0.75);
  for (const bool inverted : {false, true}) {
    auto ranges = grid;
    std::vector<float> intensities{10, 11};
    float low = first, high = last;
    const double yaw = rover_lidar::upright(ranges, intensities, low, high, pi / 4, pi / 2, inverted);
    const std::vector<float> expected = inverted ?
      std::vector<float>{2, 1, 0, 7, 6, 5, 4, 3} : std::vector<float>{6, 7, 0, 1, 2, 3, 4, 5};
    const std::vector<float> expected_intensities = inverted ?
      std::vector<float>{11, 10} : std::vector<float>{10, 11};
    if (yaw != 0. || low != first || high != last || ranges != expected ||
      intensities != expected_intensities)
    {
      throw std::runtime_error("full-circle grid or intensity order changed");
    }
  }
  std::vector<float> partial{1., std::numeric_limits<float>::infinity(), 2.};
  std::vector<float> intensities;
  float low = 0.5f, high = 1.5f;
  const double yaw = rover_lidar::upright(partial, intensities, low, high, .5, .42, true);
  if (yaw != .42 || low != -1.5f || high != -.5f || partial.front() != 2. ||
    partial.back() != 1. || !std::isinf(partial[1]) || !intensities.empty())
  {
    throw std::runtime_error("partial inverted sweep changed");
  }
}
