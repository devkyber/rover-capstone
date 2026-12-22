#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace rover_lidar
{
// The D800 full-circle grid stays fixed across a flip. Partial scans retain
// the exact projected bearing and reflect their angle bounds when inverted.
inline double upright(std::vector<float> & ranges, std::vector<float> & intensities,
  float & angle_min, float & angle_max, double increment, double yaw, bool z_down)
{
  constexpr double tau = 6.28318530717958647692;
  const auto n = static_cast<std::ptrdiff_t>(ranges.size());
  const double span = n * increment;
  const bool full_circle = n > 1 && increment > 0. && std::isfinite(span) &&
    std::abs(span - tau) <= std::max(1e-9 * std::max(std::abs(span), tau), 0.01 * increment);
  if (z_down) {
    std::reverse(ranges.begin(), ranges.end());
    std::reverse(intensities.begin(), intensities.end());
  }
  if (full_circle) {
    auto start = z_down ?
      n - 1 - static_cast<std::ptrdiff_t>(std::nearbyint((yaw - 2. * angle_min) / increment)) :
      -static_cast<std::ptrdiff_t>(std::nearbyint(yaw / increment));
    start = (start % n + n) % n;
    std::rotate(ranges.begin(), ranges.begin() + start, ranges.end());
    const auto intensity_start = std::min<std::size_t>(start, intensities.size());
    std::rotate(intensities.begin(), intensities.begin() + intensity_start, intensities.end());
    return 0.;
  }
  if (z_down) {
    std::swap(angle_min, angle_max);
    angle_min = -angle_min;
    angle_max = -angle_max;
  }
  return yaw;
}
}  // namespace rover_lidar
