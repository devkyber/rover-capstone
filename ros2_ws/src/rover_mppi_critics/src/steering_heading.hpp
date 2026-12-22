#pragma once

#include <algorithm>
#include <cmath>
#include <initializer_list>

namespace rover_mppi
{
constexpr float pi = 3.14159265358979323846f;

// The two allowed rolling directions are pi apart. Return the servo angle
// nearest its previous position, or report that this velocity cannot be made.
inline bool steering_heading(float heading, float lo, float hi, float last,
  bool have_last, float seam, float & selected)
{
  const float reverse = heading > 0.0f ? heading - pi : heading + pi;
  float best = 1e9f;
  for (const float candidate : {heading, reverse}) {
    const float clamped = std::clamp(candidate, lo, hi);
    if (std::fabs(candidate - clamped) > 1e-6f) {
      const float distance = std::fabs(std::remainder(candidate - clamped, 2.0f * pi));
      if (!have_last || distance > seam || std::fabs(clamped - last) > seam) {
        continue;
      }
    }
    const float cost = std::fabs(clamped - (have_last ? last : 0.0f));
    if (cost < best) {
      best = cost;
      selected = clamped;
    }
  }
  return best < 1e9f;
}
}  // namespace rover_mppi
