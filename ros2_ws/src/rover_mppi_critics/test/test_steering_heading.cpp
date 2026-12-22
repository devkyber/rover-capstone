#include <cmath>
#include <iostream>
#include <random>
#include "../src/steering_heading.hpp"

int main()
{
  const float rad = rover_mppi::pi / 180.0f;
  std::mt19937 rng(23);
  std::uniform_real_distribution<float> angles(-rover_mppi::pi, rover_mppi::pi);
  for (const float direction : {-1.0f, 1.0f}) {
    const float lo = (direction > 0 ? -15.0f : -96.0f) * rad;
    const float hi = (direction > 0 ? 96.0f : 15.0f) * rad;
    for (int i = 0; i < 10000; ++i) {
      const float heading = angles(rng);
      float chosen = 0;
      const bool fits = rover_mppi::steering_heading(heading, lo, hi, 0, true, 0, chosen);
      // Distance from the joint interval's centre, modulo a wheel reversal.
      const float offset = std::fabs(std::remainder(heading - (lo + hi) / 2, rover_mppi::pi));
      if (std::fabs(offset - (hi - lo) / 2) > 2e-6f &&
        fits != (offset < (hi - lo) / 2)) {
        std::cerr << "Mismatched feasibility for " << heading << '\n';
        return 1;
      }
      if (fits && (chosen < lo || chosen > hi || std::fabs(std::sin(chosen - heading)) > 2e-6f)) {
        return 1;
      }
    }
  }
  // The old full-travel profile holds a nearby seam; the limited profile can
  // only use the in-bounds, reversed heading on the same input.
  float generic = 0, limited = 0;
  if (!rover_mppi::steering_heading(95 * rad, -90 * rad, 90 * rad, 89 * rad, true, 12 * rad, generic) ||
    !rover_mppi::steering_heading(95 * rad, -90 * rad, 90 * rad, 89 * rad, true, 0, limited) ||
    std::fabs(generic - 90 * rad) > 1e-6f || std::fabs(limited + 85 * rad) > 1e-6f) {
    return 1;
  }
  std::cout << "20000 asymmetric samples and seam cases passed\n";
  return 0;
}
