#pragma once

#include "depth_geometry.hpp"

namespace rover_autonomy::depth {

class Elevation {
public:
  explicit Elevation(int confirmations);
  void observe(const Points & points, const XYZ & center, double stamp, const Config & cfg,
    const XY & slope, double floor_z);
  std::vector<uint8_t> query(const Points & points, const Config & cfg) const;
  Locations caution(const Config & cfg) const;

private:
  static constexpr int side = 80;
  static constexpr double resolution = .05;
  static constexpr int radius = 5;
  struct Surface {
    XYZ sample = XYZ::Zero();
    double span = 0., updated = -infinity, grade = NAN, roughness = NAN, step = NAN;
    int count = 0, repeat = 0;
    bool traversable = false, steep = false;
  };
  double stamp_ = -infinity;
  int confirmations_;
  Key origin_{};
  std::vector<Surface> grid_, rolled_;

  static int index(int64_t x, int64_t y)
  {
    return x >= 0 && y >= 0 && x < side && y < side ? x * side + y : -1;
  }
  int index(const XY & p) const;
  bool valid(const Surface & c) const;
  void roll(const XYZ & center);
  void terrain(const XYZ & center, const Config & cfg, const XY & slope, double floor_z);
};

}  // namespace rover_autonomy::depth
