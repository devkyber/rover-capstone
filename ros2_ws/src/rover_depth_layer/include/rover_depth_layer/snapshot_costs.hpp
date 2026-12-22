#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_set>
#include <vector>

namespace rover_depth_layer
{
struct Point {double x, y, z;};
struct Grid {double x, y, resolution; unsigned int width, height;};

// Nav2 resets the dirty window before composing layers. Paint occupied cells
// only; touching the old bounds withdraws our cost without overwriting another
// layer (including its NO_INFORMATION) with FREE_SPACE.
class SnapshotCosts
{
public:
  bool sameGrid(const Grid & g) const
  {
    return g.x == grid_.x && g.y == grid_.y && g.resolution == grid_.resolution &&
           g.width == grid_.width && g.height == grid_.height;
  }

  template<typename Touch>
  void replace(const std::vector<Point> & points, const Grid & grid, Touch touch, bool repaint,
    double radius = 0.0)
  {
    std::unordered_set<uint64_t> next;
    for (const auto & p : points) {
      const double x = (p.x - grid.x) / grid.resolution;
      const double y = (p.y - grid.y) / grid.resolution;
      const double r = radius / grid.resolution;
      const double x0 = std::max(0.0, std::floor(x - r));
      const double y0 = std::max(0.0, std::floor(y - r));
      const double x1 = std::min<double>(grid.width, std::floor(x + r) + 1.0);
      const double y1 = std::min<double>(grid.height, std::floor(y + r) + 1.0);
      if (x0 >= x1 || y0 >= y1) {continue;}
      for (auto iy = static_cast<uint32_t>(y0); iy < y1; ++iy) {
        for (auto ix = static_cast<uint32_t>(x0); ix < x1; ++ix) {
          // Paint any cell intersecting the disk, including at a rolling-map edge.
          const double dx = std::max(0.0, std::abs(x - (ix + 0.5)) - 0.5);
          const double dy = std::max(0.0, std::abs(y - (iy + 0.5)) - 0.5);
          if (dx*dx + dy*dy <= r*r) {
            next.insert((static_cast<uint64_t>(iy) << 32) | ix);
          }
        }
      }
    }
    auto changed = [&touch](uint64_t key, const Grid & g) {
        const auto x = static_cast<uint32_t>(key);
        const auto y = static_cast<uint32_t>(key >> 32);
        touch(g.x + (x + 0.5)*g.resolution, g.y + (y + 0.5)*g.resolution);
      };
    const bool shifted = !sameGrid(grid);
    for (auto k : cells_) {
      if (shifted || repaint || !next.count(k)) {changed(k, grid_);}
    }
    for (auto k : next) {
      if (shifted || repaint || !cells_.count(k)) {changed(k, grid);}
    }
    grid_ = grid;
    cells_.swap(next);
  }

  template<typename Paint>
  void paint(int x0, int y0, int x1, int y1, Paint occupied) const
  {
    for (auto k : cells_) {
      const int x = static_cast<uint32_t>(k);
      const int y = static_cast<uint32_t>(k >> 32);
      if (x >= x0 && x < x1 && y >= y0 && y < y1) {occupied(x, y);}
    }
  }
private:
  Grid grid_{0, 0, 1, 0, 0};
  std::unordered_set<uint64_t> cells_;
};
}  // namespace rover_depth_layer
