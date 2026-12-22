#include "depth_elevation.hpp"

#include <tuple>

namespace rover_autonomy::depth {

Elevation::Elevation(int confirmations)
: confirmations_(confirmations), grid_(side*side), rolled_(side*side) {}

bool Elevation::valid(const Surface & c) const
{
  return c.count >= 2 && (c.updated == stamp_ || c.repeat >= confirmations_);
}

int Elevation::index(const XY & p) const
{
  const auto k = cell(p, resolution);
  return index(k[0]-origin_[0], k[1]-origin_[1]);
}

void Elevation::roll(const XYZ & center)
{
  auto next = cell(center.head<2>(), resolution);
  for (auto & axis : next) {axis -= side/2;}
  if (next != origin_) {
    if (std::isfinite(stamp_)) {
      const auto dx = next[0]-origin_[0], dy = next[1]-origin_[1];
      for (int x = 0; x < side; ++x) {
        for (int y = 0; y < side; ++y) {
          const auto i = index(x+dx, y+dy);
          rolled_[index(x,y)] = i < 0 ? Surface{} : grid_[i];
        }
      }
      grid_.swap(rolled_);
    }
    origin_ = next;
  }
}

void Elevation::observe(const Points & points, const XYZ & center, double stamp,
  const Config & cfg, const XY & slope, double floor_z)
{
  if (stamp <= stamp_) {
    return;
  }
  roll(center);
  struct Hit { int cell; size_t point; };
  std::vector<Hit> hits;
  hits.reserve(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const auto key = index(points[i].head<2>());
    if (key >= 0) {hits.push_back({key, i});}
  }
  std::sort(hits.begin(), hits.end(), [&](const Hit & a, const Hit & b) {
    return std::tuple(a.cell, points[a.point].z(), a.point) <
           std::tuple(b.cell, points[b.point].z(), b.point);
  });
  for (size_t start = 0; start < hits.size();) {
    size_t end = start+1;
    while (end < hits.size() && hits[end].cell == hits[start].cell) {++end;}
    const int count = end-start, last = count-1;
    const auto & sample = points[hits[start+last/5].point];
    auto & surface = grid_[hits[start].cell];
    const bool same = surface.count > 0 && std::abs(surface.sample.z() - sample.z()) <= 2*cfg.floor_band;
    const bool consecutive = surface.updated == stamp_ && stamp-stamp_ < capture_max_age;
    const bool continuing = same && (surface.repeat >= confirmations_ || consecutive);
    surface.repeat = continuing ? std::min(surface.repeat+1, confirmations_) : 1;
    const int old = same ? std::min(surface.count, 24) : 0;
    const int weight = std::min(count, 24);
    surface.sample = (surface.sample*old+sample*weight) / (old+weight);
    surface.count = std::min<int64_t>(INT32_MAX, int64_t(same ? surface.count : 0) + count);
    surface.span = points[hits[start+(9*last+9)/10].point].z()-points[hits[start+last/10].point].z();
    surface.updated = stamp;
    start = end;
  }
  stamp_ = stamp;
  terrain(center, cfg, slope, floor_z);
}

void Elevation::terrain(const XYZ & center, const Config & cfg, const XY & slope, double floor_z)
{
  using Moments = Eigen::Array<double, 10, 1>;
  constexpr int pitch = side+1;
  std::vector<Moments> sums(pitch*pitch, Moments::Zero());
  std::array<double, side*side> heights{};
  std::vector<int> valid_cells;
  for (int x = 0; x < side; ++x) {
    Moments row = Moments::Zero();
    for (int y = 0; y < side; ++y) {
      const int i = index(x,y);
      auto & c = grid_[i];
      c.grade = c.roughness = c.step = NAN;
      c.traversable = c.steep = false;
      if (valid(c)) {
        valid_cells.push_back(i);
        const double dx = c.sample.x()-center.x(), dy = c.sample.y()-center.y();
        const double z = c.sample.z()-floor_z-slope.x()*dx-slope.y()*dy;
        heights[i] = z;
        Moments m;
        m << 1., dx, dy, z, dx*dx, dx*dy, dy*dy, dx*z, dy*z, z*z;
        row += m;
      }
      sums[(x+1)*pitch+y+1] = sums[x*pitch+y+1]+row;
    }
  }
  const double step = cfg.climbable_height+cfg.floor_band;
  const double grade_limit = radians(cfg.grade_limit_deg);
  std::array<bool, side*side> surface{}, reachable{}, too_steep{}, anchored{};
  std::vector<int> queue;
  queue.reserve(valid_cells.size());
  for (int i : valid_cells) {
    const int x = i/side, y = i%side;
    const int x0 = std::max(0, x-radius), x1 = std::min(side, x+radius+1);
    const int y0 = std::max(0, y-radius), y1 = std::min(side, y+radius+1);
    const Moments sum = sums[x1*pitch+y1]-sums[x0*pitch+y1]-sums[x1*pitch+y0]+sums[x0*pitch+y0];
    const Moments mean = sum / std::max(1., sum[0]);
    const double mx = mean[1], my = mean[2], mz = mean[3];
    const double xx = mean[4]-mx*mx, xy = mean[5]-mx*my, yy = mean[6]-my*my;
    const double xz = mean[7]-mx*mz, yz = mean[8]-my*mz;
    const double det = xx*yy-xy*xy;
    const bool fitted = sum[0] >= 8 && det > std::pow(resolution,4)*.10;
    const double den = fitted ? det : 1.;
    const double a = (yy*xz-xy*yz)/den, b = (xx*yz-xy*xz)/den;
    const double grade = std::atan(std::hypot(a,b));
    const double rms = std::sqrt(std::max(0., mean[9]-mz*mz-a*xz-b*yz));
    auto & c = grid_[i];
    if (fitted) {
      c.grade = grade;
      c.roughness = rms;
    }
    const bool smooth = fitted && rms <= 1.5*cfg.floor_band;
    anchored[i] = std::abs(mz-a*mx-b*my) <= step;
    too_steep[i] = smooth && (grade > grade_limit || std::atan(std::hypot(a+slope.x(),b+slope.y())) > grade_limit);
    surface[i] = c.span <= step;
    reachable[i] = surface[i] && (std::abs(heights[i]) <= step || (smooth && anchored[i]));
    if (reachable[i]) {queue.push_back(i);}
  }
  constexpr std::array<std::array<int, 2>, 4> neighbors{{{1,0}, {-1,0}, {0,1}, {0,-1}}};
  // An observed surface may connect to ground through witnessed intermediate cells.
  for (size_t first = 0; first < queue.size(); ++first) {
    const int i = queue[first];
    for (const auto & d : neighbors) {
      const int j = index(i/side+d[0], i%side+d[1]);
      if (j >= 0 && surface[j] && !reachable[j] &&
          std::abs(grid_[i].sample.z()-grid_[j].sample.z()) <= step) {
        reachable[j] = true;
        queue.push_back(j);
      }
    }
  }
  for (int i : valid_cells) {
    auto & c = grid_[i];
    c.steep = too_steep[i] && (reachable[i] || anchored[i]);
    c.traversable = reachable[i] && !too_steep[i];
    c.step = 0.;
    for (const auto & d : neighbors) {
      const int j = index(i/side+d[0], i%side+d[1]);
      if (j >= 0 && valid(grid_[j])) {
        c.step = std::max(c.step, std::abs(heights[i]-heights[j]));
      }
    }
  }
}

std::vector<uint8_t> Elevation::query(const Points & points, const Config & cfg) const
{
  const double tolerance = cfg.floor_band+resolution*std::tan(radians(cfg.grade_limit_deg));
  std::vector<uint8_t> flags(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const int key = index(points[i].head<2>());
    if (key >= 0 && std::abs(points[i].z()-grid_[key].sample.z()) <= tolerance) {
      flags[i] = (grid_[key].traversable ? traversable : 0) | (grid_[key].steep ? steep : 0);
    }
  }
  return flags;
}

Locations Elevation::caution(const Config & cfg) const
{
  Locations result;
  const double limit = radians(cfg.caution_grade_deg);
  for (int i = 0; i < side*side; ++i) {
    const auto & c = grid_[i];
    if (c.traversable && valid(c) &&
        ((cfg.caution_step_height > 0 && c.step > cfg.caution_step_height) ||
         (limit > 0 && c.grade > limit) ||
         (cfg.caution_roughness > 0 && c.roughness > cfg.caution_roughness))) {
      result.push_back(centre({origin_[0]+i/side, origin_[1]+i%side}, resolution));
    }
  }
  return result;
}

}  // namespace rover_autonomy::depth
