#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

namespace rover_autonomy::recovery {

constexpr double pi = 3.14159265358979323846;
constexpr double inf = std::numeric_limits<double>::infinity();
constexpr double epsilon = 1e-12;

struct XY {
  double x{}, y{};
  double operator[](int axis) const {return axis == 0 ? x : y;}
  XY operator+(XY p) const {return {x + p.x, y + p.y};}
  XY operator-(XY p) const {return {x - p.x, y - p.y};}
  XY operator*(double s) const {return {x * s, y * s};}
  double dot(XY p) const {return x * p.x + y * p.y;}
  double norm() const {return std::hypot(x, y);}
  bool finite() const {return std::isfinite(x) && std::isfinite(y);}
};

using Points = std::vector<XY>;
struct Velocity {
  double x{}, y{}, yaw{};
  double speed() const {return std::hypot(x, y);}
  bool finite() const {return XY{x, y}.finite() && std::isfinite(yaw);}
};
struct Wheel {XY pivot; double offset, lo, hi;};
using Wheels = std::vector<Wheel>;

inline XY direction(double angle) {return {std::cos(angle), std::sin(angle)};}
inline double wrap(double angle) {return std::atan2(std::sin(angle), std::cos(angle));}
inline XY rotate(XY p, double angle)
{
  auto [c, s] = direction(angle);
  return {c * p.x - s * p.y, s * p.x + c * p.y};
}
struct Pose {
  XY position;
  double yaw{};
  bool finite() const {return position.finite() && std::isfinite(yaw);}
  XY world(XY p) const {return position + rotate(p, yaw);}
  XY local(XY p) const {return rotate(p - position, -yaw);}
};
inline bool finite(const Points & points)
{
  return std::all_of(points.begin(), points.end(), [](XY p) {return p.finite();});
}
inline bool inside(XY p, XY half)
{
  return std::abs(p.x) < half.x && std::abs(p.y) < half.y;
}
// Only the published approach polygon is bevelled. Keep the entire active
// rectangle (which includes the nominal body) inside all four diagonals.
inline Points monitor_polygon(XY active, XY swept, double cut)
{
  double x = std::fmax(active.x, swept.x), y = std::fmax(active.y, swept.y);
  if (active.finite() && swept.finite() && active.x > 0. && active.y > 0. &&
    cut > 0. && cut < std::min(swept.x, swept.y))
  {
    // The diagonal is |px| + |py| <= x + y - cut. Split any missing
    // clearance equally between both axes, leaving the bevel unchanged.
    const double extra = .5 * std::max(0., cut - (x-active.x) - (y-active.y));
    x += extra;
    y += extra;
    return {{x, y-cut}, {x, -y+cut}, {x-cut, -y}, {-x+cut, -y},
      {-x, -y+cut}, {-x, y-cut}, {-x+cut, y}, {x-cut, y}};
  }
  return {{x, y}, {x, -y}, {-x, -y}, {-x, y}};
}
inline Points local(const Points & world, const Pose & pose)
{
  Points points;
  points.reserve(world.size());
  const auto [c, s] = direction(pose.yaw);
  for (auto p : world) {
    p = p - pose.position;
    points.push_back({c * p.x + s * p.y, c * p.y - s * p.x});
  }
  return points;
}

inline void register_points(Points & points, const Pose & pose)
{
  const auto [c, s] = direction(pose.yaw);
  for (auto & p : points) {
    p = pose.position + XY{c * p.x - s * p.y, s * p.x + c * p.y};
  }
}

inline std::vector<double> headings(bool axis)
{
  if (axis) {return {0., pi / 2, pi, -pi / 2};}
  std::vector<double> result;
  for (int i = 0; i < 360; i += 15) {result.push_back(i * (pi / 180));}
  return result;
}

// rover_core/swerve.py: either rolling direction may fit each steering interval.
inline bool reachable(Velocity v, const Wheels & wheels)
{
  for (const auto & w : wheels) {
    const XY u{v.x - v.yaw * w.pivot.y, v.y + v.yaw * w.pivot.x};
    if (u.norm() < 1e-4) {continue;}
    const double heading = std::atan2(u.y, u.x);
    const auto fits = [&](double a) {return w.lo - 1e-9 <= a && a <= w.hi + 1e-9;};
    if (!fits(heading) && !fits(wrap(heading + pi))) {return false;}
  }
  return true;
}

inline Velocity limit_twist(Velocity v, const Wheels & wheels)
{
  if (reachable(v, wheels)) {return v;}
  const Velocity spin{0., 0., v.yaw};
  const double speed = v.speed(), heading = std::atan2(v.y, v.x);
  if (speed < 1e-4) {return reachable(spin, wheels) ? spin : Velocity{};}
  double best_offset = inf, best_heading = heading;
  const auto consider = [&](double a) {
    const double off = std::abs(wrap(a - heading));
    const auto [x, y] = direction(a);
    if (off <= 75 * pi / 180 && off < best_offset && reachable({x, y, 0.}, wheels)) {
      best_offset = off;
      best_heading = a;
    }
  };
  consider(heading);
  for (const auto & w : wheels) {
    for (double a : {w.lo, w.hi}) {
      consider(a);
      consider(a + pi);
    }
  }
  if (best_offset == inf) {return reachable(spin, wheels) ? spin : Velocity{};}
  const auto [x, y] = direction(best_heading) * (speed * std::cos(best_offset));
  const auto fits = [&](double s) {return reachable({x, y, s * v.yaw}, wheels);};
  if (fits(1.)) {return {x, y, v.yaw};}
  double lo = 0., hi = 1.;
  constexpr int steps = 24;
  for (int i = steps - 1; i >= 0; --i) {
    const double s = double(i) / steps;
    if (fits(s)) {lo = s; break;}
    hi = s;
  }
  for (int i = 0; i < 12; ++i) {
    const double mid = (lo + hi) / 2;
    if (fits(mid)) {lo = mid;} else {hi = mid;}
  }
  return {x, y, lo * v.yaw};
}

inline double strip_entry(XY p, XY d, XY half, double limit)
{
  double near = 0., far = limit;
  for (int axis : {0, 1}) {
    if (std::abs(d[axis]) < epsilon) {
      if (std::abs(p[axis]) >= half[axis]) {return limit;}
      continue;
    }
    const double a = (-half[axis] - p[axis]) / d[axis], b = (half[axis] - p[axis]) / d[axis];
    near = std::max(near, std::min(a, b));
    far = std::min(far, std::max(a, b));
  }
  return near < far - epsilon ? near : limit;
}

// escape.py: cache the geometric work shared by all candidate headings.
class SlideGeometry {
public:
  SlideGeometry(const Points & points, XY half, double margin, double limit)
  : points_(points), half_(half), margin_(margin), limit_(limit),
    valid_(!points.empty() && finite(points))
  {
    if (!valid_) {return;}
    if (std::min({half.x, half.y, margin, limit}) <= 0.) {
      throw std::invalid_argument("Positive footprint, separation and horizon required");
    }
    outside_.reserve(points.size());
    gaps_.reserve(points.size());
    for (auto p : points) {
      auto outside = p - XY{std::clamp(p.x, -half.x, half.x), std::clamp(p.y, -half.y, half.y)};
      outside_.push_back(outside);
      gaps_.push_back(outside.norm());
    }
  }

  bool valid() const {return valid_;}

  // Inspection may slide tangent to an existing map overlap without deepening
  // it. Physical escape callers retain the stricter separating requirement.
  double free(double heading, std::optional<XY> physical = {}, bool tangent_inside = false) const
  {
    if (!valid_) {return 0.;}
    const auto travel = direction(heading), d = travel * -1.;
    const auto supported = wall_points(travel);
    double best = limit_;
    const auto [hx, hy] = half_;
    for (size_t i = 0; i < points_.size(); ++i) {
      if (supported[i]) {continue;}
      const XY p = points_[i];
      const double gap = gaps_[i];
      if (gap <= epsilon) {
        const std::array<double, 4> faces{p.x - hx, -p.x - hx, p.y - hy, -p.y - hy};
        const std::array<double, 4> rates{d.x, -d.x, d.y, -d.y};
        const double face = *std::max_element(faces.begin(), faces.end());
        bool separating = false;
        for (size_t k = 0; k < faces.size(); ++k) {
          separating |= faces[k] >= face - epsilon &&
            (tangent_inside ? rates[k] >= -epsilon : rates[k] > epsilon);
        }
        if (!separating || (physical &&
          ((std::abs(p.x) <= physical->x && std::abs(p.y) <= physical->y) ||
          strip_entry(p, d, *physical, limit_) < limit_)))
        {
          return 0.;
        }
      } else if (gap <= margin_) {
        if (outside_[i].dot(d) < -epsilon) {return 0.;}
      } else if (gap <= margin_ + limit_ + epsilon) {
        best = std::min({best, strip_entry(p, d, {hx + margin_, hy}, limit_),
            strip_entry(p, d, {hx, hy + margin_}, limit_)});
        for (double x : {-hx, hx}) {
          for (double y : {-hy, hy}) {
            const auto q = p - XY{x, y};
            const double proj = q.dot(d), perp = q.x * d.y - q.y * d.x;
            const double disc = margin_ * margin_ - perp * perp;
            if (disc <= 1e-15) {continue;}
            const double root = std::sqrt(disc), first = -proj - root;
            if (-proj + root > 0. && first >= -epsilon) {
              best = std::min(best, std::max(0., first));
            }
          }
        }
      }
    }
    return best;
  }

private:
  std::vector<bool> wall_points(XY travel) const
  {
    std::vector<bool> supported(points_.size());
    if (points_.size() < 3) {return supported;}
    for (int axis : {0, 1}) {
      for (double sign : {-1., 1.}) {
        if (sign * travel[axis] > epsilon) {continue;}
        const auto gap = [&](size_t i) {return sign * points_[i][axis] - half_[axis];};
        const auto in_strip = [&](double g) {return g > 0. && g <= margin_ + epsilon;};
        size_t start = 0;
        while (start + 2 < points_.size()) {
          size_t end = start;
          double min_gap = gap(start), closest = gaps_[start];
          while (end + 1 < points_.size() && in_strip(gap(end)) && in_strip(gap(end + 1))) {
            const XY delta = points_[end + 1] - points_[end];
            if (std::abs(delta[axis]) > .25 * std::abs(delta[1 - axis]) ||
              delta.norm() > 2 * margin_) {break;}
            ++end;
            min_gap = std::min(min_gap, gap(end));
            closest = std::min(closest, gaps_[end]);
          }
          if (end - start >= 2 && min_gap >= std::min(margin_, closest) - epsilon) {
            std::fill(supported.begin() + start, supported.begin() + end + 1, true);
          }
          start = end + 1;
        }
      }
    }
    return supported;
  }

  const Points & points_;
  XY half_;
  double margin_, limit_;
  bool valid_;
  Points outside_;
  std::vector<double> gaps_;
};

inline double free_distance(const Points & points, double heading, XY half, double margin,
  double limit, std::optional<XY> physical = {})
{
  return SlideGeometry(points, half, margin, limit).free(heading, physical);
}

inline double drop_distance(const Points & points, double heading, double radius, double limit)
{
  const auto d = direction(heading);
  for (auto p : points) {
    const double along = p.dot(d);
    if (along <= epsilon) {continue;}
    const double clearance_sq = p.dot(p) - radius * radius;
    if (clearance_sq <= 0.) {return 0.;}
    const double disc = along * along - clearance_sq;
    if (disc > 0.) {limit = std::min(limit, along - std::sqrt(disc));}
  }
  return limit;
}

inline double mapped_distance(const Points & points, double heading, XY half, double margin, double limit)
{
  half = half + XY{margin, margin};
  const auto d = direction(heading) * -1.;
  for (auto p : points) {
    if (!inside(p, half)) {limit = std::min(limit, strip_entry(p, d, half, limit));}
  }
  bool overlaps = false;
  for (auto p : points) {
    if (!inside(p, half)) {continue;}
    overlaps = true;
    if (!inside(p + d * limit, half)) {return limit;}
  }
  return overlaps ? 0. : limit;
}

struct Path {double heading, distance;};
inline std::optional<Path> choose_heading(const Points & points, XY half, double margin,
  const std::vector<double> & angles, XY physical, const Points & drops, double drop_radius,
  const Points & mapped, double map_margin)
{
  constexpr double limit = .4;
  SlideGeometry geometry(points, half, margin, limit);
  if (!geometry.valid()) {return {};}
  const XY near = *std::min_element(points.begin(), points.end(),
      [](XY a, XY b) {return a.norm() < b.norm();});
  const double away = std::atan2(-near.y, -near.x);
  double best_score = -inf;
  std::optional<Path> best;
  for (double h : angles) {
    double d = geometry.free(h, physical);
    if (!mapped.empty() && d > 0.) {d = mapped_distance(mapped, h, half, map_margin, d);}
    d = std::min(d, drop_distance(drops, h, drop_radius, limit));
    if (d < .03) {continue;}
    const double score = d + .02 * std::cos(h - away);
    if (score > best_score) {best_score = score; best = Path{h, d};}
  }
  return best;
}

struct Grid {
  int width{}, height{};
  double resolution{};
  XY origin;
  std::vector<int8_t> data;
  bool valid() const
  {
    return width > 0 && height > 0 && data.size() == size_t(width) * height &&
           resolution > 0. && std::isfinite(resolution) && origin.finite();
  }
  int at(int x, int y) const {return data[size_t(y) * width + x];}
  XY centre(int x, int y) const {return origin + XY{x + .5, y + .5} * resolution;}
};

struct GridBounds {int x0, x1, y0, y1;};
inline GridBounds bounds(const Grid & g, XY p, double cells, bool floor)
{
  const auto index = [&](double v) {return floor ? std::floor(v) : std::trunc(v);};
  const auto delta = p - g.origin;
  const XY centre{delta.x / g.resolution, delta.y / g.resolution};
  const double x = index(centre.x), y = index(centre.y);
  return {
    int(std::clamp(x - cells, 0., double(g.width))),
    int(std::clamp(x + cells + 1., 0., double(g.width))),
    int(std::clamp(y - cells, 0., double(g.height))),
    int(std::clamp(y + cells + 1., 0., double(g.height)))};
}

inline std::optional<Path> nearest_free(const Grid & grid, const Pose & pose)
{
  constexpr double limit = .8;
  const auto b = bounds(grid, pose.position, std::floor(limit / grid.resolution) + 1., false);
  std::optional<Path> best;
  for (int y = b.y0; y < b.y1; ++y) {
    for (int x = b.x0; x < b.x1; ++x) {
      if (grid.at(x, y) < 0 || grid.at(x, y) >= 99) {continue;}
      const auto delta = grid.centre(x, y) - pose.position;
      const double d = delta.norm();
      if (d <= limit && (!best || d < best->distance)) {
        best = Path{wrap(std::atan2(delta.y, delta.x) - pose.yaw), d};
      }
    }
  }
  return best;
}

inline Points lethal_points(const Grid & grid, const Pose & pose, double radius)
{
  Points result;
  const auto b = bounds(grid, pose.position, std::ceil(radius / grid.resolution), true);
  for (int y = b.y0; y < b.y1; ++y) {
    for (int x = b.x0; x < b.x1; ++x) {
      if (grid.at(x, y) == 100) {result.push_back(pose.local(grid.centre(x, y)));}
    }
  }
  return result;
}

// Missing coverage preserves a BackUp commitment; measured occupancy releases it.
inline std::optional<bool> backup_grid_clear(const Grid & g, Pose pose, double heading,
  double distance, XY half, double margin)
{
  if (!g.valid() || !pose.finite()) {return {};}
  const auto [c, s] = direction(pose.yaw);
  const auto padded = half + XY{margin, margin};
  const XY extent{std::abs(c) * padded.x + std::abs(s) * padded.y,
    std::abs(s) * padded.x + std::abs(c) * padded.y};
  const int steps = std::max(1, int(std::ceil(distance / (g.resolution / 2.))));
  bool seen_free = false, blocked = false;
  for (int i = 0; i <= steps; ++i) {
    const auto p = pose.position + direction(heading + pose.yaw) * (distance * i / steps);
    const auto low = p - extent - g.origin, high = p + extent - g.origin;
    if (low.x < 0 || low.y < 0 || high.x >= g.width * g.resolution ||
      high.y >= g.height * g.resolution) {return {};}
    const auto cell = (p - g.origin) * (1. / g.resolution);
    const int cost = g.at(int(std::floor(cell.x)), int(std::floor(cell.y)));
    if (cost < 0) {return {};}
    blocked = blocked || (cost >= 99 && seen_free);
    seen_free = seen_free || cost < 99;
    if (i == steps && cost >= 99) {blocked = true;}
  }
  const double padding = margin + g.resolution / std::sqrt(2.);
  const auto points = lethal_points(g, pose, half.norm() + padding + distance);
  const auto pad = half + XY{padding, padding}, d = direction(heading);
  Points outside;
  for (auto p : points) {
    if (!inside(p, pad)) {outside.push_back(p); continue;}
    // Existing overlap may separate without clearing all padding in one request.
    // Entering a smaller concentric box would deepen it anywhere along the sweep.
    const double radius = std::max(0.,
      std::max(std::abs(p.x) / pad.x, std::abs(p.y) / pad.y) - 1e-9);
    if (strip_entry(p, d * -1., pad * radius, distance) < distance - 1e-9) {blocked = true;}
  }
  return !blocked && mapped_distance(outside, heading, half, padding, distance) >= distance - 1e-9;
}

inline double median(std::vector<double> & values)
{
  const auto middle = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), middle, values.end());
  return values.size() % 2 ? *middle : (*middle + *std::max_element(values.begin(), middle)) / 2.;
}

inline double scan_change(const std::vector<float> & before, const std::vector<float> & after)
{
  if (before.size() != after.size()) {return inf;}
  size_t offset = 0, count = 0;
  double largest = 0.;
  for (size_t i = 0; i < 12; ++i) {
    const size_t end = offset + before.size() / 12 + (i < before.size() % 12);
    std::vector<double> changes;
    for (; offset < end; ++offset) {
      const double a = before[offset], b = after[offset];
      if (.05 < a && a < 6. && .05 < b && b < 6.) {changes.push_back(a - b);}
    }
    if (changes.size() < 10) {continue;}
    const double centre = median(changes);
    for (auto & change : changes) {change = std::abs(change - centre);}
    largest = std::max(largest, std::abs(centre) - 5.6 * median(changes) / std::sqrt(changes.size()));
    ++count;
  }
  return count >= 3 ? largest : inf;
}

}  // namespace rover_autonomy::recovery
