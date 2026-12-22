#pragma once

#include <set>
#include <tuple>
#include <map>
#include <queue>

#include "recovery_geometry.hpp"

namespace rover_autonomy::recovery {

using Cell = std::pair<int64_t, int64_t>;
using Cells = std::set<Cell>;

inline Cell cell(XY p, double size)
{
  const auto index = [&](double v) {
    const double i = std::floor(v / size);
    constexpr auto lo = std::numeric_limits<int64_t>::min();
    return i >= double(lo) && i < -double(lo) ? int64_t(i) : lo;
  };
  return {index(p.x), index(p.y)};
}

inline Cells cells(const Points & points, double size)
{
  Cells result;
  for (auto p : points) {result.insert(cell(p, size));}
  return result;
}

inline Points in_cells(const Points & points, const Cells & keys, double size, bool keep = true)
{
  Points result;
  for (auto p : points) {
    if (bool(keys.count(cell(p, size))) == keep) {result.push_back(p);}
  }
  return result;
}

inline Points memory_blockers(const Points & cloud, const Points & candidates, const Pose & pose,
  const Points & laser, XY half, double margin, double voxel, XY demand)
{
  if (candidates.empty() || cloud.empty()) {return {};}
  const double distance = demand.norm()*.30;
  const double heading = std::atan2(demand.y,demand.x);
  const auto blocking = [&](XY p) {
    if (distance < 1.e-6) {return std::abs(p.x)<=half.x+margin && std::abs(p.y)<=half.y+margin;}
    return free_distance({p},heading,half,margin,distance) < distance-1.e-6;
  };
  // Other sources remain routing constraints. None can withdraw a different
  // retained cell merely by appearing in the same travel corridor.
  (void)laser;
  const auto possible = cells(candidates, voxel);
  Cells blocked;
  for (auto p : cloud) {
    if (!blocking(pose.local(p))) {continue;}
    const auto key = cell(p, voxel);
    if (possible.count(key)) {blocked.insert(key);}
  }
  return in_cells(candidates, blocked, voxel);
}

inline std::optional<Points> projected_blockers(const Points & arc, double curvature, const Pose & start,
  const Grid & grid, XY half, XY swept_half, const Points & cloud, const Points & candidates,
  const Points & laser, double voxel)
{
  if (arc.empty() || arc.size() > 32) {return {};}
  const double sign = start.local(arc.front()).x >= 0. ? 1. : -1.;
  Points centres{start.position};
  centres.insert(centres.end(), arc.begin(), arc.end());
  double yaw = start.yaw, travel = 0., longest = 0.;
  auto low = start.position, high = low;
  for (size_t i = 0; i < arc.size(); ++i) {
    const auto delta = arc[i] - centres[i];
    const double length = delta.norm();
    if (length < .005 || length > .15 || !std::isfinite(length) ||
      (delta - direction(yaw) * (sign * length)).norm() > .005) {return {};}
    travel += length;
    longest = std::max(longest, length);
    yaw = start.yaw + sign * curvature * travel;
    low = {std::min(low.x, arc[i].x), std::min(low.y, arc[i].y)};
    high = {std::max(high.x, arc[i].x), std::max(high.y, arc[i].y)};
  }
  if (travel > 1.) {return {};}
  const double res = grid.resolution, radius = swept_half.norm() + res / std::sqrt(2.) + .5 * longest;
  const XY pad{radius, radius};
  const auto [x0, y0] = cell(low - pad - grid.origin, res);
  const auto [x1, y1] = cell(high + pad - grid.origin, res);
  if (x0 < 0 || y0 < 0 || x1 >= grid.width || y1 >= grid.height) {return {};}
  Cells lethal_boundary;
  const std::array<XY, 4> corners{XY{half.x, half.y}, {-half.x, half.y},
    {-half.x, -half.y}, {half.x, -half.y}};
  for (size_t i = 0; i < corners.size(); ++i) {
    const auto a = corners[i], d = corners[(i + 1) % corners.size()] - a;
    const double steps = std::max(1., std::ceil(4 * d.norm() / res));
    for (double j = 0; j <= steps; ++j) {
      const auto key = cell(rotate(a + d * (j / steps), yaw) + arc.back() - grid.origin, res);
      const auto [x, y] = key;
      if (grid.at(int(x), int(y)) == 100) {lethal_boundary.insert(key);}
    }
  }
  if (lethal_boundary.empty()) {return {};}
  const auto in_sweep = [&](XY p) {
    return std::any_of(centres.begin(), centres.end(),
        [&](XY centre) {return (p - centre).norm() <= radius;});
  };
  if (std::any_of(laser.begin(), laser.end(), in_sweep)) {return Points{};}
  Cells witnesses, hits;
  const auto possible = cells(candidates, voxel);
  for (auto p : cloud) {
    if (!in_sweep(p)) {continue;}
    const auto key = cell(p, voxel);
    if (!possible.count(key)) {return Points{};}
    const auto occupied = cell(p - grid.origin, res);
    witnesses.insert(occupied);
    if (lethal_boundary.count(occupied)) {hits.insert(key);}
  }
  if (witnesses.empty()) {return Points{};}
  for (int y = int(y0); y <= y1; ++y) {
    for (int x = int(x0); x <= x1; ++x) {
      if (grid.at(x, y) == 100 && in_sweep(grid.centre(x, y)) && !witnesses.count({x, y})) {
        return Points{};
      }
    }
  }
  return in_cells(candidates, hits, voxel);
}

inline bool turn_clear(const Points & points, double yaw, XY half, double margin, XY translation = {})
{
  if (std::abs(yaw) < 1e-6) {return true;}
  const double radius = half.norm();
  const int count = std::max(1, int(std::ceil(std::abs(yaw) / (3 * pi / 180))));
  const double pad = 2 * radius * std::sin(std::abs(yaw) / (4 * count));
  Points nearby;
  for (auto p : points) {
    p = p - translation;
    if (p.norm() <= radius + margin) {nearby.push_back(p);}
  }
  if (nearby.empty()) {return true;}
  const auto clear = [&](double angle, double separation) {
    const auto [c, s] = direction(angle);
    return std::all_of(nearby.begin(), nearby.end(), [&](XY p) {
        return std::hypot(std::max(0., std::abs(p.x * c + p.y * s) - half.x),
          std::max(0., std::abs(p.y * c - p.x * s) - half.y)) >= separation;
      });
  };
  if (!clear(0., margin) || !clear(yaw, margin)) {return false;}
  for (int i = 0; i < count; ++i) {
    if (!clear((i + .5) * yaw / count, margin + pad)) {return false;}
  }
  return true;
}

struct CameraView {
  XY origin;
  double yaw, near, tangent;
  std::array<double, 3> constraints(XY p, double angle) const
  {
    const auto [x, y] = rotate(rotate(p, -angle) - origin, -yaw);
    return {x - near, x * tangent - y, x * tangent + y};
  }
};

inline constexpr double inspection_lead = .75;

inline bool view_curve_clear(const Points & points, Velocity v, XY half, double margin, double lead)
{
  const double duration = lead/v.speed();
  const int steps = std::max(1,int(std::ceil((lead+half.norm()*std::abs(v.yaw)*duration)/.025)));
  const double pad = (lead+half.norm()*std::abs(v.yaw)*duration)/(2*steps);
  for (int i = 0; i <= steps; ++i) {
    const double t = duration*i/steps, yaw = v.yaw*t;
    const auto [c,s] = direction(yaw);
    const double a = std::abs(v.yaw) > 1.e-9 ? s/v.yaw : t;
    const double b = std::abs(v.yaw) > 1.e-9 ? (1-c)/v.yaw : 0.;
    const XY delta{a*v.x-b*v.y,b*v.x+a*v.y};
    for (auto p : points) {
      p = rotate(p-delta,-yaw);
      if (std::hypot(std::max(0.,std::abs(p.x)-half.x),
          std::max(0.,std::abs(p.y)-half.y)) < margin+pad) {return false;}
    }
  }
  return true;
}

// The monitor already surrounds the body. Enforce both envelopes without
// adding the body's clearance twice at a doorway. Preserve early inspection
// of a straight corridor. Once the corner displacement exceeds the margin,
// only the swept arc describes the demand over the monitor horizon.
inline bool clears_memory(const Points & scene, Velocity demand, XY body,
  XY monitor, double margin, double horizon)
{
  if (scene.empty()) {return true;}
  if (demand.speed() < .01) {return false;}
  const XY envelope{std::max(monitor.x,body.x+margin),std::max(monitor.y,body.y+margin)};
  const double lead = std::min(inspection_lead, demand.speed()*horizon);
  if (!view_curve_clear(scene,demand,envelope,0.,lead)) {return false;}
  if (std::abs(demand.yaw)*horizon*monitor.norm() > margin) {return true;}
  return free_distance(scene,std::atan2(demand.y,demand.x),envelope,epsilon,inspection_lead)
    >= inspection_lead-1.e-6;
}

// Blend a translational demand around unresolved occupancy. Commit a complete
// passage before trying local curves: the wheel limits have a gap between
// diagonal and lateral headings. A clear new demand always passes immediately.
inline std::optional<Velocity> flowing_view(const Points & points, XY demand,
  XY half, double margin, const Wheels & wheels, double & side, bool & lateral, double handover_slack,
  double turn = 0.)
{
  const double speed = demand.norm();
  if (speed < .01) {return {};}
  const double heading = std::atan2(demand.y,demand.x);
  constexpr double lead = inspection_lead;
  const SlideGeometry geometry(points,half,margin,lead);
  // The caller admits at physical separation; route clearance includes voxel
  // slack. Side choice, continuation and handover use that same clearance.
  const SlideGeometry release(points,half,margin,lead);
  if (release.free(heading,{},true) >= lead-1.e-6) {lateral=false; return {};}
  if (!side) {
    // Compare complete side-then-forward passages before committing. A post
    // beyond the shoe can make the initially open side a much longer detour.
    const auto distance = [&](double sign) {
      const auto across = direction(heading+sign*pi/2);
      const Velocity v{across.x*speed,across.y*speed,0.};
      if (!reachable(v,wheels)) {return inf;}
      const double separation=margin;
      const double available = SlideGeometry(points,half,separation,lead).free(heading+sign*pi/2,{},true);
      for (double step=.025; step<=available+epsilon; step+=.025) {
        Points shifted;
        for (auto p : points) {shifted.push_back(p-across*step);}
        if (SlideGeometry(shifted,half,separation,lead).free(heading,{},true) >= lead-1.e-6) {
          return step;
        }
      }
      return inf;
    };
    const double left=distance(1.),right=distance(-1.);
    if (std::isfinite(left) || std::isfinite(right)) {
      // When either passage works, follow the navigator's turn. Switching
      // sides on a momentary release sends the rover back across the obstacle.
      side=right<left ? -1. : 1.;
      if (std::isfinite(left) && std::isfinite(right) && std::abs(turn) > epsilon) {
        side=std::copysign(1.,turn);
      }
      lateral=true;
    }
  }
  for (int bend = 1; !lateral && bend <= 50; ++bend) {
    for (double sign : {side ? side : 1., side ? -side : -1.}) {
      if (side && sign != side) {continue;}
      const Velocity curve{demand.x,demand.y,sign*bend*.05*speed};
      if (reachable(curve,wheels) && view_curve_clear(points,curve,half,margin,lead)) {
        side=sign;
        return curve;
      }
    }
  }
  // Commit the sidestep until the demanded corridor clears. Alternating the
  // disconnected shallow/lateral steering intervals causes heading chatter.
  for (double sign : {side ? side : 1., side ? -side : -1.}) {
    if (side && sign != side) {continue;}
    const double angle = heading+sign*pi/2;
    const auto p = direction(angle)*speed;
    const Velocity v{p.x,p.y,0.};
    if (reachable(v,wheels) && geometry.free(angle,{},true) >= lead-1.e-6) {
      side=sign; lateral=true;
      return v;
    }
  }
  // A full inspection-length sidestep may meet the opposite wall even when a
  // shorter moving step is free. Replan as it advances instead of stopping at
  // the beginning of that otherwise usable corridor.
  for (double reach : {.40,.20,.08,std::max(.02,.2*speed)}) {
    if (!lateral && geometry.free(heading,{},true) >= reach) {return Velocity{demand.x,demand.y,0.};}
    for (double sign : {side ? side : 1., side ? -side : -1.}) {
      // Try shorter continuation on the committed side before considering a
      // retreat. A longer free step back is not evidence that this side ended.
      if (side && sign != side) {continue;}
      const double angle = heading+sign*pi/2;
      const auto p = direction(angle)*speed;
      const Velocity v{p.x,p.y,0.};
      if (reachable(v,wheels) && geometry.free(angle,{},true) >= reach) {
        side=sign; lateral=true; return v;
      }
    }
  }
  for (double reach : {.40,.20,.08}) {
    if (geometry.free(heading,{},true) >= reach) {return Velocity{demand.x,demand.y,0.};}
  }
  // Voxel and handover slack are preferences, not extra body dimensions. Search
  // the wheel intervals at normal separation first, including tangential motion
  // out of pre-existing map overlap.
  const SlideGeometry passage(points,half,std::max(margin-handover_slack,epsilon),lead);
  const SlideGeometry body(points,half,epsilon,lead);
  auto angles = headings(false);
  for (const auto & w : wheels) {
    for (double a : {w.lo,w.hi,w.lo+pi,w.hi+pi}) {angles.push_back(a);}
  }
  std::stable_sort(angles.begin(),angles.end(),[&](double a,double b) {
    return std::cos(a-heading) > std::cos(b-heading);
  });
  // Prefer a short step along demand to a longer retreat. The stand-off is a
  // route preference: before reversing, allow a forward step whose swept body
  // is clear. A scan grazing that stand-off must not reverse fixed demand.
  for (double angle : angles) {
    const auto p=direction(angle)*speed;
    const Velocity v{p.x,p.y,0.};
    if (!reachable(v,wheels)) {continue;}
    const double available=passage.free(angle,{},true);
    for (double reach : {.20,.08,std::max(.02,.2*speed)}) {
      if (available >= reach || (available > epsilon && std::cos(angle-heading) > 0. &&
          body.free(angle,{},true) >= reach)) {
        side=std::sin(angle-heading)>=0. ? 1. : -1.;
        lateral=std::abs(wrap(angle-heading))>pi/4;
        return v;
      }
    }
  }
  return {};
}

struct ViewPlan {
  double heading, distance, yaw;
  // Intermediate translations in the initial base frame, before the final turn.
  Points waypoints;
};

inline std::optional<ViewPlan> routed_view(const Points & targets, const Points & points,
  const CameraView & camera, XY half, double margin, const std::vector<double> & angles)
{
  // Keep the direct search cheap. Only a blocked direct view needs this bounded
  // translation search; occupancy and separation are unchanged at each edge.
  constexpr double step = .08, resolution = .025, reach = .75;
  struct Node {XY p; double travel; int parent;};
  std::vector<Node> nodes{{{},0.,-1}};
  std::map<Cell,double> best{{cell({},resolution),0.}};
  using Entry = std::pair<double,int>;
  std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> queue;
  queue.push({0.,0});
  while (!queue.empty() && nodes.size() < 6000) {
    const auto [cost,index] = queue.top(); queue.pop();
    const auto node = nodes[index];
    if (node.travel > best.at(cell(node.p,resolution))+1.e-6) {continue;}
    if (index) {
      for (int degrees = -180; degrees <= 180; degrees += 10) {
        const double yaw = degrees*pi/180;
        const bool visible = std::all_of(targets.begin(),targets.end(),[&](XY p) {
          const auto c = camera.constraints(p-node.p,yaw);
          return *std::min_element(c.begin(),c.end()) >= 0.;
        });
        if (!visible || !turn_clear(points,yaw,half,margin,node.p)) {continue;}
        Points route;
        for (int i = index; i > 0; i = nodes[i].parent) {route.push_back(nodes[i].p);}
        std::reverse(route.begin(),route.end());
        const auto first = route.front();
        return ViewPlan{std::atan2(first.y,first.x),first.norm(),yaw,std::move(route)};
      }
    }
    Points shifted;
    shifted.reserve(points.size());
    for (auto p : points) {shifted.push_back(p-node.p);}
    const SlideGeometry geometry(shifted,half,margin,step);
    for (double heading : angles) {
      const auto next = node.p+direction(heading)*step;
      const double travel = node.travel+step;
      if (next.norm() > reach || travel > 1.5 || geometry.free(heading) < step-1.e-6) {continue;}
      const auto key = cell(next,resolution);
      const auto old = best.find(key);
      if (old != best.end() && old->second <= travel+1.e-6) {continue;}
      best[key] = travel;
      const int child = int(nodes.size());
      nodes.push_back({next,travel,index});
      // Dijkstra ordering keeps the first complete route short and bounded.
      queue.push({travel,child});
    }
  }
  return {};
}
inline std::optional<ViewPlan> plan_view(const Points & targets, const Points & points,
  const CameraView & camera, XY half, double margin, const std::vector<double> & angles,
  bool allow_stationary, bool translating = false)
{
  if (targets.empty() || points.empty()) {return {};}
  constexpr double max_slide = .75;
  const auto nonnegative = [](const auto & values) {
    return *std::min_element(values.begin(), values.end()) >= 0.;
  };
  if (!translating && allow_stationary && std::all_of(targets.begin(), targets.end(),
    [&](XY p) {return nonnegative(camera.constraints(p, 0.));})) {return ViewPlan{};}
  const XY nearest = *std::min_element(targets.begin(), targets.end(),
      [](XY a, XY b) {return a.norm() < b.norm();});
  Points group, single{nearest};
  for (auto p : targets) {
    if ((p - nearest).norm() <= .15) {group.push_back(p);}
  }
  const double radius = half.norm();
  const SlideGeometry geometry(points, half, margin, max_slide);
  std::vector<std::optional<double>> clearance(angles.size());
  size_t previous = 0;
  for (const Points * wanted : {&targets, static_cast<const Points *>(&group),
      static_cast<const Points *>(&single)})
  {
    if (wanted->size() == previous) {continue;}
    previous = wanted->size();
    std::vector<std::tuple<double, double, double, double, size_t>> plans;
    for (int degrees = -180; degrees <= 180; degrees += 10) {
      const double yaw = degrees * (pi / 180), turn = radius * std::abs(yaw);
      std::array<double, 3> minimum{inf, inf, inf};
      for (auto p : *wanted) {
        const auto constraints = camera.constraints(p, yaw);
        for (size_t i = 0; i < minimum.size(); ++i) {minimum[i] = std::min(minimum[i], constraints[i]);}
      }
      if (!translating && nonnegative(minimum) && std::abs(yaw) >= 1e-6 &&
        (allow_stationary || (rotate(camera.origin, yaw) - camera.origin).norm() >= .05))
      {
        plans.emplace_back(turn, 0., 0., yaw, 0);
        continue;
      }
      const auto initial = camera.constraints(wanted->front(), yaw);
      for (size_t i = 0; i < angles.size(); ++i) {
        const double h = angles[i];
        const auto moved = camera.constraints(wanted->front() - direction(h), yaw);
        double lower = 0., upper = max_slide;
        for (size_t j = 0; j < minimum.size(); ++j) {
          const double slope = moved[j] - initial[j];
          if (minimum[j] < 0. && slope <= 1e-9) {upper = -inf; break;}
          if (slope > 1e-9) {lower = std::max(lower, -minimum[j] / slope);}
          if (slope < -1e-9) {upper = std::min(upper, -minimum[j] / slope);}
        }
        const double step = std::max(lower + .015, translating || std::abs(yaw) < 1e-6 ? .06 : 0.);
        if (step <= upper) {plans.emplace_back(step + turn, h, step, yaw, i);}
      }
    }
    std::sort(plans.begin(), plans.end());
    for (const auto & [cost, h, step, yaw, index] : plans) {
      if (step) {
        if (!clearance[index]) {clearance[index] = geometry.free(h);}
        if (*clearance[index] < step - 1e-6) {continue;}
      }
      if (turn_clear(points, yaw, half, margin, direction(h) * step)) {return ViewPlan{h, step, yaw};}
    }
  }
  return routed_view(single,points,camera,half,margin,angles);
}

}  // namespace rover_autonomy::recovery
