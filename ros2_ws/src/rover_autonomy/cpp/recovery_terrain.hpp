#pragma once

#include "recovery_defaults.hpp"
#include "recovery_geometry.hpp"

namespace rover_autonomy::recovery {

// Smoothing can continue after a scan or its TF has stopped arriving.
// Fresh decisions can sustain an intentional deceleration, but a zero
// decision cannot revive an expired forward command.
struct ForwardSource {
  int64_t stamp_ns = 0;
  double until = -inf;

  static void clean_yaw(double & x, double yaw)
  {
    // A pure pivot can acquire roundoff from the wheel projection.
    if (yaw != 0. && std::abs(x) <= std::numeric_limits<double>::epsilon()) {x = 0.;}
  }

  bool accept(int64_t ns, double now, double expiry, bool forward, bool support)
  {
    if (ns <= stamp_ns || !(now < expiry)) {
      until = -inf;
      return false;
    }
    stamp_ns = ns;
    if (forward || (now < until && support)) {until = expiry;}
    return true;
  }

  static bool observed(const Grid & patch, double half_width)
  {
    if (!patch.valid()) {return false;}
    for (int row = 0; row < patch.height; ++row) {
      if (std::abs(patch.centre(0,row).y) < half_width && patch.at(0,row) == 0) {return true;}
    }
    return false;
  }
};

inline double stop_distance(double delay, double decel)
{
  return depth_tolerance + terminal_crawl * (delay + terminal_crawl / (2 * decel));
}

inline double braking_limit(double distance, const TerrainConfig & cfg, double age)
{
  double delay = cfg.terrain_latency_s + std::max(0., age);
  const double decel = cfg.terrain_brake_mps2;
  if (distance < stop_distance(delay, decel)) {return 0.;}
  delay += cfg.terrain_command_period_s;
  const double available = distance - depth_tolerance;
  return 2 * available / (delay + std::sqrt(delay * delay + 2 * available / decel));
}

inline double swept_limit(const Points & points, Velocity v, XY half, const TerrainConfig & cfg,
  double age, bool circular = false, XY pivot = {})
{
  const double radius = circular ? half.x : half.norm();
  const double speed = v.speed() + (circular ? 0. : radius * std::abs(v.yaw));
  if (speed <= 1e-6 || points.empty()) {return 1.;}
  const double delay = cfg.terrain_latency_s + std::max(0., age), decel = cfg.terrain_brake_mps2;
  double horizon = delay + speed / (2 * decel) + cfg.terrain_command_period_s;
  const double steps = std::max(3., std::ceil(horizon / .04));
  horizon = std::max(horizon, (stop_distance(delay, decel) + .003) / speed);
  const double reach = radius + speed * horizon + .05;
  const XY padded = half + XY{sweep_padding, sweep_padding};
  struct Return {XY point; double gap;};
  std::vector<Return> nearby;
  const auto gap = [&](XY p) {
    return circular ? p.norm() - padded.x : std::max(std::abs(p.x) - padded.x, std::abs(p.y) - padded.y);
  };
  for (auto p : points) {
    p = p - pivot;
    if (p.dot(p) <= reach * reach) {nearby.push_back({p, gap(p)});}
  }
  if (nearby.empty()) {return 1.;}
  for (double step = 0.; step < steps; ++step) {
    const double t = .04 + (horizon - .04) * step / (steps - 1.);
    const auto [c, s] = direction(t * v.yaw);
    const bool curve = std::abs(v.yaw) > 1e-5;
    const double a = curve ? s / v.yaw : t, b = curve ? (1. - c) / v.yaw : 0.;
    const XY delta{a * v.x - b * v.y, b * v.x + a * v.y};
    for (const auto & p : nearby) {
      const auto q = p.point - delta;
      const double next = gap(circular ? q : XY{q.x * c + q.y * s, q.y * c - q.x * s});
      if (next < std::min(0., p.gap - .003) ||
        (!circular && p.gap >= -sweep_padding && next < -sweep_padding))
      {
        return std::min(1., braking_limit(speed * t, cfg, age) / speed);
      }
    }
  }
  return 1.;
}

inline double drop_motion_limit(const Points & points, Velocity v, double radius,
  const TerrainConfig & cfg)
{
  if (v.yaw && v.speed() <= 1e-6 &&
    std::any_of(points.begin(), points.end(), [&](XY p) {return p.norm() <= radius + sweep_padding;}))
  {
    return 0.;
  }
  return swept_limit(points, v, {radius, radius}, cfg, 0., true);
}

inline bool measured_reverse(const Points & points, bool surround, bool fresh, XY half,
  double margin, double distance, const Points & drops, const Points & mapped, double map_margin)
{
  if (!surround || !fresh) {return false;}
  return std::min({free_distance(points, pi, half, margin, distance),
    drop_distance(drops, pi, half.norm() + sweep_padding, distance),
    mapped_distance(mapped, pi, half, map_margin, distance)}) >= distance - 1e-9;
}

inline double wheel_swept_limit(const Points & points, Velocity v, const Wheels & wheels,
  const TerrainConfig & cfg, double age, double cell_margin = 0.)
{
  double scale = 1.;
  for (const auto & w : wheels) {
    const double reach = std::abs(w.offset) + cell_margin;
    scale = std::min(scale, swept_limit(points,
        {v.x - v.yaw * w.pivot.y, v.y + v.yaw * w.pivot.x, v.yaw}, {reach, reach},
        cfg, age, true, w.pivot));
    if (scale == 0.) {break;}
  }
  return scale;
}

enum class Floor {unknown, clear, crest, hazard, stationary, invalid};

inline Floor swept_floor_state(const Grid & g, Velocity v, XY half, bool ignore_hazard = false)
{
  if (std::all_of(g.data.begin(), g.data.end(), [](int value) {return value == -1;})) {
    return Floor::unknown;
  }
  const double res = g.resolution;
  if (v.x > 0. && v.y == 0. && v.yaw == 0.) {
    const double first = std::floor((-half.y - g.origin.y) / res);
    const double end = std::ceil((half.y - g.origin.y) / res);
    const int y0 = int(std::clamp(first, 0., double(g.height)));
    const int y1 = int(std::clamp(end, 0., double(g.height)));
    bool crest = false, unknown = end - first > y1 - y0;
    for (int y = y0; y < y1; ++y) {
      for (int x = 0; x < g.width; ++x) {
        const int value = g.at(x, y);
        if (value == 100 && !ignore_hazard) {return Floor::hazard;}
        crest |= value == 50;
        unknown |= value != 0;
      }
    }
    return crest ? Floor::crest : (unknown ? Floor::unknown : Floor::clear);
  }

  const double speed = v.speed(), bound = speed + std::abs(v.yaw) * half.norm();
  if (bound == 0.) {return Floor::unknown;}
  const double far = g.origin.x + g.width * res, dt = .4 * res / bound;
  const double horizon = std::min({255 * dt, speed ? 2 * far / speed : inf,
      v.yaw ? pi / (2 * std::abs(v.yaw)) : inf});
  const int steps = std::max(2, int(std::ceil(horizon / dt)) + 1);
  const int edge_steps = std::max(3, int(std::ceil(4 * half.y / res)) + 1);
  const XY padded = half + XY{.2 * res, .2 * res};
  bool crest = false, unknown = false, front = false, front_outside = false, passed = false;
  for (int i = 0; i < steps; ++i) {
    const double t = horizon * i / (steps - 1), mid = v.yaw * t / 2;
    const double chord = mid ? t * std::sin(mid) / mid : t;
    const XY delta = rotate({v.x, v.y}, mid) * chord;
    const auto [c, s] = direction(2 * mid);
    const double ac = std::abs(c), as = std::abs(s);
    const double cell_axis = .5 * res * (ac + as);
    const XY extent{padded.x * ac + padded.y * as + .5 * res,
      padded.x * as + padded.y * ac + .5 * res};
    const auto index = [&](double value, double origin, int lo, int hi) {
      return int(std::clamp(std::floor((value - origin) / res), double(lo), double(hi)));
    };
    const int x0 = index(delta.x - extent.x, g.origin.x, 0, g.width);
    const int x1 = index(delta.x + extent.x, g.origin.x, -1, g.width - 1);
    const int y0 = index(delta.y - extent.y, g.origin.y, -1, g.height);
    const int y1 = index(delta.y + extent.y, g.origin.y, -2, g.height);
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        const int value = (y < 0 || y >= g.height) ? -1 : g.at(x, y);
        if (value == 0) {continue;}
        const auto q = g.centre(x, y) - delta;
        if (std::abs(q.x) > extent.x || std::abs(q.y) > extent.y ||
          std::abs(c * q.x + s * q.y) > padded.x + cell_axis ||
          std::abs(-s * q.x + c * q.y) > padded.y + cell_axis) {continue;}
        if (value == 100 && !ignore_hazard) {return Floor::hazard;}
        crest |= value == 50;
        unknown = true;
      }
    }
    for (int j = 0; j < edge_steps && !front_outside; ++j) {
      const double edge = -half.y + 2 * half.y * j / (edge_steps - 1);
      const XY p = delta + XY{half.x * c - edge * s, half.x * s + edge * c};
      if (p.x >= g.origin.x && p.x < far) {
        front = true;
        const double y = std::floor((p.y - g.origin.y) / res);
        front_outside = y < 0 || y >= g.height;
      }
    }
    passed = delta.x - half.x * ac - half.y * as >= far;
    if (passed) {break;}
  }
  if (crest) {return Floor::crest;}
  return v.x <= 0. || std::abs(v.y) > v.x || std::abs(v.yaw) * half.y >= v.x ||
         !passed || !front || front_outside || unknown ? Floor::unknown : Floor::clear;
}

inline std::pair<double, Floor> floor_policy(const Grid * patch, Velocity v, XY half,
  bool require_floor, double unknown_limit, const TerrainConfig & cfg, const Wheels & wheels, double age)
{
  if (!v.finite()) {return {0., Floor::invalid};}
  if (!v.x && !v.y && !v.yaw) {return {1., Floor::stationary};}
  auto state = patch ? swept_floor_state(*patch, v, half) : Floor::unknown;
  double scale = 1.;
  if (patch && (state == Floor::hazard || !wheels.empty())) {
    const auto & g = *patch;
    Points hazards;
    for (int y = 0; y < g.height; ++y) {
      for (int x = 0; x < g.width; ++x) {
        if (g.at(x, y) == 100) {hazards.push_back(g.centre(x, y));}
      }
    }
    const double pad = g.resolution / 2;
    scale = wheel_swept_limit(hazards, v, wheels, cfg, age, pad);
    if (state == Floor::hazard) {
      scale = std::min(scale, swept_limit(hazards, v, half + XY{pad, pad}, cfg, age));
    }
    if (scale < 1.) {state = Floor::hazard;}
    if (scale == 0.) {return {0., state};}
    if (state == Floor::hazard &&
      std::find(g.data.begin(), g.data.end(), 50) != g.data.end() &&
      swept_floor_state(g, v, half, true) == Floor::crest)
    {
      state = Floor::crest;
    }
  }
  const double speed = v.speed();
  if (speed && (state == Floor::crest || (state == Floor::unknown && require_floor))) {
    scale = std::min(scale, unknown_limit / speed);
  }
  return {scale, state};
}

}  // namespace rover_autonomy::recovery
