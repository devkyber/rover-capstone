#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <functional>
#include <queue>
#include <vector>

namespace rover_route
{
struct Point
{
  double x, y;
  Point operator+(Point b) const {return {x+b.x, y+b.y};}
  Point operator-(Point b) const {return {x-b.x, y-b.y};}
  Point operator*(double k) const {return {x*k, y*k};}
  double dot(Point b) const {return x*b.x + y*b.y;}
  double cross(Point b) const {return x*b.y - y*b.x;}
  double squared() const {return dot(*this);}
  double norm() const {return std::sqrt(squared());}
};
using Path = std::vector<Point>;

struct Grid
{
  Point origin;
  double res;
  int width, height;
  std::vector<uint8_t> costs;

  bool free(Point p) const
  {
    auto q = (p-origin)*(1/res);
    return q.x >= 0 && q.y >= 0 && q.x < width && q.y < height &&
           costs[int(q.y)*width+int(q.x)] == 0;
  }
  Path obstacles() const
  {
    Path out;
    for (int i = 0; i < width*height; ++i) {
      if (costs[i] >= 253 && costs[i] != 255) {
        out.push_back(origin + Point{i%width+.5, i/width+.5}*res);
      }
    }
    return out;
  }
};

// Build once per snapshot. The same exact nearest-point distance is used
// for every sample on every candidate, including between cell centres.
class Nearest
{
  Path points_;
  void split(size_t lo, size_t hi, bool y)
  {
    if (hi-lo <= 12) {return;}
    const auto mid = lo+(hi-lo)/2;
    std::nth_element(points_.begin()+lo, points_.begin()+mid, points_.begin()+hi,
      [y](Point a, Point b) {return y ? a.y<b.y : a.x<b.x;});
    split(lo, mid, !y);
    split(mid+1, hi, !y);
  }
  double visit(Point p, double best, size_t lo, size_t hi, bool y) const
  {
    if (hi-lo <= 12) {
      for (auto i=lo; i<hi; ++i) {best=std::min(best,(p-points_[i]).squared());}
      return best;
    }
    const auto mid = lo+(hi-lo)/2;
    auto d = p-points_[mid];
    best = std::min(best, d.squared());
    const double delta = y ? d.y : d.x;
    if (delta <= 0) {
      best = visit(p, best, lo, mid, !y);
      if (delta*delta < best) {best = visit(p, best, mid+1, hi, !y);}
    } else {
      best = visit(p, best, mid+1, hi, !y);
      if (delta*delta < best) {best = visit(p, best, lo, mid, !y);}
    }
    return best;
  }

public:
  explicit Nearest(const Path & points) : points_(points) {split(0, points_.size(), false);}
  double squared(Point p, double cap) const {return visit(p, cap, 0, points_.size(), false);}
};

// Costs are preferences in metres, never extra forbidden cells. Penalize both
// the worst pinch and how long the centreline runs close to measured obstacles.
inline double score(const Path & route, const Path & marks, double target, double step,
  double * pinch = nullptr, const Nearest * index = nullptr)
{
  double peak = 0, exposure = 0, length = 0;
  for (size_t i = 1; i < route.size(); ++i) {
    auto d = route[i]-route[i-1];
    double len = d.norm();
    int n = std::max(1, int(std::ceil(len/step)));
    length += len;
    for (int j = 0; j <= n; ++j) {
      auto p = route[i-1]+d*(double(j)/n);
      double nearest = target*target;
      if (index) {nearest=index->squared(p, nearest);}
      else {for (auto m : marks) {nearest = std::min(nearest, (p-m).squared());}}
      double deficit = target-std::sqrt(nearest);
      peak = std::max(peak, deficit);
      exposure += deficit*len/(n+1);
    }
  }
  if (pinch) {*pinch = peak;}
  return peak + 2*exposure + .06*length;
}

constexpr double horizon = 2.5;
constexpr double passage_horizon = 5.;
constexpr double max_bend = .50;

// Limit processing by path length rather than disabling the first turn
// whenever the destination is distant. Keep the accepted suffix intact.
inline size_t prefix_end(const Path & path, double span = horizon)
{
  if (path.empty()) {return 0;}
  double travel = 0;
  for (size_t i = 1; i < path.size(); ++i) {
    travel += (path[i]-path[i-1]).norm();
    if (travel > span) {return i-1;}
  }
  return path.size()-1;
}

// Keep Smac's accepted endpoint (including tolerance). Replace only a short,
// nearly direct approach. Empty result means use the entire original plan.
inline Path improve(const Grid & grid, const Path & raw, double half_width, const Path & previous,
  const Path & drops = {}, double sweep = 0, Point onward = {0.,0.},
  const Path & local = {}, double body_radius = 0.)
{
  if (raw.size() < 3 || !(grid.res >= .01 && grid.res <= .10 && half_width > 0)) {return {};}
  auto a = raw.front(), chord = raw.back()-a;
  double length = chord.norm();
  if (!(length >= .40 && length <= horizon)) {return {};}
  double travel = 0;
  for (size_t i = 1; i < raw.size(); ++i) {travel += (raw[i]-raw[i-1]).norm();}
  if (travel > 1.4*length) {return {};}
  auto marks = grid.obstacles();
  // Only the route ranking uses this extra clearance. The accepted
  // global route, map cells and the downstream collision checks stay intact.
  const double target = std::max(half_width, body_radius) + grid.res/std::sqrt(2.);
  const auto global = marks;
  for (auto p : local) {
    if (std::isfinite(p.x) && std::isfinite(p.y) &&
      (p-a).norm() <= horizon+max_bend+target) {marks.push_back(p);}
  }
  if (marks.empty() && drops.empty()) {return {};}
  double step = .45*grid.res;
  const Nearest all_index(marks), global_index(global);
  double baseline = 0, global_pinch = 0.;
  if (!local.empty()) {score(raw, global, target, step, &global_pinch);}
  auto rank = [&](const Path & path, bool original) {
    double pinch = 0;
    double value = score(path, marks, target, step, &pinch, &all_index);
    if (original) {baseline = pinch;}
    if (pinch > baseline + 1.e-6) {return std::numeric_limits<double>::infinity();}
    if (!original && !local.empty() && pinch > global_pinch+1.e-6) {
      double check = 0.;
      score(path, global, target, step, &check, &global_index);
      if (check > global_pinch+1.e-6) {return std::numeric_limits<double>::infinity();}
    }
    // A retained floor edge can stop propulsion before a centreline mark
    // would. Prefer to turn away early, without modifying any map cells.
    if (!drops.empty() && sweep > 0) {
      value += 2*score(path, drops, sweep + grid.res, step);
    }
    return value;
  };
  double best = rank(raw, true) - .005;
  if (best <= .06*length) {return {};}
  Point normal{-chord.y/length, chord.x/length};
  const bool join = onward.norm() > 1.e-6;
  if (join && onward.dot(chord) < .8*onward.norm()*length) {return {};}
  const double slope = join ? length*length*onward.dot(normal)/onward.dot(chord) : 0.;
  double prior = 0;
  if (!previous.empty() && (previous.back()-raw.back()).norm() < grid.res &&
    (previous.front()-a).norm() < .25)
  {
    prior = (previous[previous.size()/2]-a).dot(normal);
  }
  Path chosen;
  // Cubics with early, centred and late apex. The derivative bound keeps
  // adjacent samples closer than half a cell even on the steepest section.
  const double limit = std::min(max_bend, .34*length);
  for (int k = 0; k <= int(limit/.02); ++k) {
    for (double skew : {0., .25, -.25, .5}) {
      for (double sign : {1., -1.}) {
        if (k == 0 && (sign < 0 || skew != 0)) {continue;}
        double bend = sign*k*.02;
        const double correction = join ? slope+4*bend*(1-skew) : 0.;
        int n = int(std::ceil(std::hypot(length, 4*std::abs(bend)*(1+std::abs(skew))+
                                           std::abs(correction))/step));
        Path candidate;
        candidate.reserve(n+1);
        for (int j = 0; j <= n; ++j) {
          double u = double(j)/n;
          // Match the outgoing tangent over the last quarter of the curve.
          const double t = std::max(0., 4*u-3.);
          const double offset = 4*bend*u*(1-u)*(1+skew*(1-2*u)) + .25*correction*t*t*(t-1.);
          auto p = a + chord*u + normal*offset;
          if (std::abs(offset) > max_bend || !grid.free(p)) {break;}
          candidate.push_back(p);
        }
        if (int(candidate.size()) != n+1) {continue;}
        candidate.back() = raw.back();
        double value = rank(candidate, false) + .025*std::abs(bend-prior);
        if (value < best) {best = value; chosen = std::move(candidate);}
      }
    }
  }
  return chosen;
}

// Search a wider approach when the unexpanded centreline grazes a wall.
// This preference never changes costmap cells. Preserve Smac's endpoints,
// use only known free cells, and compare the entire rejoin against the
// existing approach before substituting anything.
inline Path passage(const Grid & grid, const Path & raw, double radius,
  const Path & local = {}, const Path & drops = {}, double sweep = 0.)
{
  if (raw.size()<3 || grid.res<.01 || grid.res>.10 || !(radius>0) ||
    !grid.free(raw.front()) || !grid.free(raw.back())) {return {};}
  const int w=grid.width, h=grid.height;
  const auto start=raw.front(), end=raw.back();
  if ((end-start).norm()<.6 || grid.costs.size()>180000) {return {};}
  const auto global=grid.obstacles();
  auto marks=global;
  for (auto p:local) {
    if (std::isfinite(p.x) && std::isfinite(p.y)) {marks.push_back(p);}
  }
  if (marks.empty()) {return {};}
  const Nearest index(marks);
  const double desired=radius+grid.res/std::sqrt(2.), step=.45*grid.res;
  double pinch=0.;
  const double baseline=score(raw,marks,desired,step,&pinch,&index);
  if (pinch<.025) {return {};}
  auto cell=[&](Point p) {
    auto q=(p-grid.origin)*(1./grid.res);
    return int(q.y)*w+int(q.x);
  };
  auto centre=[&](int i) {
    return grid.origin+Point{i%w+.5,i/w+.5}*grid.res;
  };
  const int src=cell(start), dest=cell(end);
  const auto inf=std::numeric_limits<double>::infinity();
  std::vector<double> cost(w*h,inf), weight(w*h,-1.);
  std::vector<int> parent(w*h,-1);
  using Entry=std::pair<double,int>;
  std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> open;
  cost[src]=0.;
  open.emplace(0.,src);
  int visits=0;
  while (!open.empty() && visits<24000) {
    auto [priority,i]=open.top();
    open.pop();
    if (i==dest) {break;}
    if (priority>cost[i]+(centre(i)-centre(dest)).norm()+1.e-8) {continue;}
    ++visits;
    for (int dy=-1; dy<=1; ++dy) {
      for (int dx=-1; dx<=1; ++dx) {
        int x=i%w+dx, y=i/w+dy;
        if ((!dx && !dy) || x<0 || x>=w || y<0 || y>=h) {continue;}
        int j=y*w+x;
        if (grid.costs[j] || (dx && dy && (grid.costs[i+dx] || grid.costs[i+dy*w]))) {continue;}
        if (weight[j]<0.) {
          double gap=std::sqrt(index.squared(centre(j),desired*desired));
          double deficit=(desired-gap)/desired;
          weight[j]=1.+50.*deficit*deficit;
        }
        double next=cost[i]+grid.res*(dx && dy ? std::sqrt(2.) : 1.)*weight[j];
        if (next+1.e-9>=cost[j]) {continue;}
        cost[j]=next;
        parent[j]=i;
        open.emplace(next+(centre(j)-centre(dest)).norm(),j);
      }
    }
  }
  if (visits>=24000 || parent[dest]<0) {return {};}
  Path next{end};
  for (int i=parent[dest]; i!=src; i=parent[i]) {next.push_back(centre(i));}
  next.push_back(start);
  std::reverse(next.begin(),next.end());
  // Smooth in the corridor. Reject even a short shortcut through a wall
  // or an unknown cell. Keep the earlier shape if a corner gets worse.
  const Nearest static_index(global);
  double original_static=0.;
  score(raw,global,desired,step,&original_static,&static_index);
  auto valid=[&](const Path & path) {
    double length=0.;
    for (size_t i=1; i<path.size(); ++i) {
      auto d=path[i]-path[i-1];
      length+=d.norm();
      const int n=std::max(1,int(std::ceil(d.norm()/step)));
      for (int k=1; k<=n; ++k) {
        if (!grid.free(path[i-1]+d*(double(k)/n))) {return false;}
      }
    }
    if (length>1.8*(end-start).norm()+.4) {return false;}
    double worst=0.;
    score(path,global,desired,step,&worst,&static_index);
    if (worst>original_static+1.e-6) {return false;}
    if (!drops.empty() && sweep>0 &&
      score(path,drops,sweep+grid.res,step)>score(raw,drops,sweep+grid.res,step)) {return false;}
    return true;
  };
  Path best;
  double limit=baseline-.025;
  for (int pass=0; pass<=16; ++pass) {
    if (pass) {
      auto prev=next;
      for (size_t i=1; i+1<next.size(); ++i) {
        next[i]=prev[i]*.5+(prev[i-1]+prev[i+1])*.25;
      }
    }
    if (pass%4) {continue;}
    double worst=0.;
    double value=score(next,marks,desired,step,&worst,&index);
    if (worst<=pinch+1.e-6 && value<limit && valid(next)) {
      best=next;
      limit=value;
    }
  }
  return best;
}

// Try the original bend first, then compare a wider passage against that
// result. end_idx indexes the original samples, not the resampled curve.
inline Path refine(const Grid & grid, const Path & raw, double half, const Path & prior,
  const Path & drops, double sweep, const Path & local, double radius, size_t & end_idx)
{
  end_idx = prefix_end(raw);
  if (end_idx < 2) {return {};}
  Point onward = end_idx+1 < raw.size() ? raw[end_idx+1]-raw[end_idx] : Point{0.,0.};
  Path first(raw.begin(), raw.begin()+end_idx+1);
  auto curve = improve(grid, first, half, prior, drops, sweep, onward, local, radius);
  const auto join = prefix_end(raw, passage_horizon);
  Path approach = curve.empty() ? first : curve;
  approach.insert(approach.end(), raw.begin()+end_idx+1, raw.begin()+join+1);
  auto detour = passage(grid, approach, radius, local, drops, sweep);
  if (detour.size() >= 3) {
    auto incoming = detour.back()-detour[detour.size()-2];
    if (join+1 == raw.size() || incoming.dot(raw[join+1]-raw[join]) >= 0.) {
      end_idx = join;
      return detour;
    }
  }
  return curve;
}

// Endpoints and origin are in the same fixed frame at scan acquisition.
// A real hit or occluder anywhere in the cell's cone wins over farther rays.
inline bool observed_free(Point cell, double res, Point origin, const Path & hits)
{
  auto v = cell-origin;
  double r = v.norm();
  if (!(r >= 2*res && r <= .65)) {return false;}
  int count = 0;
  bool centre = false;
  for (auto hit : hits) {
    auto ray = hit-origin;
    if (v.dot(ray) <= 0) {continue;}
    double cross = std::abs(v.cross(ray)), range = ray.norm();
    if (range <= r+res && cross <= .71*res*range) {return false;}
    if (range > r+res && range <= 5. && cross <= .25*res*range) {
      ++count;
      centre |= cross <= .08*res*range;
    }
  }
  return centre && count >= 3;
}
// A retained depth mark is never cleared on age or a laser ray alone.
// Require independent full-cell ground observations after the last mark.
struct DepthEvidence
{
  int64_t mark = 0, floor = 0;
  unsigned hits = 0;
  void observe(int64_t t) {
    if (t > mark) {mark = t; hits = 0;}
  }
  bool support(int64_t t, bool clear) {
    if (t <= floor || t <= mark || mark <= 0) {return false;}
    if (!clear || t - floor > 500000000) {hits = 0;}
    floor = t;
    return clear && ++hits >= 3 && t-mark >= 600000000;
  }
};
}  // namespace rover_route
