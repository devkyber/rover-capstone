#pragma once

#include <deque>
#include <memory>
#include <tuple>

#include "recovery_defaults.hpp"
#include "recovery_geometry.hpp"

namespace rover_autonomy::recovery {

// Keep the capture scan shared by all track samples referring to it.
struct PeopleScan {
  std::vector<float> ranges;
  double angle, increment, minimum, maximum;
  Pose pose;

  int wrap_count() const
  {
    return std::abs(increment) * (ranges.size() + 1) >= 2 * pi ? int(ranges.size()) : 0;
  }

  bool free_at(XY point, double margin) const
  {
    const XY delta = point - pose.position;
    const double distance = delta.norm();
    if (distance < minimum || distance > maximum - margin) {return false;}
    double bearing = (std::atan2(delta.y, delta.x) - pose.yaw - angle) *
      std::copysign(1., increment);
    bearing = std::fmod(bearing, 2 * pi);
    if (bearing < 0.) {bearing += 2 * pi;}
    const int beam = int(std::nearbyint(bearing / std::abs(increment)));
    const int wrap = wrap_count(), size = int(ranges.size());
    for (int i = beam - 1; i <= beam + 1; ++i) {
      const int bin = wrap ? ((i % wrap) + wrap) % wrap : i;
      if (bin < 0 || bin >= size ||
        !(ranges[bin] > distance + margin && ranges[bin] <= maximum)) {return false;}
    }
    return true;
  }
};

struct Cluster {XY centre; double radius;};
inline std::vector<Cluster> clusters(const PeopleScan & scan, const PeopleConfig & cfg)
{
  struct Return {int beam; XY point;};
  std::vector<Return> returns;
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    if (r >= scan.minimum && r > 0. && r <= std::min(scan.maximum, cfg.max_range_m)) {
      returns.push_back({int(i), scan.pose.world(direction(scan.angle + i * scan.increment) * r)});
    }
  }
  if (returns.size() < 3) {return {};}
  std::vector<Points> groups(1);
  groups.back().push_back(returns.front().point);
  for (size_t i = 1; i < returns.size(); ++i) {
    const auto & a = returns[i - 1], & b = returns[i];
    const auto d = b.point - a.point;
    if (b.beam - a.beam > 2 || d.dot(d) > cfg.cluster_gap_m * cfg.cluster_gap_m) {
      groups.emplace_back();
    }
    groups.back().push_back(b.point);
  }
  const int wrap = scan.wrap_count();
  if (wrap && groups.size() > 1 && returns.front().beam + wrap - returns.back().beam <= 2 &&
    (returns.front().point - returns.back().point).norm() <= cfg.cluster_gap_m)
  {
    auto & last = groups.back();
    last.insert(last.end(), groups.front().begin(), groups.front().end());
    groups.front() = std::move(last);
    groups.pop_back();
  }
  std::vector<Cluster> result;
  for (const auto & group : groups) {
    if (group.size() < 3) {continue;}
    XY low{inf, inf}, high{-inf, -inf}, sum;
    for (auto p : group) {
      low = {std::min(p.x, low.x), std::min(p.y, low.y)};
      high = {std::max(p.x, high.x), std::max(p.y, high.y)};
      sum = sum + p;
    }
    if ((high - low).norm() > cfg.max_cluster_size_m) {continue;}
    const XY centre = sum * (1. / group.size());
    double radius = 0.;
    for (auto p : group) {radius = std::max(radius, (p - centre).norm());}
    result.push_back({centre, radius});
  }
  std::stable_sort(result.begin(), result.end(), [&](const Cluster & a, const Cluster & b) {
      return (a.centre - scan.pose.position).norm() < (b.centre - scan.pose.position).norm();
    });
  if (result.size() > size_t(cfg.max_tracks)) {result.resize(cfg.max_tracks);}
  return result;
}

struct Prediction {XY start, velocity; double radius, valid_for; bool confirmed;};

class PeopleTracker {
  struct Sample {double stamp; XY centre; std::shared_ptr<const PeopleScan> scan;};
  struct Track {
    XY centre, speed;
    double radius, stamp;
    double p00 = .035 * .035, p01 = 0., p10 = 0., p11 = .6 * .6;
    std::deque<Sample> samples;
    bool moving = false;
    double verified = -inf, confirmed = -inf;

    XY position(double time) const {return centre + speed * (time - stamp);}

    void update(Cluster group, double time, std::shared_ptr<const PeopleScan> scan,
      const PeopleConfig & cfg)
    {
      const double dt = time - stamp, a = .5 * dt * dt, q = .9 * .9;
      const double t00 = (p00 + dt * p10) + dt * (p01 + dt * p11) + q * a * a;
      const double t01 = p01 + dt * p11 + q * a * dt;
      const double t10 = p10 + dt * p11 + q * a * dt, t11 = p11 + q * dt * dt;
      const double k0 = t00 / (t00 + .035 * .035), k1 = t10 / (t00 + .035 * .035);
      const XY estimate = position(time), residual = group.centre - estimate;
      centre = estimate + residual * k0;
      speed = speed + residual * k1;
      p00 = t00 - k0 * t00;
      p01 = t01 - k0 * t01;
      p10 = t10 - k1 * t00;
      p11 = t11 - k1 * t01;
      radius = group.radius;
      stamp = time;
      samples.push_back({time, group.centre, scan});
      if (samples.size() > 5) {samples.pop_front();}
      const double magnitude = speed.norm();
      moving = false;
      if (samples.size() < 4 || magnitude < cfg.min_speed_mps || magnitude > cfg.max_speed_mps) {
        return;
      }
      const auto & middle = samples[samples.size() / 2], & first = samples.front();
      const XY along = speed * (1. / magnitude);
      if (std::min((middle.centre - first.centre).dot(along) / (middle.stamp - first.stamp),
        (group.centre - middle.centre).dot(along) / (time - middle.stamp)) < cfg.min_speed_mps) {return;}
      if (scan->free_at(first.centre, cfg.vacancy_margin_m) &&
        first.scan->free_at(group.centre, cfg.vacancy_margin_m)) {verified = time;}
      moving = time - verified < cfg.track_lifetime_s;
    }
  };

public:
  const PeopleConfig config;
  double stamp = -inf;

  bool observe(std::shared_ptr<const PeopleScan> scan, double time)
  {
    if (time - stamp < config.scan_period_s - 1e-6) {return false;}
    stamp = time;
    const auto groups = clusters(*scan, config);
    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
        [&](const Track & t) {return time - t.stamp >= config.track_lifetime_s;}), tracks_.end());
    std::vector<std::tuple<double, size_t, size_t>> pairs;
    for (size_t i = 0; i < tracks_.size(); ++i) {
      const auto predicted = tracks_[i].position(time);
      for (size_t j = 0; j < groups.size(); ++j) {
        const auto d = predicted - groups[j].centre;
        if (d.dot(d) <= config.association_m * config.association_m) {pairs.emplace_back(d.dot(d), i, j);}
      }
    }
    std::sort(pairs.begin(), pairs.end());
    std::vector<bool> matched_tracks(tracks_.size()), matched_clusters(groups.size());
    for (const auto & [distance, i, j] : pairs) {
      if (matched_tracks[i] || matched_clusters[j]) {continue;}
      tracks_[i].update(groups[j], time, scan, config);
      matched_tracks[i] = matched_clusters[j] = true;
    }
    std::vector<Track> retained;
    for (size_t i = 0; i < tracks_.size(); ++i) {
      if (matched_tracks[i] || tracks_[i].moving) {retained.push_back(std::move(tracks_[i]));}
    }
    tracks_ = std::move(retained);
    for (size_t j = 0; j < groups.size() && tracks_.size() < size_t(config.max_tracks); ++j) {
      if (matched_clusters[j]) {continue;}
      const auto [centre, radius] = groups[j];
      Track t{centre, {}, radius, time, .035 * .035, 0., 0., .6 * .6, {}};
      t.samples.push_back({time, centre, scan});
      tracks_.push_back(std::move(t));
    }
    return true;
  }

  void confirm(const Points & points, double time)
  {
    for (auto p : points) {
      Track * best = nullptr;
      double distance = inf;
      for (auto & t : tracks_) {
        if (std::abs(time - t.stamp) >= config.track_lifetime_s) {continue;}
        const double d = (p - t.position(time)).norm();
        if (d < distance) {distance = d; best = &t;}
      }
      if (best && distance <= config.association_m) {best->confirmed = std::max(best->confirmed, time);}
    }
  }

  std::vector<Prediction> predictions(double time) const
  {
    std::vector<Prediction> result;
    for (const auto & t : tracks_) {
      const double age = time - t.stamp, vision_age = time - t.confirmed;
      if (t.moving && age >= 0. && age < config.track_lifetime_s) {
        result.push_back({t.position(time), t.speed, t.radius, config.track_lifetime_s - age,
            vision_age >= 0. && vision_age <= config.vision_lifetime_s});
      }
    }
    return result;
  }

private:
  std::vector<Track> tracks_;
};

}  // namespace rover_autonomy::recovery
