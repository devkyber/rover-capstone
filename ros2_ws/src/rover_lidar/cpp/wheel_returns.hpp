#pragma once

#include <algorithm>
#include <array>
#include <deque>
#include <string>

#include "ld_protocol.hpp"

namespace rover_lidar {
using Vector = std::array<double, 3>;
using Quaternion = std::array<double, 4>;  // wxyz
struct Wheel {std::string name; double x, y, offset;};

class WheelReturns {
public:
  WheelReturns(std::vector<Wheel> wheels, double radius, double half_width, Vector origin,
    Quaternion rotation, const ScanAssembler & scan, double tyre_radius, double tyre_half_width,
    std::string filter_mode)
  : mode(std::move(filter_mode)), wheels_(std::move(wheels)), radius_(radius), half_width_(half_width),
    tyre_radius_(tyre_radius), tyre_half_width_(tyre_half_width), origin_(origin), offset_(scan.offset),
    half_bin_(.5 * scan.resolution), deviation_(2. * std::sin(half_bin_ / 2.))
  {
    if (mode != "off" && mode != "calibrated_echo" && mode != "cad_solid" && mode != "cad_echo") {
      throw std::invalid_argument("Unknown tyre filter mode " + mode);
    }
    const auto [w, x, y, z] = rotation;
    x_axis_ = {1. - 2.*(y*y + z*z), 2.*(x*y + w*z), 2.*(x*z - w*y)};
    y_axis_ = {2.*(x*y - w*z), 1. - 2.*(x*x + z*z), 2.*(y*z + w*x)};
    for (const auto & wheel : wheels_) {max_range_ = std::max(max_range_, std::hypot(wheel.x, wheel.y) + std::abs(wheel.offset));}
    max_range_ += std::hypot(radius_, half_width_) + std::hypot(origin[0], origin[1], origin[2]);
    for (size_t i = 0; i < scan.count; ++i) {
      const double angle = i * scan.resolution;
      bearings_.push_back({wrap_positive(offset_ - angle) / circle_rad,
        direction(angle), direction(angle - half_bin_), direction(angle + half_bin_)});
    }
  }

  template<class Angles>
  void update(double stamp, const Angles & angles)
  {
    if (!std::isfinite(stamp)) {return;}
    if (!history_.empty() && stamp < history_.back().time) {history_.clear();}
    if (!history_.empty() && stamp == history_.back().time) {history_.pop_back();}
    std::vector<double> values;
    values.reserve(wheels_.size());
    for (const auto & wheel : wheels_) {
      const auto item = angles.find(wheel.name);
      const bool valid = item != angles.end() && std::isfinite(item->second);
      values.push_back(valid ? item->second : std::numeric_limits<double>::quiet_NaN());
    }
    if (history_.size() == 32) {history_.pop_front();}
    history_.push_back({stamp, std::move(values)});
  }

  std::vector<size_t> mask(const Turn & turn, double start, double period,
    std::vector<size_t> * edge_candidates = nullptr,
    std::vector<size_t> * occluded = nullptr) const
  {
    if (occluded) {occluded->clear();}
    if (edge_candidates) {edge_candidates->clear();}
    std::vector<size_t> masked;
    if (history_.empty() || mode == "off") {return masked;}
    const bool calibrated = mode == "calibrated_echo";
    const bool solid = mode == "cad_solid";
    const bool exact = !calibrated && !turn.bearings.empty();
    if (!calibrated && (tyre_radius_ <= 0. || tyre_half_width_ <= 0.)) {return masked;}
    for (size_t i = 0; i < turn.ranges.size(); ++i) {
      const auto distance = turn.ranges[i];
      if (!(distance > 0. && distance <= max_range_)) {continue;}
      const auto & bin = bearings_[i];
      double phase = bin.phase;
      Vector ray = bin.ray;
      if (exact) {
        const auto angle = turn.bearings[i];
        if (!std::isfinite(angle)) {continue;}
        const auto clockwise = wrap_positive(offset_ - angle);
        phase = std::min(clockwise, circle_rad - clockwise) <= 2.5e-7 ? 0. : clockwise / circle_rad;
        ray = direction(angle);
      } else if (!calibrated && std::min(phase, 1. - phase) <= .5 / bearings_.size()) {
        continue;
      }
      const double time = start + phase * period;
      const auto right = std::lower_bound(history_.begin(), history_.end(), time,
        [](const Sample & sample, double at) {return sample.time < at;});
      const auto & before = right == history_.begin() ? history_.front() : *std::prev(right);
      const auto & after = right == history_.end() ? history_.back() : *right;
      const bool timely = calibrated ? std::min(std::abs(time-before.time), std::abs(time-after.time)) <= .045 :
        time == after.time || (time >= before.time && time <= after.time &&
        time-before.time <= .045 && after.time-time <= .045);
      if (!timely) {continue;}
      for (size_t wheel_index = 0; wheel_index < wheels_.size(); ++wheel_index) {
        const double angle = interpolate(time, before, after, wheel_index);
        if (!std::isfinite(angle)) {continue;}
        const auto & wheel = wheels_[wheel_index];
        const double c = std::cos(angle), s = std::sin(angle);
        const double x = origin_[0] - wheel.x, y = origin_[1] - wheel.y;
        const double along = x*c + y*s, across = -x*s + y*c - wheel.offset;
        const double z = origin_[2] + distance * ray[2];
        const auto local = [c, s](const Vector & d) {return Vector{d[0]*c+d[1]*s, -d[0]*s+d[1]*c, d[2]};};
        const auto beam = local(ray);
        const double pad = solid && !exact ? deviation_ * distance : 0.;
        const double tolerance = calibrated ? 0. : 3e-8;
        const double radius = (solid ? tyre_radius_ : radius_) - pad + tolerance;
        const double width = (solid ? tyre_half_width_ : half_width_) - pad + tolerance;
        const double radial_x = along + distance * beam[0];
        if (!(radial_x*radial_x + z*z <= radius*radius)) {continue;}
        const auto axial = across + distance*beam[1];
        if (std::abs(axial) > width) {
          // A ramp alone is ambiguous. Require a physically occluded beam
          // and the complete raw return profile before rejecting a tail.
          if (calibrated && tyre_radius_ > 0. && tyre_half_width_ > 0. &&
            axial*beam[1] > 0. &&
            intersects(along, across, local(bin.left), distance) &&
            intersects(along, across, local(bin.right), distance))
          {
            const bool bracket = time >= before.time && time <= after.time &&
              time-before.time <= .045 && after.time-time <= .045 &&
              std::abs(after.angles[wheel_index]-before.angles[wheel_index]) <= .01;
            // The last few rays can fall just after the 50 Hz encoder tick.
            // Use the last measured angle only for a stationary wheel with
            // two fresh samples. Never wait for another scan or predict motion.
            const bool stable_tail = right == history_.end() && history_.size() >= 2 &&
              time-before.time <= .008 && time-history_[history_.size()-2].time <= .035 &&
              std::abs(before.angles[wheel_index]-history_[history_.size()-2].angles[wheel_index]) <= .002;
            const bool edge = std::abs(axial) <= width + 2.*tyre_half_width_;
            if (((bracket && before.time < after.time) || stable_tail) &&
              echo_lobe(turn, i, along, across, c, s, edge))
            {
              if (occluded) {occluded->push_back(i);}
              masked.push_back(i);
              break;
            }
            if (edge_candidates && edge && bracket && edge_profile(turn, i, along, across, c, s)) {
              edge_candidates->push_back(i);
              break;
            }
          }
          continue;
        }
        if (calibrated || solid || (exact ? intersects(along, across, beam, distance) :
          intersects(along, across, local(bin.left), distance) && intersects(along, across, local(bin.right), distance))) {
          masked.push_back(i);
          break;
        }
      }
    }
    return masked;
  }

  const std::string mode;

private:
  struct Bearing {double phase; Vector ray, left, right;};
  struct Sample {double time; std::vector<double> angles;};
  std::vector<Wheel> wheels_;
  double radius_, half_width_, tyre_radius_, tyre_half_width_;
  Vector origin_, x_axis_, y_axis_;
  double offset_, half_bin_, deviation_, max_range_ = 0.;
  std::vector<Bearing> bearings_;
  std::deque<Sample> history_;

  // D800 at 0.2 degrees. A mixed return rises out of the measured
  // tyre surface and either falls back into it or breaks to background.
  // Use the unmodified scan. A short post, flat strip, hole or missing
  // wheel sample must not be interpreted as a return from the tread.
  bool echo_lobe(const Turn & turn, size_t i, double along, double across, double c, double s,
    bool edge) const
  {
    const auto & r = turn.ranges;
    if (r.size() != 1800 || turn.intensities.size() != r.size() ||
      i < 15 || i+15 >= r.size() || !(turn.intensities[i] >= 100.f)) {return false;}
    // Keep coherent surfaces and foreground notches, including a thin
    // target in front of an otherwise plausible return profile.
    if (!std::isfinite(turn.intensities[i])) {return false;}
    for (size_t width = 1; width <= 4; ++width) {
      for (size_t first = i+1-width; first <= i; ++first) {
        const double low = std::min(r[first-1], r[first+width]);
        const double high = std::max(r[first-1], r[first+width]);
        if (high <= r[i]+.075 && low > r[i]+.003 &&
          *std::max_element(r.begin()+first, r.begin()+first+width) < low-.003) {return false;}
      }
    }
    for (size_t j = i-3; j <= i; ++j) {
      if (r[j] == r[j+1] && r[j] == r[j+2] && r[j] == r[j+3]) {return false;}
    }
    for (size_t j = i-4; j <= i; ++j) {
      const auto bounds = std::minmax_element(r.begin()+j, r.begin()+j+5);
      if (*bounds.second - *bounds.first < .0025) {return false;}
    }
    const auto flank = [&](int sign) {
      int falling = 0, gaps = 0;
      double previous = r[i];
      for (int k = 1; k <= 15; ++k) {
        const int j = static_cast<int>(i) + sign*k;
        // Open tread can split a lobe. A gap is never an anchor.
        if (std::isinf(r[j]) && r[j] > 0. && ++gaps <= 4) {continue;}
        const double step = previous - r[j];
        previous = r[j];
        if (!(step >= -.025 && step <= .075 && turn.intensities[j] >= 100.f)) {return false;}
        if (step > .001) {++falling;}
        if (falling < 4 || r[i]-r[j] < .040) {continue;}
        const auto & d = bearings_[j].ray;
        const double a = along + r[j]*(c*d[0]+s*d[1]);
        const double b = across + r[j]*(-s*d[0]+c*d[1]);
        const double z = origin_[2] + r[j]*d[2];
        if (std::abs(b) <= half_width_ && a*a+z*z <= radius_*radius_) {return true;}
      }
      return false;
    };
    const auto background = [&](int sign) {
      for (int k = 1; k <= 7; ++k) {
        const int j = static_cast<int>(i) + sign*k;
        if (std::isfinite(r[j]) && r[j] >= std::max(.40, r[i]+.080) &&
          std::isfinite(r[j+sign]) && r[j+sign] >= r[i]+.080) {return true;}
        if (std::isinf(r[j]) && r[j] > 0.) {continue;}
        const double delta = r[j]-r[j-sign];
        if (!(delta >= -.035 && delta <= .075)) {return false;}
      }
      return false;
    };
    // At large steering angles the tread can split a view of another
    // surface. Only suppress intermediate samples on the steep transition
    // from tread to a separately observed, continuous background. Preserve
    // the background itself, the nearest surface and all ambiguous rays.
    const auto mixed = [&](int sign) {
      const int index = static_cast<int>(i);
      double prev = r[i];
      int rising = 0;
      for (int k = 1; k <= 9; ++k) {
        const int j = index + sign*k;
        if (!std::isfinite(r[j]) || r[j]-prev < -.003 || r[j]-prev > .075) {return false;}
        if (r[j] > prev+.002) {++rising;}
        prev = r[j];
        if (rising < 2 || prev < r[i]+.014) {continue;}
        bool surface = true;
        for (int n = 1; n <= 4; ++n) {
          if (!(std::abs(r[j+n*sign]-prev) < .008)) {surface = false; break;}
        }
        if (surface) {return true;}
      }
      return false;
    };
    const bool left = flank(-1), right = flank(1);
    // A continuous transition may cross the calibration band. Its inner
    // half needs the same two-surface evidence as the outer half.
    if (edge && ((left && right) || (left && background(1)) || (right && background(-1)))) {
      return true;
    }
    if (!(std::abs(r[i-1]-r[i+1]) >= .010)) {return false;}
    return (left && mixed(1)) || (right && mixed(-1));
  }

  // Field profiles in 20261216-024303_boot. A continuous ramp must start
  // on this wheel and end in a break. Never apply it at a different pitch.
  bool edge_profile(const Turn & turn, size_t i, double along, double across, double c, double s) const
  {
    const auto & r = turn.ranges;
    if (r.size() != 1800 || i < 9 || i+9 >= r.size()) {return false;}
    for (int sign : {-1, 1}) {
      const auto start = i - 9*sign;
      const auto & ray = bearings_[start].ray;
      const auto a = along + r[start]*(c*ray[0]+s*ray[1]);
      const auto b = across + r[start]*(-s*ray[0]+c*ray[1]);
      const auto z = origin_[2] + r[start]*ray[2];
      if (!(std::abs(b) <= half_width_ && a*a+z*z <= radius_*radius_ &&
        r[i]-r[start] >= .045)) {continue;}
      int rises = 0;
      bool continuous = true;
      for (int k = 0; k < 9; ++k) {
        const auto step = r[start+(k+1)*sign]-r[start+k*sign];
        if (!(step >= -.020 && step <= .041)) {continuous = false; break;}
        if (step > 0.) {++rises;}
      }
      if (!continuous || rises < 6) {continue;}
      for (int k = 1; k <= 5; ++k) {
        const auto next = r[i+k*sign];
        if (next >= std::max(.4, r[i]+.10)) {return true;}
        if (!(next >= r[i]-.025 && next <= r[i]+.041)) {break;}
      }
    }
    return false;
  }

  Vector direction(double angle) const
  {
    const double c = std::cos(angle), s = std::sin(angle);
    return {x_axis_[0]*c + y_axis_[0]*s, x_axis_[1]*c + y_axis_[1]*s, x_axis_[2]*c + y_axis_[2]*s};
  }

  static double interpolate(double time, const Sample & before, const Sample & after, size_t index)
  {
    if (time <= before.time) {return before.angles[index];}
    if (time >= after.time) {return after.angles[index];}
    return before.angles[index] + (time-before.time)/(after.time-before.time) * (after.angles[index]-before.angles[index]);
  }

  bool intersects(double along, double across, const Vector & ray, double distance) const
  {
    const auto [dx, dy, dz] = ray;
    double first = 0., last = distance + 3e-8;
    if (std::abs(dy) < 1e-12) {
      if (std::abs(across) > tyre_half_width_) {return false;}
    } else {
      const double a = (-tyre_half_width_ - across)/dy, b = (tyre_half_width_ - across)/dy;
      first = std::max(first, std::min(a, b));
      last = std::min(last, std::max(a, b));
      if (last < first) {return false;}
    }
    const double hit = std::clamp(-(along*dx + origin_[2]*dz) / std::max(dx*dx + dz*dz, 1e-24), first, last);
    const double x = along + hit*dx, z = origin_[2] + hit*dz;
    return x*x + z*z <= (tyre_radius_ + 3e-8)*(tyre_radius_ + 3e-8);
  }
};
}  // namespace rover_lidar
