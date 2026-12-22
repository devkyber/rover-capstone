#pragma once

#include "depth_geometry.hpp"

#include <string>

namespace rover_autonomy::depth {
using SteeringDegrees = std::array<double,4>;
struct SteeringWindow {SteeringDegrees low, high;};

// Geometry adapted from private/team/w52.patch; ray occlusion replaces its
// measured-point mask. Build defaults are generated from drive/config/rover.yaml.
struct SelfGeometry {
  struct Wheel {std::string name; double x, y, offset; double min_deg = -180., max_deg = 180.;};
  std::vector<Wheel> wheels;
  double radius = 0., half_width = 0., module_radius = 0.;

  SelfOcclusion model(const Pose & sensor, const SteeringWindow & window) const
  {
    auto bounded = *this;
    for (size_t i = 0; i < wheels.size(); ++i) {
      bounded.wheels[i].min_deg = std::clamp(window.low[i],wheels[i].min_deg,wheels[i].max_deg);
      bounded.wheels[i].max_deg = std::clamp(window.high[i],wheels[i].min_deg,wheels[i].max_deg);
    }
    return bounded.model(sensor,std::nullopt);
  }

  SelfOcclusion model(const Pose & sensor, const std::optional<SteeringDegrees> & angles) const
  {
    if (wheels.size() > 4) {throw std::invalid_argument("too many self wheels");}
    SelfOcclusion result{};
    result.count = int(wheels.size());
    result.full_sweep = !angles;
    result.radius = radius; result.half_width = half_width; result.module_radius = module_radius;
    for (int i = 0; i < 3; ++i) {
      result.origin[i] = sensor.translation[i];
      for (int j = 0; j < 3; ++j) {result.rotation[3*i+j] = sensor.rotation(i,j);}
    }
    for (size_t i = 0; i < wheels.size(); ++i) {
      const auto & w = wheels[i];
      const double angle = angles ? radians((*angles)[i]) : 0.;
      result.wheels[i] = {float(w.x),float(w.y),float(w.offset),float(std::cos(angle)),float(std::sin(angle))};
      if (!angles && w.max_deg-w.min_deg < 360.) {
        if (!(w.max_deg >= w.min_deg)) {throw std::invalid_argument("invalid self steering limits");}
        auto & swept = result.wheels[i];
        swept.sweep_count = std::max(1,int(std::ceil((w.max_deg-w.min_deg)/4.)));
        if (swept.sweep_count > 96) {throw std::invalid_argument("self steering sweep too large");}
        const double step = radians(w.max_deg-w.min_deg)/swept.sweep_count;
        const double reach = std::hypot(std::abs(w.offset)+std::max(half_width,module_radius),
          std::max(radius,module_radius));
        swept.sweep_padding = float(2*reach*std::sin(step/4.));
        for (int j = 0; j < swept.sweep_count; ++j) {
          const double mid = radians(w.min_deg)+(j+.5)*step;
          swept.sweep_cosine[j] = float(std::cos(mid));
          swept.sweep_sine[j] = float(std::sin(mid));
        }
      }
    }
    return result;
  }
};

class SteeringHistory {
public:
  void update(int64_t stamp, const SteeringDegrees & angles, const SteeringDegrees & rates = {})
  {
    for (size_t i = 0; i < angles.size(); ++i) {
      if (!std::isfinite(angles[i]) || !std::isfinite(rates[i])) {clear(); return;}
    }
    const auto at = std::lower_bound(samples_.begin(),samples_.end(),stamp,
      [](const auto & sample, int64_t t) {return sample.stamp < t;});
    if (at != samples_.end() && at->stamp == stamp) {return;}
    samples_.insert(at,{stamp,angles,rates});
    if (samples_.size() > 128) {samples_.pop_front();}
  }
  void clear() {samples_.clear();}
  std::optional<SteeringDegrees> at(int64_t stamp, int64_t age) const
  {
    for (auto it = samples_.rbegin(); it != samples_.rend(); ++it) {
      if (it->stamp > stamp) {continue;}
      return stamp-it->stamp <= age ? std::optional<SteeringDegrees>(it->angles) : std::nullopt;
    }
    return {};
  }

  std::optional<SteeringWindow> held(int64_t stamp, int64_t age, double lag, double acceleration = 0.) const
  {
    for (auto it = samples_.rbegin(); it != samples_.rend(); ++it) {
      if (it->stamp > stamp) {continue;}
      const double dt = double(stamp-it->stamp)*1.e-9;
      if (!(lag > 0.) || dt > age*1.e-9+4*lag) {return {};}
      SteeringWindow result{};
      for (size_t i = 0; i < result.low.size(); ++i) {
        // With a held target the measured angular rate decays. Cover the
        // entire lag trajectory and its remaining tail, rather than treating
        // a predicted angle as fresh measured floor-clearance evidence.
        const double predicted = it->angles[i]+it->rates[i]*lag*(1.-std::exp(-dt/lag));
        const double tail = std::abs(it->rates[i])*lag*std::exp(-dt/lag);
        const double uncertainty = .5*acceleration*dt*dt;
        result.low[i] = std::min(it->angles[i],predicted)-tail-uncertainty;
        result.high[i] = std::max(it->angles[i],predicted)+tail+uncertainty;
      }
      return result;
    }
    return {};
  }
private:
  struct Sample {int64_t stamp; SteeringDegrees angles, rates;};
  std::deque<Sample> samples_;
};
}  // namespace rover_autonomy::depth
