#include "swerve.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace rover_drive
{
namespace
{
constexpr double radians(double degrees) {return degrees * (pi / 180.0);}
constexpr double degrees(double angle) {return angle * (180.0 / pi);}
constexpr double stop_eps = 1e-4;
constexpr double heading_tolerance = 1e-9;
constexpr double default_seam = radians(12.0);
constexpr double nominal_d200_radius = 0.100;

double wrap(double angle) {return std::atan2(std::sin(angle), std::cos(angle));}

std::array<double, 2> pivot_velocity(const Twist & twist, const WheelConfig & wheel)
{
  return {twist.vx - twist.wz * wheel.y, twist.vy + twist.wz * wheel.x};
}

// std::nearbyint in the default rounding mode matches Python's ties-to-even round.
int32_t raw_round(double value) {return static_cast<int32_t>(std::nearbyint(value));}

bool fits(double heading, const SteeringRange & range)
{
  return range.low - heading_tolerance <= heading && heading <= range.high + heading_tolerance;
}

double outward(const WheelConfig & wheel, double angle)
{
  return wheel.x != 0.0 ? std::copysign(1.0, wheel.x) * (-wheel.offset * std::sin(angle)) : 0.0;
}
}  // namespace

// Command-side port of rover_core/swerve.py and rover_drive/controller.py.
Swerve::Swerve(const SwerveConfig & config)
: config_(config), asymmetric_(config.asymmetric || config.outward_only || config.radius >= nominal_d200_radius)
{
  for (size_t i = 0; i < config_.wheels.size(); ++i) {
    const auto & w = config_.wheels[i];
    zero_[i] = w.steer_zero;
    if (!asymmetric_) {
      limits_[i] = {-radians(w.steer_limit_deg), radians(w.steer_limit_deg)};
      continue;
    }
    if (!std::isfinite(w.x) || !std::isfinite(w.offset) || w.x == 0.0 || w.offset == 0.0 ||
      !(0.0 < w.steer_limit_deg && w.steer_limit_deg <= 180.0) ||
      !(0.0 <= w.steer_inward_limit_deg && w.steer_inward_limit_deg <= 180.0) ||
      (w.steer_sign != -1 && w.steer_sign != 1))
    {
      throw std::invalid_argument(std::string(wheel_names[i]) +
        ": asymmetric steering needs a pivot, signed offset and valid servo limits");
    }
    const double outer = std::floor(w.steer_limit_deg * 4096 / 360) * pos_to_rad;
    const double inner = std::floor(w.steer_inward_limit_deg * 4096 / 360) * pos_to_rad;
    limits_[i] = (w.x > 0) == (w.offset > 0) ?
      SteeringRange{-outer, inner} : SteeringRange{-inner, outer};
  }
}

double Swerve::angle(size_t i, int32_t raw) const
{
  return config_.wheels[i].steer_sign * (static_cast<double>(raw) - zero_[i]) * pos_to_rad;
}

double Swerve::max_speed() const {return config_.max_drive_raw * vel_to_rads * config_.radius;}

bool Swerve::outward_only() const
{
  return asymmetric_ && std::all_of(limits_.begin(), limits_.end(), [](auto range) {
    return range.low == 0.0 || range.high == 0.0;
  });
}

void Swerve::check_limits(const std::array<double, 4> & angles) const
{
  if (!asymmetric_) {
    return;
  }
  for (size_t i = 0; i < angles.size(); ++i) {
    const auto [low, high] = limits_[i];
    if (!(low <= angles[i] && angles[i] <= high)) {
      std::ostringstream message;
      message << std::fixed << std::setprecision(2) << wheel_names[i] << " steering " <<
        degrees(angles[i]) << " deg outside [" << degrees(low) << ", " << degrees(high) << ']';
      throw SteeringFeedbackError(message.str());
    }
  }
}

void Swerve::set_startup_positions(const BusState & state, bool align)
{
  holding_ = false;
  for (size_t i = 0; i < config_.wheels.size(); ++i) {
    const auto & w = config_.wheels[i];
    const auto raw = state[w.steer_id].position;
    const double turns = std::nearbyint((static_cast<double>(raw) - w.steer_zero) / 4096);
    zero_[i] = raw_round(w.steer_zero + 4096 * turns);
    last_steer_[i] = angle(i, raw);
  }
  if (!align) {
    check_limits(last_steer_);
  }
}

int32_t Swerve::steer_raw(size_t i, double angle) const
{
  if (asymmetric_) {
    angle = std::clamp(angle, limits_[i].low, limits_[i].high);
  }
  return raw_round(zero_[i] + config_.wheels[i].steer_sign * angle / pos_to_rad);
}

Setpoints Swerve::hold(const std::array<double, 4> & measured)
{
  if (!holding_) {
    last_steer_ = measured;
    holding_ = true;
  }
  Setpoints goals{};
  for (size_t i = 0; i < measured.size(); ++i) {
    const auto & w = config_.wheels[i];
    goals.steer[i] = {w.steer_id, steer_raw(i, last_steer_[i])};
    goals.drive[i] = {w.drive_id, 0};
  }
  return goals;
}

bool Swerve::reachable(const Twist & twist) const
{
  for (size_t i = 0; i < config_.wheels.size(); ++i) {
    const auto [x, y] = pivot_velocity(twist, config_.wheels[i]);
    if (std::hypot(x, y) >= stop_eps) {
      const double heading = std::atan2(y, x);
      if (!fits(heading, limits_[i]) && !fits(wrap(heading + pi), limits_[i])) {
        return false;
      }
    }
  }
  return true;
}

Twist Swerve::limit_twist(const Twist & twist) const
{
  if (reachable(twist)) {
    return twist;
  }
  const double speed = std::hypot(twist.vx, twist.vy);
  const Twist spin{0.0, 0.0, twist.wz};
  if (speed < stop_eps) {
    return reachable(spin) ? spin : Twist{};
  }
  const double heading = std::atan2(twist.vy, twist.vx);
  double best_offset = radians(75.0);
  std::optional<double> best_angle;
  const auto try_heading = [&](double candidate) {
      const double offset = std::abs(wrap(candidate - heading));
      if (offset <= best_offset && (!best_angle || offset < best_offset) &&
        reachable({std::cos(candidate), std::sin(candidate), 0.0}))
      {
        best_offset = offset;
        best_angle = candidate;
      }
    };
  try_heading(heading);
  for (const auto & range : limits_) {
    for (double end : {range.low, range.high}) {
      try_heading(end);
      try_heading(end + pi);
    }
  }
  if (!best_angle) {
    return reachable(spin) ? spin : Twist{};
  }
  const double v = speed * std::cos(best_offset);
  Twist limited{v * std::cos(*best_angle), v * std::sin(*best_angle), twist.wz};
  if (reachable(limited)) {
    return limited;
  }
  const auto fits_scale = [&](double scale) {
      return reachable({limited.vx, limited.vy, scale * twist.wz});
    };
  constexpr int steps = 24;
  double lo = 0.0, hi = 1.0;
  for (int i = steps - 1; i >= 0; --i) {
    const double scale = static_cast<double>(i) / steps;
    if (fits_scale(scale)) {
      lo = scale;
      break;
    }
    hi = scale;
  }
  for (int i = 0; i < 12; ++i) {
    const double mid = 0.5 * (lo + hi);
    if (fits_scale(mid)) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  limited.wz = lo * twist.wz;
  return limited;
}

Setpoints Swerve::step(const BusState & state, Twist twist, bool inverted, bool estop)
{
  std::array<double, 4> measured{};
  for (size_t i = 0; i < measured.size(); ++i) {
    measured[i] = angle(i, state[config_.wheels[i].steer_id].position);
  }
  if (estop) {
    check_limits(measured);
  }
  blocked_.clear();
  if (!twist.moving()) {
    return hold(measured);
  }
  if (asymmetric_) {
    twist = limit_twist(twist);
    if (!twist.moving()) {
      return hold(measured);
    }
  }
  // Only the chassis frame and the tyre contact sign depend on the face.
  if (inverted) {
    if (config_.flip_axis == "roll") {
      twist.vy = -twist.vy;
    } else if (config_.flip_axis == "pitch") {
      twist.vx = -twist.vx;
    } else {
      throw std::invalid_argument("unknown flip axis '" + config_.flip_axis + "'");
    }
    twist.wz = -twist.wz;
  }
  const double contact = inverted ? -1.0 : 1.0;
  const double seam = asymmetric_ ? 0.0 : default_seam;
  std::array<double, 4> angles{}, raw_speeds{};
  double peak = 0.0;
  for (size_t i = 0; i < measured.size(); ++i) {
    const auto & w = config_.wheels[i];
    const auto [ux, uy] = pivot_velocity(twist, w);
    const double speed = std::hypot(ux, uy);
    const double previous = last_steer_[i];
    double steer = previous, projected = 0.0;
    if (speed >= stop_eps) {
      const double heading = std::atan2(uy, ux);
      double best_cost = 0.0;
      bool found = false;
      for (auto [candidate, speed_along] : {std::pair{heading, speed},
        std::pair{wrap(heading + pi), -speed}})
      {
        if (!fits(candidate, limits_[i])) {
          const double limit = std::clamp(candidate, limits_[i].low, limits_[i].high);
          if (std::abs(wrap(candidate - limit)) > seam || std::abs(wrap(limit - previous)) > seam) {
            continue;
          }
          speed_along *= std::cos(wrap(candidate - limit));
          candidate = limit;
        }
        const double cost = std::abs(wrap(candidate - previous));
        if (!found || cost < best_cost - 1e-6 ||
          (std::abs(cost - best_cost) <= 1e-6 && outward(w, candidate) > outward(w, steer)))
        {
          found = true;
          best_cost = cost;
          steer = candidate;
          projected = speed_along;
        }
      }
      if (!found) {
        std::ostringstream message;
        message << wheel_names[i] << ": heading " << std::fixed << std::setprecision(3) <<
          heading << " rad outside steering limits";
        if (!asymmetric_) {
          throw std::invalid_argument(message.str());
        }
        blocked_ = message.str();
        return hold(measured);
      }
      if (speed < config_.hold_speed || std::abs(wrap(steer - previous)) < radians(config_.deadband_deg)) {
        steer = previous;
        projected = ux * std::cos(previous) + uy * std::sin(previous);
      }
    }
    angles[i] = steer;
    const double steer_rate = w.steer_sign * static_cast<double>(state[w.steer_id].velocity) * vel_to_rads;
    const double swing = -w.offset * (twist.wz + steer_rate);
    const double wheel_rate = contact * (projected + swing) / config_.radius;
    const double free_swing = contact * -w.offset * steer_rate / config_.radius;
    const double alignment = std::max(0.0, std::cos(steer - measured[i]));
    const double rate = (wheel_rate - free_swing) * alignment + free_swing;
    raw_speeds[i] = w.drive_sign * rate / vel_to_rads;
    peak = std::max(peak, std::abs(raw_speeds[i]));
  }
  holding_ = false;
  last_steer_ = angles;
  const double scale = peak > 0.0 ? std::min(1.0, config_.max_drive_raw / peak) : 1.0;
  Setpoints goals{};
  for (size_t i = 0; i < angles.size(); ++i) {
    const auto & w = config_.wheels[i];
    goals.steer[i] = {w.steer_id, steer_raw(i, angles[i])};
    goals.drive[i] = {w.drive_id, raw_round(raw_speeds[i] * scale)};
  }
  return goals;
}
}  // namespace rover_drive
