#pragma once

#include "bus.hpp"

#include <array>
#include <string>

namespace rover_drive
{
constexpr double pi = 3.14159265358979323846;
constexpr double pos_to_rad = 2 * pi / 4096;
constexpr double vel_to_rads = 0.229 * 2 * pi / 60;
constexpr std::array<const char *, 4> wheel_names{"FL", "FR", "RL", "RR"};

struct Twist
{
  double vx{}, vy{}, wz{};

  bool moving() const {return vx != 0.0 || vy != 0.0 || wz != 0.0;}
};

struct WheelConfig
{
  int drive_id{}, steer_id{};
  double x{}, y{};
  int drive_sign{1}, steer_sign{1}, steer_zero{2048};
  double steer_limit_deg{90.0}, offset{}, steer_inward_limit_deg{};
};

struct SwerveConfig
{
  std::array<WheelConfig, 4> wheels;
  std::string flip_axis{"roll"};
  double radius{0.100};
  int max_drive_raw{70};
  double hold_speed{}, deadband_deg{};
  bool outward_only{}, asymmetric{};
};

class SteeringFeedbackError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

struct Setpoints
{
  Goals steer;
  Goals drive;
};

struct SteeringRange
{
  double low, high;
};

class Swerve
{
public:
  explicit Swerve(const SwerveConfig & config);
  void set_startup_positions(const BusState & state, bool align);
  Setpoints step(const BusState & state, Twist twist, bool inverted, bool estop);
  double angle(size_t wheel, int32_t raw) const;
  double max_speed() const;
  bool outward_only() const;
  const std::string & blocked() const {return blocked_;}
  void clear_blocked() {blocked_.clear();}
  int32_t zero(size_t wheel) const {return zero_[wheel];}
  const auto & limits() const {return limits_;}

private:
  void check_limits(const std::array<double, 4> & angles) const;
  int32_t steer_raw(size_t wheel, double angle) const;
  Setpoints hold(const std::array<double, 4> & measured);
  bool reachable(const Twist & twist) const;
  Twist limit_twist(const Twist & twist) const;

  SwerveConfig config_;
  bool asymmetric_;
  std::array<SteeringRange, 4> limits_{};
  std::array<int32_t, 4> zero_{};
  std::array<double, 4> last_steer_{};
  bool holding_{false};
  std::string blocked_;
};
}  // namespace rover_drive
