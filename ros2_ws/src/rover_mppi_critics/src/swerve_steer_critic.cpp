// Swerve-aware MPPI critic.
//
// Nav2's Omni motion model treats the rover as a point that can change
// (vx, vy, wz) instantly. A swerve wheel cannot: every change in the
// direction of a wheel's velocity is a steering-servo move, and noisy
// samples that differ little in cost still differ a lot in wheel angle.
// On 2026-12-09 the rover's wheels turned 1821 deg per metre driven.
//
// For every sampled trajectory and wheel i at (x_i, y_i):
//     u = vx - wz * y_i,   v = vy + wz * x_i      (velocity of the steering axis)
//     a_t = the angle the drive would command (rover_core/swerve.py): of the
//           heading h and h + 180 deg (wheel spinning backward), the one inside
//           the servo interval closest to a_{t-1}; a heading up to `seam` past a limit is
//           held at the limit. So crossing the +-90 deg seam costs the real
//           ~180 deg swing, not the 2 deg a folded angle would suggest.
// cost += weight * sum_t s_t * |a_t - a_{t-1}|^power,  s_t = min(1, speed / ref_speed)
// The first step is compared with the current command (state.speed), so a
// trajectory that keeps the wheels where they are now is preferred. Slow
// wheel speeds count less: at a standstill the drive holds the angle anyway
// (rover_core/swerve.py steer_hold_speed).
#include <cmath>
#include <string>
#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_mppi_controller/models/state.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "steering_heading.hpp"

namespace mppi::critics
{

class SwerveSteerCritic : public CriticFunction
{
public:
  void initialize() override
  {
    auto getParam = parameters_handler_->getParamGetter(name_);
    getParam(power_, "cost_power", 1);
    getParam(weight_, "cost_weight", 2.0f);
    getParam(ref_speed_, "reference_speed", 0.05f);
    // Humble retains a reference to each dynamic parameter for later updates.
    getParam(seam_deg_, "seam_deg", 12.0);
    getParam(wheel_x_, "wheel_x", std::vector<double>{0.13975, 0.13975, -0.13975, -0.13975});
    getParam(wheel_y_, "wheel_y", std::vector<double>{0.121, -0.121, 0.121, -0.121});
    getParam(steer_min_, "steer_min", std::vector<double>{});
    getParam(steer_max_, "steer_max", std::vector<double>{});
    getParam(infeasible_weight_, "infeasible_weight", 0.0f);
    if (wheel_x_.size() != wheel_y_.size()) {
      RCLCPP_ERROR(logger_, "SwerveSteerCritic: configure matching wheel_x and wheel_y arrays");
    }
    RCLCPP_INFO(logger_, "SwerveSteerCritic: %zu wheels, weight %.2f", wheel_x_.size(), weight_);
  }

  void score(CriticData & data) override
  {
    // Axis arrays can arrive in separate parameter updates.
    if (!enabled_ || wheel_x_.size() != wheel_y_.size() || ref_speed_ <= 0.0f) {
      return;
    }
    const bool calibrated = !steer_min_.empty() || !steer_max_.empty();
    if (calibrated &&
      (steer_min_.size() != wheel_x_.size() || steer_max_.size() != wheel_x_.size())) {
      return;
    }
    const float seam = static_cast<float>(seam_deg_) * rover_mppi::pi / 180.0f;
    const auto & vx = data.state.vx;
    const auto & vy = data.state.vy;
    const auto & wz = data.state.wz;
    const size_t batch = vx.shape(0), steps = vx.shape(1);
    const float vx0 = data.state.speed.linear.x, vy0 = data.state.speed.linear.y;
    const float wz0 = data.state.speed.angular.z;
    for (size_t w = 0; w < wheel_x_.size(); ++w) {
      const float x = wheel_x_[w], y = wheel_y_[w];
      const float lo = calibrated ? steer_min_[w] : -rover_mppi::pi / 2.0f;
      const float hi = calibrated ? steer_max_[w] : rover_mppi::pi / 2.0f;
      if (lo > hi) {
        continue;
      }
      float a0 = 0.0f;
      const float s0 = steer(vx0 - wz0 * y, vy0 + wz0 * x, 0.0f, true, seam, lo, hi, a0);
      for (size_t b = 0; b < batch; ++b) {
        float a_prev = a0, s_prev = s0, c = 0.0f;
        size_t infeasible = 0;
        bool have = s0 > 0.0f;
        for (size_t t = 0; t < steps; ++t) {
          float a;
          const float s = steer(vx(b, t) - wz(b, t) * y, vy(b, t) + wz(b, t) * x,
            a_prev, have, seam, lo, hi, a);
          if (s < 0.0f) {
            ++infeasible;
          }
          if (s > 0.0f) {
            if (have) {
              const float d = std::fabs(a - a_prev);
              c += std::min(s, std::max(s_prev, 0.2f)) *
                (power_ == 1 ? d : std::pow(d, static_cast<float>(power_)));
            }
            a_prev = a;
            s_prev = s;
            have = true;
          }
        }
        data.costs(b) += (weight_ * c + infeasible_weight_ * infeasible) / static_cast<float>(steps);
      }
    }
  }

private:
  // Angle the drive would command for wheel velocity (u, v) after `last`;
  // -1 means neither rolling direction can reach this step. A stopped wheel
  // holds its last command, just as on the drive.
  float steer(float u, float v, float last, bool have_last, float seam,
    float lo, float hi, float & a) const
  {
    const float sp = std::hypot(u, v);
    a = last;
    if (sp < 1e-3f) {
      return 0.0f;
    }
    if (!rover_mppi::steering_heading(std::atan2(v, u), lo, hi, last, have_last, seam, a)) {
      return -1.0f;
    }
    return std::min(1.0f, sp / ref_speed_);
  }

  int power_{1};
  float weight_{2.0f};
  float ref_speed_{0.05f};
  double seam_deg_{12.0};
  float infeasible_weight_{0.0f};
  std::vector<double> wheel_x_, wheel_y_, steer_min_, steer_max_;
};

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::SwerveSteerCritic, mppi::critics::CriticFunction)
