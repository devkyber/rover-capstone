#include "bus.hpp"
#include "swerve.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <sstream>

namespace rover_drive
{
namespace
{
constexpr double vel_unit = 0.229 / 60.0 * 4096;
constexpr double accel_unit = 214.577 / 3600.0 * 4096;
constexpr int model_drive = 1020;
constexpr int model_steer = 1040;

// Use the Python random.Random(1) integer seed and uniform/Gaussian transforms
// so equal simulation time steps produce the same encoder samples.
class EncoderNoise
{
public:
  EncoderNoise()
  {
    std::array<uint32_t, std::mt19937::state_size> state{};
    state[0] = 19650218u;
    for (size_t i = 1; i < state.size(); ++i) {
      const auto previous = state[i - 1];
      state[i] = 1812433253u * (previous ^ (previous >> 30)) + static_cast<uint32_t>(i);
    }
    size_t i = 1;
    const auto mix = [&](uint32_t multiplier) {
        const auto previous = state[i - 1];
        state[i] ^= (previous ^ (previous >> 30)) * multiplier;
      };
    const auto advance = [&]() {
        if (++i == state.size()) {
          state[0] = state.back();
          i = 1;
        }
      };
    for (size_t count = 0; count < state.size(); ++count) {
      mix(1664525u);
      state[i] += 1u;
      advance();
    }
    for (size_t count = 1; count < state.size(); ++count) {
      mix(1566083941u);
      state[i] -= static_cast<uint32_t>(i);
      advance();
    }
    state[0] = 0x80000000u;
    std::stringstream engine;
    for (uint32_t word : state) {
      engine << word << ' ';
    }
    engine << state.size();
    engine >> rng_;
  }

  double uniform()
  {
    const auto high = rng_() >> 5;
    const auto low = rng_() >> 6;
    return (high * 67108864.0 + low) / 9007199254740992.0;
  }

  double velocity_noise()
  {
    if (spare_) {
      const double sample = *spare_;
      spare_.reset();
      return sample * 0.3;
    }
    const double angle = uniform() * (2 * pi);
    const double radius = std::sqrt(-2.0 * std::log(1.0 - uniform()));
    spare_ = std::sin(angle) * radius;
    return std::cos(angle) * radius * 0.3;
  }

private:
  std::mt19937 rng_;
  std::optional<double> spare_;
};

struct Servo
{
  int model{}, mode{velocity_mode};
  bool torque{};
  int32_t goal_vel{}, profile_vel{}, profile_acc{};
  double goal_pos{2048.0}, pos{2048.0}, vel{}, current{};

  void step(double dt)
  {
    constexpr double tau = 0.04;
    constexpr double accel_max = 60000.0;
    const double previous = vel;
    if (!torque) {
      vel *= std::max(0.0, 1.0 - dt / 0.2);
    } else if (mode == velocity_mode) {
      const double target = goal_vel * vel_unit;
      const double dv = (target - vel) * std::min(1.0, dt / tau);
      vel += std::clamp(dv, -accel_max * dt, accel_max * dt);
    } else {
      const double vmax = (profile_vel ? profile_vel : 1000) * vel_unit;
      const double amax = (profile_acc ? profile_acc : 1000) * accel_unit;
      const double err = goal_pos - pos;
      const double stop = std::copysign(std::sqrt(2.0 * amax * std::abs(err)), err);
      const double target = std::max(-vmax, std::min(vmax, stop));
      vel += std::max(-amax * dt, std::min(amax * dt, target - vel));
      const double travel = vel * dt;
      const bool reached = travel * err > 0.0 && std::abs(travel) >= std::abs(err);
      if (reached || (std::abs(err) < 0.5 && std::abs(vel) < amax * dt)) {
        vel = 0.0;
        pos = goal_pos;
      }
    }
    pos += vel * dt;
    const double accel = (vel - previous) / std::max(dt, 1e-4);
    current = 8.0 * vel / vel_unit / 100.0 + accel / 20000.0;
  }
};

class SimBus final : public Bus
{
public:
  SimBus(const MotorIds & drive_ids, const MotorIds & steer_ids, std::function<double()> monotonic)
  : monotonic_(std::move(monotonic))
  {
    for (int id : drive_ids) {
      servos_[id].model = model_drive;
    }
    for (int id : steer_ids) {
      auto & servo = servos_[id];
      servo.model = model_steer;
      servo.mode = extended_position_mode;
      servo.goal_pos = servo.pos = 2048.0 + (-20.0 + 40.0 * noise_.uniform());
    }
    last_at_ = monotonic_();
  }

  void close() override {}

  std::optional<int> ping(int id) override
  {
    const auto model = servos_[id].model;
    return model ? std::optional<int>{model} : std::nullopt;
  }

  int read1(int id, int address) override
  {
    const auto & servo = servos_[id];
    switch (address) {
      case operating_mode: return servo.mode;
      case torque_enable: return servo.torque;
      default: return 0;
    }
  }

  void write1(int id, int address, int value) override
  {
    auto & servo = servos_[id];
    switch (address) {
      case operating_mode: servo.mode = value; break;
      case torque_enable: servo.torque = value != 0; break;
    }
  }

  void write4(int id, int address, int32_t value) override
  {
    auto & servo = servos_[id];
    switch (address) {
      case goal_velocity: servo.goal_vel = value; break;
      case goal_position: servo.goal_pos = value; break;
      case profile_velocity: servo.profile_vel = value; break;
      case profile_accel: servo.profile_acc = value; break;
    }
  }

  void setup_reader(const MotorIds & ids) override {ids_ = ids;}

  std::optional<BusState> read_state() override
  {
    const double now = monotonic_();
    const double dt = std::clamp(now - last_at_, 0.0, 0.1);
    last_at_ = now;
    for (auto & servo : servos_) {
      if (servo.model) {
        servo.step(dt);
      }
    }
    BusState state{};
    for (int id : ids_) {
      const auto & servo = servos_[id];
      state[id] = {static_cast<int>(std::nearbyint(servo.current)),
        static_cast<int32_t>(std::nearbyint(servo.vel / vel_unit + noise_.velocity_noise())),
        static_cast<int32_t>(std::nearbyint(servo.pos))};
    }
    return state;
  }

  bool sync_write4(int address, const Goals & goals) override
  {
    for (const auto & [id, value] : goals) {
      write4(id, address, value);
    }
    return true;
  }

private:
  std::function<double()> monotonic_;
  EncoderNoise noise_;
  std::array<Servo, max_motor_id + 1> servos_{};
  MotorIds ids_;
  double last_at_{};
};
}  // namespace

std::unique_ptr<Bus> make_sim_bus(const MotorIds & drive_ids, const MotorIds & steer_ids,
  std::function<double()> monotonic)
{
  return std::make_unique<SimBus>(drive_ids, steer_ids, std::move(monotonic));
}
}  // namespace rover_drive
