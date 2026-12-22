#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace rover_drive
{
// X-series Protocol 2.0 control table, as used by rover_drive/bus.py.
constexpr int operating_mode = 11;
constexpr int torque_enable = 64;
constexpr int hardware_error = 70;
constexpr int goal_velocity = 104;
constexpr int profile_accel = 108;
constexpr int profile_velocity = 112;
constexpr int goal_position = 116;
constexpr int present_current = 126;
constexpr int feedback_length = 10;
constexpr int velocity_mode = 1;
constexpr int extended_position_mode = 4;
constexpr int max_motor_id = 252;

using MotorIds = std::vector<int>;
using Goals = std::array<std::pair<int, int32_t>, 4>;

struct Feedback
{
  int current{};
  int32_t velocity{};
  int32_t position{};
};
using BusState = std::array<Feedback, max_motor_id + 1>;

class BusError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class Bus
{
public:
  virtual ~Bus() = default;
  virtual void close() = 0;
  virtual std::optional<int> ping(int id) = 0;
  virtual int read1(int id, int address) = 0;
  virtual void write1(int id, int address, int value) = 0;
  virtual void write4(int id, int address, int32_t value) = 0;
  virtual void setup_reader(const MotorIds & ids) = 0;
  virtual std::optional<BusState> read_state() = 0;
  virtual bool sync_write4(int address, const Goals & goals) = 0;

  void torque(const MotorIds & ids, bool on)
  {
    for (int id : ids) {
      write1(id, torque_enable, on);
    }
  }
};

std::unique_ptr<Bus> make_dxl_bus(const std::string & port, int baud);
std::unique_ptr<Bus> make_sim_bus(const MotorIds & drive_ids, const MotorIds & steer_ids,
  std::function<double()> monotonic);
}  // namespace rover_drive
