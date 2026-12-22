#pragma once

#include "swerve.hpp"

#include <functional>
#include <map>

namespace rover_drive
{
struct DriveConfig
{
  SwerveConfig swerve;
  std::string port{"/dev/u2d2"};
  int baud{4500000};
  double rate_hz{50.0}, current_lsb{1.34e-3};
  int steer_profile_velocity{150}, steer_profile_accel{40};
  bool align_on_startup{};
  double teleop_priority_s{1.0}, nav_timeout_s{0.35}, teleop_timeout_s{0.5};
  double critical_cell_v{3.3}, critical_hold_s{5.0}, clear_cell_v{3.5}, clear_s{10.0};
};

enum class Source {none, nav, teleop, nav_timeout, teleop_timeout, battery_critical, invalid_command};
const char * source_name(Source source);

enum class Level {info, warning, error};

struct WheelReading
{
  double steer, steer_rate, wheel_rate;
  float drive_current, steer_current;
};
using WheelReadings = std::array<WheelReading, 4>;

struct WheelWrite
{
  int64_t stamp_ns;
  Source source;
  bool request_moving, moving, steering_blocked;
};

// Diagnostic only. Servo counts can reset on a reboot or mode change and
// have no absolute spoke index. The stamps bound the whole sync read.
struct DriveEncoders
{
  int64_t start_ns, end_ns;
  uint64_t input_generation;
  struct Sample {int id, sign; int32_t raw;};
  std::array<Sample, 4> wheels;
};

struct DriveStatus
{
  bool ready, estop, battery_critical;
  std::string error, last_bus_error;
  Source source;
  std::optional<WheelWrite> wheel_write;
  int bus_failures;
  std::optional<double> cmd_age;
  bool inverted;
  const char * flip_source;
  const char * flip_state;
  double max_speed, wheel_radius;
  bool steer_outward_only;
  std::array<SteeringRange, 4> steer_limits_deg;
  bool steering_aligning;
  std::string steering_blocked, steering_limit;
  double track_m, wheelbase_m;
  std::map<int, int> models;
  std::optional<std::array<double, 4>> steer_deg;
  std::optional<std::array<double, 4>> steer_command_deg;
  std::optional<DriveEncoders> drive_encoders;
};

class Drive
{
public:
  using BusFactory = std::function<std::unique_ptr<Bus>(const MotorIds &, const MotorIds &)>;
  using Log = std::function<void(Level, const std::string &)>;

  Drive(DriveConfig config, BusFactory make_bus, std::function<double()> monotonic,
    std::function<int64_t()> stamp, Log log);
  ~Drive();
  Drive(const Drive &) = delete;
  Drive & operator=(const Drive &) = delete;

  bool inputs_open() const {return ready_ && !estop_;}
  uint64_t input_generation() const {return input_generation_;}
  void command(Source source, const Twist & twist, uint64_t generation);
  void set_estop(bool on);
  void set_flip(bool inverted, uint8_t state, std::optional<int64_t> confirmed_ns);
  void set_manual_inverted(bool inverted, int64_t confirmed_ns);
  void update_battery(std::optional<double> cell_v, bool fresh);
  std::optional<WheelReadings> cycle();
  DriveStatus status();
  double max_speed() const {return swerve_.max_speed();}

private:
  void drop_nav_for_battery();
  void clear_command();
  void close_inputs();
  bool current_inverted();
  bool bring_up();
  void mark_ready();
  void alignment_cycle();
  bool write_zero_velocity(Bus & bus) const;
  void release();
  void handle_bus_error(const BusError & error);
  WheelReadings wheel_readings(const BusState & state) const;
  void record_steering_goals(const Goals & goals);

  DriveConfig config_;
  Swerve swerve_;
  BusFactory make_bus_;
  std::function<double()> monotonic_;
  std::function<int64_t()> stamp_;
  Log log_;
  MotorIds drive_ids_, steer_ids_, all_ids_;
  std::unique_ptr<Bus> bus_;
  bool ready_{}, estop_{}, battery_critical_{}, inverted_{};
  std::optional<int64_t> face_stamp_ns_;
  bool steering_inhibited_{}, request_moving_{};
  const char * flip_source_{"manual"};
  const char * flip_state_{"UPRIGHT"};
  std::optional<double> command_stamp_, teleop_stamp_, alignment_deadline_;
  std::optional<double> low_since_, high_since_, last_battery_at_;
  double next_try_{};
  double last_retry_warning_{-1e9}, last_not_ready_warning_{-1e9};
  int bus_failures_{}, align_timeouts_{};
  uint64_t input_generation_{};
  Source source_{Source::none};
  Twist twist_;
  std::string error_{"starting"}, last_bus_error_;
  std::map<int, int> models_;
  std::optional<WheelWrite> last_write_;
  std::optional<WheelReadings> present_;
  std::optional<DriveEncoders> drive_encoders_;
  std::optional<std::array<double, 4>> steer_command_deg_;
};
}  // namespace rover_drive
