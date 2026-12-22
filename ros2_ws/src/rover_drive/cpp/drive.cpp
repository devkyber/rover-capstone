#include "drive.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

namespace rover_drive
{
namespace
{
constexpr double retry_s = 2.0;
constexpr int max_bus_failures = 3;
constexpr double alignment_timeout_s = 4.0;
constexpr int alignment_counts = 8;
constexpr int alignment_max_speed_raw = 2;
constexpr int alignment_attempts = 3;
constexpr double max_battery_gap_s = 1.0;

double rounded(double value, int decimals)
{
  // Fixed decimal conversion rounds the actual binary value, as Python does.
  char buffer[384];
  const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value, std::chars_format::fixed, decimals);
  if (result.ec == std::errc{}) {
    std::from_chars(buffer, result.ptr, value, std::chars_format::fixed);
  }
  return value;
}

Goals zero_velocity(const MotorIds & drive_ids)
{
  Goals goals{};
  for (size_t i = 0; i < goals.size(); ++i) {
    goals[i] = {drive_ids[i], 0};
  }
  return goals;
}

std::string volts(double value)
{
  std::ostringstream message;
  message << std::fixed << std::setprecision(2) << value;
  return message.str();
}
}  // namespace

const char * source_name(Source source)
{
  switch (source) {
    case Source::nav: return "nav";
    case Source::teleop: return "teleop";
    case Source::nav_timeout: return "nav_timeout";
    case Source::teleop_timeout: return "teleop_timeout";
    case Source::battery_critical: return "battery_critical";
    case Source::invalid_command: return "invalid_command";
    case Source::none: return "";
  }
  return "";
}

Drive::Drive(DriveConfig config, BusFactory make_bus, std::function<double()> monotonic,
  std::function<int64_t()> stamp, Log log)
: config_(std::move(config)), swerve_(config_.swerve), make_bus_(std::move(make_bus)),
  monotonic_(std::move(monotonic)), stamp_(std::move(stamp)), log_(std::move(log))
{
  for (const auto & [name, value] : {std::pair{"nav_timeout_s", config_.nav_timeout_s},
    std::pair{"teleop_timeout_s", config_.teleop_timeout_s}})
  {
    if (!(value > 0.0 && std::isfinite(value))) {
      throw std::invalid_argument(std::string(name) + " must be positive and finite");
    }
  }
  if (!(0.0 < config_.critical_cell_v && config_.critical_cell_v < config_.clear_cell_v)) {
    throw std::invalid_argument("battery cut-off needs 0 < critical_cell_v < clear_cell_v");
  }
  for (const auto & wheel : config_.swerve.wheels) {
    if (wheel.drive_id < 0 || wheel.drive_id > max_motor_id ||
      wheel.steer_id < 0 || wheel.steer_id > max_motor_id)
    {
      throw std::invalid_argument("DYNAMIXEL motor ID outside the Protocol 2.0 range");
    }
    drive_ids_.push_back(wheel.drive_id);
    steer_ids_.push_back(wheel.steer_id);
  }
  all_ids_ = drive_ids_;
  all_ids_.insert(all_ids_.end(), steer_ids_.begin(), steer_ids_.end());
}

Drive::~Drive() {release();}

void Drive::clear_command()
{
  twist_ = {};
  command_stamp_.reset();
  swerve_.clear_blocked();
}

void Drive::close_inputs()
{
  drive_encoders_.reset();
  ++input_generation_;
  clear_command();
  source_ = Source::none;
  teleop_stamp_.reset();
}

void Drive::command(Source source, const Twist & twist, uint64_t generation)
{
  if (generation != input_generation_ || !inputs_open()) {
    return;
  }
  const double now = monotonic_();
  if (source == Source::teleop) {
    teleop_stamp_ = now;
  } else if (teleop_stamp_ && now - *teleop_stamp_ < config_.teleop_priority_s) {
    return;
  } else if (battery_critical_) {
    drop_nav_for_battery();
    return;
  }
  if (!std::isfinite(twist.vx) || !std::isfinite(twist.vy) || !std::isfinite(twist.wz)) {
    clear_command();
    source_ = Source::invalid_command;
    return;
  }
  twist_ = twist;
  command_stamp_ = now;
  request_moving_ = twist.moving();
  source_ = source;
}

void Drive::set_estop(bool on)
{
  if (on == estop_) {
    return;
  }
  estop_ = on;
  if (on) {
    close_inputs();
  } else {
    next_try_ = 0.0;
    align_timeouts_ = 0;
  }
}

void Drive::set_flip(bool inverted, uint8_t state, std::optional<int64_t> confirmed_ns)
{
  constexpr std::array<const char *, 4> names{"UPRIGHT", "INVERTED", "ON_SIDE", "TRANSITION"};
  // Compare source evidence, not callback arrival or the current report state.
  // A retained confirmation may first arrive on a slope after a dropout.
  if (confirmed_ns && (!face_stamp_ns_ || *confirmed_ns > *face_stamp_ns_)) {
    inverted_ = inverted;
    face_stamp_ns_ = confirmed_ns;
    flip_source_ = "estimation";
  }
  flip_state_ = names[std::min<size_t>(state, names.size() - 1)];
}

void Drive::set_manual_inverted(bool inverted, int64_t confirmed_ns)
{
  // Manual wins ties, so cross-topic delivery order cannot change the result.
  if (face_stamp_ns_ && confirmed_ns < *face_stamp_ns_) {
    return;
  }
  inverted_ = inverted;
  face_stamp_ns_ = confirmed_ns;
  flip_source_ = "manual";
  flip_state_ = inverted ? "INVERTED" : "UPRIGHT";
}

bool Drive::current_inverted()
{
  return inverted_;
}

void Drive::drop_nav_for_battery()
{
  if (source_ == Source::nav) {
    clear_command();
    source_ = Source::battery_critical;
  }
}

// rover_drive/battery_guard.py. A stale, bad or absent reading leaves the latch in place.
void Drive::update_battery(std::optional<double> cell_v, bool fresh)
{
  const double now = monotonic_();
  if (!fresh || !cell_v || !(2.0 < *cell_v && *cell_v < 4.5)) {
    low_since_.reset();
    high_since_.reset();
    return;
  }
  if (last_battery_at_ && now - *last_battery_at_ > max_battery_gap_s) {
    low_since_.reset();
    high_since_.reset();
  }
  last_battery_at_ = now;
  if (!battery_critical_) {
    if (*cell_v >= config_.critical_cell_v) {
      low_since_.reset();
    } else if (!low_since_) {
      low_since_ = now;
    }
    if (low_since_ && now - *low_since_ >= config_.critical_hold_s) {
      battery_critical_ = true;
      high_since_.reset();
      drop_nav_for_battery();
      log_(Level::error, "battery critical (" + volts(*cell_v) + " V per cell): autonomy stopped, teleop only");
    }
    return;
  }
  if (*cell_v < config_.clear_cell_v) {
    high_since_.reset();
  } else if (!high_since_) {
    high_since_ = now;
  }
  if (high_since_ && now - *high_since_ >= config_.clear_s) {
    battery_critical_ = false;
    low_since_.reset();
    log_(Level::info, "battery cleared (" + volts(*cell_v) + " V per cell)");
  }
}

bool Drive::bring_up()
{
  steering_inhibited_ = false;
  try {
    bus_ = make_bus_(drive_ids_, steer_ids_);
    models_.clear();
    for (int id : all_ids_) {
      const auto model = bus_->ping(id);
      if (!model) {
        throw BusError("no reply from ID " + std::to_string(id));
      }
      models_[id] = *model;
    }
    for (int id : all_ids_) {
      const int error = bus_->read1(id, hardware_error);
      if (error) {
        std::ostringstream message;
        message << "ID " << id << " hardware error 0x" << std::hex << std::setfill('0') <<
          std::setw(2) << error << " (reboot the servo to clear)";
        log_(Level::warning, message.str());
      }
    }
    bus_->torque(all_ids_, false);
    for (int id : drive_ids_) {
      bus_->write1(id, operating_mode, velocity_mode);
      bus_->write4(id, goal_velocity, 0);
    }
    for (int id : steer_ids_) {
      bus_->write1(id, operating_mode, extended_position_mode);
      bus_->write4(id, profile_accel, config_.steer_profile_accel);
      bus_->write4(id, profile_velocity, config_.steer_profile_velocity);
    }
    for (int id : drive_ids_) {
      if (bus_->read1(id, operating_mode) != velocity_mode) {
        throw BusError("ID " + std::to_string(id) + ": velocity mode did not stick");
      }
    }
    for (int id : steer_ids_) {
      if (bus_->read1(id, operating_mode) != extended_position_mode) {
        throw BusError("ID " + std::to_string(id) + ": extended position mode did not stick");
      }
    }
    bus_->setup_reader(all_ids_);
    const auto state = bus_->read_state();
    if (!state) {
      throw BusError("first sync read failed");
    }
    swerve_.set_startup_positions(*state, config_.align_on_startup);
    Goals hold{};
    for (size_t i = 0; i < hold.size(); ++i) {
      hold[i] = {steer_ids_[i], (*state)[steer_ids_[i]].position};
    }
    if (!bus_->sync_write4(goal_position, hold)) {
      throw BusError("startup steering hold write failed");
    }
    record_steering_goals(hold);
    if (config_.align_on_startup) {
      bus_->torque(steer_ids_, true);
      // Enabling torque may replace a servo's goal. Acknowledge each neutral write.
      for (size_t i = 0; i < steer_ids_.size(); ++i) {
        bus_->write4(steer_ids_[i], goal_position, swerve_.zero(i));
        (*steer_command_deg_)[i] = 0.0;
      }
      error_.clear();
      alignment_deadline_ = monotonic_() + alignment_timeout_s;
      log_(Level::info, "aligning steering before enabling propulsion");
      return true;
    }
    bus_->torque(all_ids_, true);
  } catch (const SteeringFeedbackError & error) {
    steering_inhibited_ = true;
    error_ = error.what();
    release();
    return false;
  } catch (const BusError & error) {
    last_bus_error_ = error_ = error.what();
    release();
    return false;
  }
  mark_ready();
  return true;
}

void Drive::mark_ready()
{
  std::string message = "bus ready on " + config_.port + "; model numbers ";
  const char * separator = "";
  for (const auto & [id, model] : models_) {
    message += separator + std::to_string(id) + ":" + std::to_string(model);
    separator = ", ";
  }
  log_(Level::info, message);
  error_.clear();
  bus_failures_ = 0;
  alignment_deadline_.reset();
  ready_ = true;
}

void Drive::alignment_cycle()
{
  const bool timed_out = monotonic_() >= *alignment_deadline_;
  try {
    if (estop_) {
      throw SteeringFeedbackError("E-STOP during steering alignment");
    }
    const auto state = bus_->read_state();
    if (!state) {
      throw BusError("steering alignment feedback lost");
    }
    bool centered = true;
    for (size_t i = 0; i < steer_ids_.size(); ++i) {
      const auto & feedback = (*state)[steer_ids_[i]];
      centered = centered && std::abs(static_cast<int64_t>(feedback.position) - swerve_.zero(i)) <= alignment_counts &&
        std::abs(static_cast<int64_t>(feedback.velocity)) <= alignment_max_speed_raw;
    }
    if (centered) {
      bus_->torque(drive_ids_, true);
      align_timeouts_ = 0;
      mark_ready();
    } else if (timed_out) {
      throw SteeringFeedbackError("Steering alignment timed out");
    }
  } catch (const SteeringFeedbackError & error) {
    steering_inhibited_ = true;
    error_ = error.what();
    release();
    align_timeouts_ += timed_out;
    const bool give_up = align_timeouts_ >= alignment_attempts;
    next_try_ = give_up ? std::numeric_limits<double>::infinity() : monotonic_() + retry_s;
    if (timed_out && !give_up) {
      error_ += " (retry " + std::to_string(align_timeouts_) + "/" +
        std::to_string(alignment_attempts - 1) + ")";
    }
  } catch (const BusError & error) {
    last_bus_error_ = error_ = error.what();
    release();
    next_try_ = monotonic_() + retry_s;
  }
}

bool Drive::write_zero_velocity(Bus & bus) const
{
  try {
    return bus.sync_write4(goal_velocity, zero_velocity(drive_ids_));
  } catch (const BusError &) {
    return false;
  }
}

void Drive::release()
{
  ready_ = false;
  alignment_deadline_.reset();
  close_inputs();
  present_.reset();
  if (!bus_) {
    return;
  }
  auto bus = std::move(bus_);
  std::string failed;
  const auto record_failure = [&](const std::string & failure) {
      if (!failed.empty()) {
        failed += ", ";
      }
      failed += failure;
    };
  if (!write_zero_velocity(*bus)) {
    record_failure("zero velocity");
  }
  for (int id : all_ids_) {
    try {
      bus->write1(id, torque_enable, 0);
    } catch (const BusError &) {
      record_failure("torque off ID " + std::to_string(id));
    }
  }
  try {
    bus->close();
  } catch (const BusError &) {
    record_failure("close");
  }
  if (!failed.empty()) {
    steering_inhibited_ = false;
    last_bus_error_ = error_ = (error_.empty() ? "" : error_ + " / ") + failed;
    log_(Level::error, "bus release incomplete: " + failed);
  }
}

void Drive::handle_bus_error(const BusError & error)
{
  last_bus_error_ = error.what();
  ++bus_failures_;
  if (bus_failures_ < max_bus_failures && !estop_) {
    if (write_zero_velocity(*bus_)) {
      const double now = monotonic_();
      if (now - last_retry_warning_ >= 1.0) {
        log_(Level::warning, "motor bus retry: " + last_bus_error_);
        last_retry_warning_ = now;
      }
      return;
    }
    last_bus_error_ += " / zero velocity write failed";
  }
  error_ = last_bus_error_;
  log_(Level::error, "drive disconnected: " + error_);
  release();
  next_try_ = monotonic_() + retry_s;
}

std::optional<WheelReadings> Drive::cycle()
{
  drive_encoders_.reset();
  if (alignment_deadline_) {
    alignment_cycle();
    return std::nullopt;
  }
  const double now = monotonic_();
  if (!ready_) {
    if (!estop_ && next_try_ <= now) {
      next_try_ = now + retry_s;
      if (!bring_up() && now - last_not_ready_warning_ >= 10.0) {
        log_(Level::warning, "drive not ready: " + error_);
        last_not_ready_warning_ = now;
      }
    }
    return std::nullopt;
  }
  const bool teleop = source_ == Source::teleop;
  if ((teleop || source_ == Source::nav) &&
    (!command_stamp_ || now - *command_stamp_ >= (teleop ? config_.teleop_timeout_s : config_.nav_timeout_s)))
  {
    clear_command();
    source_ = teleop ? Source::teleop_timeout : Source::nav_timeout;
  }
  try {
    const auto read_start = stamp_();
    const auto state = bus_->read_state();
    if (!state) {
      throw BusError("sync read failed");
    }
    const auto read_end = stamp_();
    const auto goals = swerve_.step(*state, twist_, current_inverted(), estop_);
    if (!bus_->sync_write4(goal_position, goals.steer)) {
      throw BusError("steering goal write failed");
    }
    record_steering_goals(goals.steer);
    if (!bus_->sync_write4(goal_velocity, goals.drive)) {
      throw BusError("wheel velocity write failed");
    }
    const bool moving = std::any_of(goals.drive.begin(), goals.drive.end(), [](const auto & goal) {
      return goal.second != 0;
    });
    last_write_ = {stamp_(), source_, (source_ == Source::nav || source_ == Source::teleop) &&
      request_moving_, moving, !swerve_.blocked().empty()};
    bus_failures_ = 0;
    present_ = wheel_readings(*state);
    if (read_start > 0 && read_start <= read_end && read_end <= last_write_->stamp_ns) {
      DriveEncoders sample{read_start, read_end, input_generation_, {}};
      for (size_t i = 0; i < sample.wheels.size(); ++i) {
        const auto & w = config_.swerve.wheels[i];
        sample.wheels[i] = {w.drive_id, w.drive_sign, (*state)[w.drive_id].position};
      }
      drive_encoders_ = sample;
    }
    return present_;
  } catch (const SteeringFeedbackError & error) {
    steering_inhibited_ = true;
    error_ = error.what();
    release();
    next_try_ = monotonic_() + retry_s;
  } catch (const BusError & error) {
    handle_bus_error(error);
  }
  return std::nullopt;
}

WheelReadings Drive::wheel_readings(const BusState & state) const
{
  WheelReadings wheels{};
  for (size_t i = 0; i < wheels.size(); ++i) {
    const auto & w = config_.swerve.wheels[i];
    const auto & steer = state[w.steer_id];
    const auto & drive = state[w.drive_id];
    wheels[i] = {swerve_.angle(i, steer.position), w.steer_sign * static_cast<double>(steer.velocity) * vel_to_rads,
      w.drive_sign * static_cast<double>(drive.velocity) * vel_to_rads,
      static_cast<float>(drive.current * config_.current_lsb), static_cast<float>(steer.current * config_.current_lsb)};
  }
  return wheels;
}

void Drive::record_steering_goals(const Goals & goals)
{
  steer_command_deg_.emplace();
  for (size_t i = 0; i < goals.size(); ++i) {
    (*steer_command_deg_)[i] = rounded(swerve_.angle(i, goals[i].second) * (180.0 / pi), 1);
  }
}

DriveStatus Drive::status()
{
  const auto & wheels = config_.swerve.wheels;
  const auto [left, right] = std::minmax_element(wheels.begin(), wheels.end(),
    [](const auto & a, const auto & b) {return a.y < b.y;});
  const auto [rear, front] = std::minmax_element(wheels.begin(), wheels.end(),
    [](const auto & a, const auto & b) {return a.x < b.x;});
  auto limits = swerve_.limits();
  for (auto & [low, high] : limits) {
    low *= 180.0 / pi;
    high *= 180.0 / pi;
  }
  std::optional<std::array<double, 4>> steer_deg;
  if (present_) {
    steer_deg.emplace();
    for (size_t i = 0; i < wheels.size(); ++i) {
      (*steer_deg)[i] = rounded((*present_)[i].steer * (180.0 / pi), 1);
    }
  }
  const auto age = command_stamp_ ? std::optional{rounded(monotonic_() - *command_stamp_, 2)} : std::nullopt;
  const bool inverted = current_inverted();
  return {ready_, estop_, battery_critical_, error_, last_bus_error_, source_, last_write_, bus_failures_, age,
    inverted, flip_source_, flip_state_, rounded(max_speed(), 3), config_.swerve.radius, swerve_.outward_only(), limits,
    alignment_deadline_.has_value(), swerve_.blocked(), steering_inhibited_ ? error_ : "",
    rounded(right->y - left->y, 4), rounded(front->x - rear->x, 4), models_, steer_deg, steer_command_deg_,
    drive_encoders_};
}
}  // namespace rover_drive
