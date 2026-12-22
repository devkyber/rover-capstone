#include "drive_messages.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rover_interfaces/msg/flip_state.hpp>
#include <rover_interfaces/msg/face_correction.hpp>
#include <rover_interfaces/face_clock.hpp>
#include <rover_interfaces/msg/wheel_states.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <cmath>
#include <cstdlib>

namespace rover_drive
{
namespace
{
using TwistMsg = geometry_msgs::msg::Twist;
using BoolMsg = std_msgs::msg::Bool;
using StringMsg = std_msgs::msg::String;
using FlipState = rover_interfaces::msg::FlipState;
using FaceCorrection = rover_interfaces::msg::FaceCorrection;
using WheelStates = rover_interfaces::msg::WheelStates;

double monotonic_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

class DriveNode final : public rclcpp::Node
{
public:
  DriveNode() : Node("drive")
  {
    const auto config = read_config();
    if (!(config.rate_hz > 0.0 && std::isfinite(config.rate_hz))) {
      throw std::invalid_argument("rate_hz must be positive and finite");
    }
    drive_ = std::make_unique<Drive>(config,
      [port = config.port, baud = config.baud](const MotorIds & drive, const MotorIds & steer) {
        if (port == "sim") {
          return make_sim_bus(drive, steer, monotonic_seconds);
        }
        return make_dxl_bus(port, baud);
      }, monotonic_seconds, [this]() {return get_clock()->now().nanoseconds();},
      [this](Level level, const std::string & message) {log(level, message);});

    // A parked service restart must not arm the bus or align steering.
    // Only an explicit release through the normal stop channel can arm it.
    const auto * parked = std::getenv("ROVER_START_ESTOP");
    if (parked && std::string(parked) == "1") {drive_->set_estop(true);}

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    flip_sub_ = create_subscription<FlipState>("/rover/flip_state", 10,
      [this](FlipState::ConstSharedPtr msg) {
        drive_->set_flip(msg->inverted, msg->state,
          msg->face_confirmed && msg->face_clock_epoch == rover_interfaces::face_clock_epoch() ?
          std::optional<int64_t>{msg->face_stamp_ns} : std::nullopt);
      });
    manual_sub_ = create_subscription<FaceCorrection>("/rover/manual_inverted", latched,
      [this](FaceCorrection::ConstSharedPtr msg) {
        if (msg->face_confirmed && msg->face_clock_epoch == rover_interfaces::face_clock_epoch()) {
          drive_->set_manual_inverted(msg->inverted, msg->face_stamp_ns);
          if (manual_face_ack_.is_null() || msg->face_stamp_ns >=
              std::stoll(manual_face_ack_["face_stamp_ns"].get<std::string>())) {
            manual_face_ack_ = {{"face_stamp_ns", std::to_string(msg->face_stamp_ns)},
              {"face_clock_epoch", msg->face_clock_epoch}, {"inverted", msg->inverted}};
          }
        }
      });
    estop_sub_ = create_subscription<BoolMsg>("/rover/estop", latched,
      [this](BoolMsg::ConstSharedPtr msg) {
        drive_->set_estop(msg->data);
        sync_inputs();
      });
    battery_sub_ = create_subscription<StringMsg>("/rover/battery", 10,
      [this](StringMsg::ConstSharedPtr msg) {
        const auto [voltage, fresh] = cell_voltage(msg->data);
        drive_->update_battery(voltage, fresh);
      });
    states_pub_ = create_publisher<WheelStates>("/rover/wheel_states", 10);
    status_pub_ = create_publisher<StringMsg>("/rover/drive_status", 10);
    cycle_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / config.rate_hz),
      [this]() {cycle();});
    status_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.2),
      [this]() {
        StringMsg msg;
        auto status = status_message(drive_->status());
        status["manual_face_ack"] = manual_face_ack_;
        msg.data = status.dump();
        status_pub_->publish(msg);
      });
    RCLCPP_INFO(get_logger(), "max wheel speed %.3f m/s; autonomy timeout %g s",
      drive_->max_speed(), config.nav_timeout_s);
  }

private:
  DriveConfig read_config()
  {
    DriveConfig config;
    auto & swerve = config.swerve;
    config.port = declare_parameter("port", config.port);
    config.baud = declare_parameter("baud", config.baud);
    config.rate_hz = declare_parameter("rate_hz", config.rate_hz);
    swerve.flip_axis = declare_parameter("flip_axis", swerve.flip_axis);
    config.current_lsb = declare_parameter("current_lsb_amp", config.current_lsb);
    config.steer_profile_velocity = declare_parameter("steer_profile_velocity", config.steer_profile_velocity);
    config.steer_profile_accel = declare_parameter("steer_profile_accel", config.steer_profile_accel);
    config.align_on_startup = declare_parameter("align_steering_on_startup", config.align_on_startup);
    config.teleop_priority_s = declare_parameter("teleop_priority_s", config.teleop_priority_s);
    config.nav_timeout_s = declare_parameter("nav_timeout_s", config.nav_timeout_s);
    config.teleop_timeout_s = declare_parameter("teleop_timeout_s", config.teleop_timeout_s);
    config.critical_cell_v = declare_parameter("battery_critical_cell_v", config.critical_cell_v);
    config.critical_hold_s = declare_parameter("battery_critical_hold_s", config.critical_hold_s);
    config.clear_cell_v = declare_parameter("battery_clear_cell_v", config.clear_cell_v);
    config.clear_s = declare_parameter("battery_clear_s", config.clear_s);
    for (size_t i = 0; i < wheel_names.size(); ++i) {
      const std::string prefix = std::string("wheels.") + wheel_names[i] + ".";
      auto & wheel = swerve.wheels[i];
      wheel.drive_id = declare_parameter(prefix + "drive_id", wheel.drive_id);
      wheel.steer_id = declare_parameter(prefix + "steer_id", wheel.steer_id);
      wheel.x = declare_parameter(prefix + "x", wheel.x);
      wheel.y = declare_parameter(prefix + "y", wheel.y);
      wheel.drive_sign = declare_parameter(prefix + "drive_sign", wheel.drive_sign);
      wheel.steer_sign = declare_parameter(prefix + "steer_sign", wheel.steer_sign);
      wheel.steer_zero = declare_parameter(prefix + "steer_zero", wheel.steer_zero);
      wheel.steer_limit_deg = declare_parameter(prefix + "steer_limit_deg", wheel.steer_limit_deg);
      wheel.offset = declare_parameter(prefix + "offset", wheel.offset);
      wheel.steer_inward_limit_deg = declare_parameter(prefix + "steer_inward_limit_deg", wheel.steer_inward_limit_deg);
    }
    swerve.radius = declare_parameter("wheel_radius", swerve.radius);
    swerve.max_drive_raw = declare_parameter("max_drive_raw", swerve.max_drive_raw);
    swerve.hold_speed = declare_parameter("steer_hold_speed", swerve.hold_speed);
    swerve.deadband_deg = declare_parameter("steer_deadband_deg", swerve.deadband_deg);
    swerve.outward_only = declare_parameter("steer_outward_only", swerve.outward_only);
    swerve.asymmetric = declare_parameter("steer_asymmetric_limits", swerve.asymmetric);
    return config;
  }

  void log(Level level, const std::string & message)
  {
    switch (level) {
      case Level::info: RCLCPP_INFO(get_logger(), "%s", message.c_str()); break;
      case Level::warning: RCLCPP_WARN(get_logger(), "%s", message.c_str()); break;
      case Level::error: RCLCPP_ERROR(get_logger(), "%s", message.c_str()); break;
    }
  }

  void sync_inputs()
  {
    const auto generation = drive_->input_generation();
    if (!drive_->inputs_open() || generation != input_generation_) {
      teleop_sub_.reset();
      nav_sub_.reset();
      input_generation_ = generation;
    }
    if (!drive_->inputs_open() || teleop_sub_) {
      return;
    }
    // Volatile readers discard samples published while the drive is inhibited.
    const auto subscribe = [this, generation](const char * topic, Source source) {
        return create_subscription<TwistMsg>(topic, 1, [this, source, generation](TwistMsg::ConstSharedPtr msg) {
          drive_->command(source, {msg->linear.x, msg->linear.y, msg->angular.z}, generation);
        });
      };
    teleop_sub_ = subscribe("/cmd_vel/teleop", Source::teleop);
    nav_sub_ = subscribe("/cmd_vel/nav", Source::nav);
  }

  void cycle()
  {
    const auto readings = drive_->cycle();
    sync_inputs();
    if (!readings) {
      return;
    }
    WheelStates msg;
    msg.header.stamp = get_clock()->now();
    msg.header.frame_id = "chassis_link";
    msg.wheels.resize(wheel_names.size());
    for (size_t i = 0; i < wheel_names.size(); ++i) {
      const auto & reading = (*readings)[i];
      auto & wheel = msg.wheels[i];
      wheel.name = wheel_names[i];
      wheel.steer = reading.steer;
      wheel.steer_rate = reading.steer_rate;
      wheel.wheel_rate = reading.wheel_rate;
      wheel.drive_current = reading.drive_current;
      wheel.steer_current = reading.steer_current;
    }
    states_pub_->publish(msg);
  }

  std::unique_ptr<Drive> drive_;
  uint64_t input_generation_{};
  rclcpp::Subscription<TwistMsg>::SharedPtr teleop_sub_, nav_sub_;
  rclcpp::Subscription<BoolMsg>::SharedPtr estop_sub_;
  rclcpp::Subscription<FaceCorrection>::SharedPtr manual_sub_;
  rclcpp::Subscription<FlipState>::SharedPtr flip_sub_;
  rclcpp::Subscription<StringMsg>::SharedPtr battery_sub_;
  rclcpp::Publisher<WheelStates>::SharedPtr states_pub_;
  rclcpp::Publisher<StringMsg>::SharedPtr status_pub_;
  nlohmann::json manual_face_ack_ = nullptr;
  rclcpp::TimerBase::SharedPtr cycle_timer_, status_timer_;
};
}  // namespace rover_drive

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    // One executor owns the serial bus, including when inputs are reopened.
    auto node = std::make_shared<rover_drive::DriveNode>();
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("drive"), "%s", error.what());
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
