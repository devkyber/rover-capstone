#include "imu_calibration.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rover_interfaces/msg/flip_state.hpp>
#include <rover_interfaces/face_clock.hpp>
#include <rover_interfaces/msg/wheel_states.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace rover_estimation
{
namespace
{
using geometry_msgs::msg::TransformStamped;
using nav_msgs::msg::Odometry;
using nlohmann::json;
using rover_interfaces::msg::FlipState;
using rover_interfaces::msg::WheelStates;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::MagneticField;
using std_msgs::msg::Empty;
using std_msgs::msg::String;
using SteadyClock = std::chrono::steady_clock;
using namespace std::chrono_literals;

double stamp_s(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec + stamp.nanosec * 1e-9;
}

template<class V>
Vec3 xyz(const V & value)
{
  return {value.x, value.y, value.z};
}

template<class V>
void assign_xyz(V & message, const Vec3 & value)
{
  message.x = value.x();
  message.y = value.y();
  message.z = value.z();
}

void assign_quat(geometry_msgs::msg::Quaternion & message, const Quat & value)
{
  message.w = value.w();
  assign_xyz(message, value.vec());
}

double rounded(double value, double scale)
{
  return std::nearbyint(value * scale) / scale;
}

json rounded_vec(const Vec3 & value, double scale)
{
  return {rounded(value.x(), scale), rounded(value.y(), scale), rounded(value.z(), scale)};
}

double yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.y * q.y + q.z * q.z));
}

std::uint8_t flip_code(Face face)
{
  switch (face) {
    case Face::upright: return FlipState::UPRIGHT;
    case Face::inverted: return FlipState::INVERTED;
    case Face::on_side: return FlipState::ON_SIDE;
    case Face::transition: return FlipState::TRANSITION;
  }
  throw std::logic_error("invalid face");
}
}  // namespace

class EstimatorNode : public rclcpp::Node
{
public:
  explicit EstimatorNode(const rclcpp::NodeOptions & options)
  : Node("estimator", options)
  {
    const auto drive_path = declare_parameter("drive_config",
      ament_index_cpp::get_package_share_directory("rover_drive") + "/config/rover.yaml");
    const auto drive = YAML::LoadFile(drive_path)["drive"]["ros__parameters"];
    std::map<std::string, Wheel> wheels;
    for (const auto & item : drive["wheels"]) {
      const auto & w = item.second;
      wheels.emplace(item.first.as<std::string>(), Wheel{
        w["x"].as<double>(), w["y"].as<double>(), w["offset"].as<double>(0.)});
    }
    const auto axis = drive["flip_axis"].as<std::string>("roll");
    const double radius = declare_parameter("wheel_radius", drive["wheel_radius"].as<double>());
    const Vec3 rpy = vector_parameter("imu_rpy_deg") * (pi / 180.);
    const Vec3 position = vector_parameter("imu_position");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    chassis_frame_ = declare_parameter<std::string>("chassis_frame", "chassis_link");
    instantaneous_scans_ = declare_parameter("instantaneous_scans", false);
    RCLCPP_INFO(get_logger(), "estimator: %zu wheels, radius %g m, flip axis %s",
      wheels.size(), radius, axis.c_str());
    auto mag = load_mag_calibration();
    auto d455 = load_d455_calibration();
    mag_calibration_status_ = mag.status;
    d455_calibration_status_ = d455.status;
    if (mag.status.rfind("invalid:", 0) == 0) {
      RCLCPP_WARN(get_logger(), "MPU magnetometer calibration %s", mag.status.c_str());
    }
    if (d455.status.rfind("invalid:", 0) == 0) {
      RCLCPP_WARN(get_logger(), "D455 gyro calibration %s", d455.status.c_str());
    }
    const bool mag_loaded = mag.value.has_value();
    const bool d455_loaded = d455.value.has_value();
    est_ = std::make_unique<Estimator>(EstimatorConfig{}, std::move(wheels), radius, axis, rpy,
      position, std::move(mag.value), std::move(d455.value));

    const auto sensor = rclcpp::SensorDataQoS();
    imu_ = create_subscription<Imu>(mpu_topic, sensor,
      [this](const Imu & msg) {
        last_imu_ = SteadyClock::now();
        est_->add_imu(stamp_s(msg.header.stamp), xyz(msg.angular_velocity),
          xyz(msg.linear_acceleration), msg.header.frame_id,
          rover_interfaces::face_clock_ns() * 1e-9);
      });
    if (mag_loaded) {
      mag_ = create_subscription<MagneticField>(mag_topic, sensor,
        [this](const MagneticField & msg) {
          est_->add_mag(stamp_s(msg.header.stamp), xyz(msg.magnetic_field) * 1e6, msg.header.frame_id);
        });
    }
    if (d455_loaded) {
      d455_ = create_subscription<Imu>(d455_topic, sensor,
        [this](const Imu & msg) {
          if (msg.angular_velocity_covariance[0] != -1.) {
            est_->add_d455_gyro(stamp_s(msg.header.stamp), xyz(msg.angular_velocity), msg.header.frame_id);
          }
        });
    }
    imu_status_ = create_subscription<String>("/imu/mpu/status", 10,
      [this](const String & msg) {
        auto status = json::parse(msg.data, nullptr, false);
        if (!status.is_discarded()) {
          imu_health_ = std::move(status);
        }
      });
    wheels_ = create_subscription<WheelStates>("/rover/wheel_states", 10,
      [this](const WheelStates & msg) {
        double t = stamp_s(msg.header.stamp);
        if (t == 0.) {
          t = now().nanoseconds() * 1e-9;
        }
        measurements_.clear();
        measurements_.reserve(msg.wheels.size());
        for (const auto & w : msg.wheels) {
          measurements_.push_back({
            w.name, w.steer, w.steer_rate, w.wheel_rate, w.hardware_error ? 0. : 1.});
        }
        est_->add_wheels(t, measurements_);
      });
    reset_ = create_subscription<Empty>("/rover/estimation/reset", 10,
      [this](const Empty &) {
        pending_.clear();
        est_->reset();
        ++run_id_;
        RCLCPP_INFO(get_logger(), "estimation reset: hold still to re-align");
      });
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock(), tf2::durationFromSec(1.));
    auto static_options = tf2_ros::detail::get_default_transform_listener_static_sub_options();
    // Humble's intra-process manager only supports volatile durability.
    static_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false,
      tf2_ros::DynamicListenerQoS(), tf2_ros::StaticListenerQoS(),
      tf2_ros::detail::get_default_transform_listener_sub_options(), static_options);
    scan_ = create_subscription<LaserScan>("/scan_upright", sensor,
      [this](LaserScan::ConstSharedPtr msg) {
        if (rclcpp::Time(msg->header.stamp).nanoseconds() != 0 &&
          !msg->header.frame_id.empty() && est_->aligned)
        {
          if (pending_.size() == 4) {
            pending_.pop_front();
          }
          pending_.push_back(std::move(msg));
          drain_scans();
        }
      });
    odom_ = create_publisher<Odometry>("/odometry/local", 10);
    flip_ = create_publisher<FlipState>("/rover/flip_state", 10);
    status_ = create_publisher<String>("/rover/estimation_status", 10);
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    // 25 Hz: every Python TF listener pays per /tf message; 50 Hz cost the
    // Jetson ~0.17 core per listener (vehicle 2026-12-11). Control runs at 10 Hz.
    pose_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration(40ms),
      [this]() {publish_pose();});
    flip_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration(50ms),
      [this]() {publish_flip();});
    status_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration(100ms),
      [this]() {publish_status();});
  }

private:
  Vec3 vector_parameter(const std::string & name)
  {
    const auto v = declare_parameter(name, std::vector<double>{0., 0., 0.});
    if (v.size() != 3) {
      throw std::invalid_argument(name + " must have three elements");
    }
    return {v[0], v[1], v[2]};
  }

  void drain_scans()
  {
    if (pending_.empty()) {
      return;
    }
    const auto clock_now = now();
    const double max_age = est_->cfg.lidar.max_age_s;
    while (!pending_.empty()) {
      const auto & scan = pending_.front();
      const rclcpp::Time stamp(scan->header.stamp);
      const double age = (clock_now - stamp).nanoseconds() * 1e-9;
      if (age < -max_age || age > max_age || !est_->aligned) {
        pending_.pop_front();
        continue;
      }
      const double t = stamp_s(scan->header.stamp);
      const double sweep = instantaneous_scans_ ? 0. : scan->scan_time;
      if (*est_->t < t + sweep / 2.) {
        return;
      }
      TransformStamped tf;
      try {
        // Use BufferCore's nonblocking overload. Humble's rclcpp::Time
        // overload checks for a dedicated thread even with a zero timeout.
        const tf2::TimePoint capture{std::chrono::nanoseconds{stamp.nanoseconds()}};
        tf = tf_buffer_->lookupTransform(base_frame_, scan->header.frame_id, capture);
      } catch (const tf2::TransformException &) {
        return;
      }
      // Hold the range buffer through ICP using the ROS message's owner.
      Scan sample{t, {scan, &scan->ranges}, scan->angle_min, scan->angle_increment,
        scan->range_min, scan->range_max, {tf.transform.translation.x, tf.transform.translation.y},
        yaw(tf.transform.rotation), sweep};
      pending_.pop_front();
      est_->add_scan(std::move(sample));
    }
  }

  void publish_pose()
  {
    drain_scans();
    if (!est_->aligned) {
      return;
    }
    const auto stamp = now();
    const Vec3 p = est_->base_position();
    const Quat q = est_->base_quat();
    const auto [v, w] = est_->base_twist();
    auto odom = std::make_unique<Odometry>();
    odom->header.stamp = stamp;
    odom->header.frame_id = odom_frame_;
    odom->child_frame_id = base_frame_;
    assign_xyz(odom->pose.pose.position, p);
    assign_quat(odom->pose.pose.orientation, q);
    assign_xyz(odom->twist.twist.linear, v);
    assign_xyz(odom->twist.twist.angular, w);
    const auto & cov = est_->kf.P;
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {
        odom->pose.covariance[6 * i + j] = cov(i, j);
        odom->pose.covariance[6 * (i + 3) + j + 3] = cov(i + 6, j + 6);
        odom->twist.covariance[6 * i + j] = cov(i + 3, j + 3);
      }
      odom->twist.covariance[7 * (i + 3)] = 1e-4;
    }
    odom_->publish(std::move(odom));
    std::vector<TransformStamped> transforms(2);
    transforms[0].header.stamp = stamp;
    transforms[0].header.frame_id = odom_frame_;
    transforms[0].child_frame_id = base_frame_;
    assign_xyz(transforms[0].transform.translation, p);
    assign_quat(transforms[0].transform.rotation, q);
    transforms[1].header.stamp = stamp;
    transforms[1].header.frame_id = base_frame_;
    transforms[1].child_frame_id = chassis_frame_;
    assign_quat(transforms[1].transform.rotation, est_->chassis_quat_in_base());
    broadcaster_->sendTransform(transforms);
  }

  void publish_flip()
  {
    const bool fresh = last_imu_ && SteadyClock::now() - *last_imu_ < 200ms;
    const auto & st = est_->flip;
    if (st && fresh) {
      auto msg = std::make_unique<FlipState>();
      msg->header.stamp = now();
      msg->header.frame_id = chassis_frame_;
      msg->state = flip_code(st->face);
      msg->inverted = st->inverted;
      msg->face_confirmed = st->confirmed_at.has_value();
      msg->face_stamp_ns = st->confirmed_at ? static_cast<int64_t>(std::llround(*st->confirmed_at * 1e9)) : 0;
      msg->face_clock_epoch = rover_interfaces::face_clock_epoch();
      msg->up_z = static_cast<float>(st->up_z);
      flip_->publish(std::move(msg));
    }
  }

  void publish_status()
  {
    const bool fresh = last_imu_ && SteadyClock::now() - *last_imu_ < 200ms;
    const auto & st = est_->flip;
    const auto & c = est_->counts;
    const auto & cov = est_->kf.P;
    json nis = json::object();
    for (const auto & [key, value] : est_->kf.nis) {
      nis[key] = rounded(value, 100.);
    }
    json s = {
      {"aligned", est_->aligned}, {"align", rounded(est_->align_progress(), 100.)},
      {"still", est_->still}, {"position_valid", est_->wheels_present()},
      {"flip_state", st ? json(face_name(st->face)) : json(nullptr)},
      {"inverted", est_->inverted()}, {"up_z", st ? json(rounded(st->up_z, 1000.)) : json(nullptr)},
      {"gyro_bias", rounded_vec(est_->kf.bg, 100000.)}, {"accel_bias", rounded_vec(est_->kf.ba, 10000.)},
      {"slip_rms", est_->slip_rms ? json(rounded(*est_->slip_rms, 10000.)) : json(nullptr)},
      {"wheel_skip", est_->wheel_skip}, {"lidar_update", est_->lidar_result},
      {"nis", std::move(nis)}, {"counts", {{"imu", c.imu}, {"wheel", c.wheel},
        {"wheel_skipped", c.wheel_skipped}, {"zupt", c.zupt}, {"hold", c.hold}, {"mag", c.mag},
        {"gaps", c.gaps}, {"lidar", c.lidar}, {"lidar_skipped", c.lidar_skipped},
        {"lidar_slip_events", c.lidar_slip_events},
        {"d455_fused", c.d455_fused}, {"d455_rejected", c.d455_rejected}}},
      {"pos_sigma", rounded_vec(cov.diagonal().head<3>().cwiseMax(0.).cwiseSqrt(), 10000.)},
      {"yaw_sigma_deg", rounded(std::sqrt(std::max(cov(8, 8), 0.)) * (180. / pi), 1000.)},
      {"mag_ref", est_->has_mag_reference()}, {"run_id", run_id_}, {"imu_fresh", fresh},
      {"mag_calibration", mag_calibration_status_}, {"d455_calibration", d455_calibration_status_},
      {"d455_gyro", est_->d455_state()},
      {"d455_gyro_disagreement_rad_s",
        est_->d455_residual() ? json(*est_->d455_residual()) : json(nullptr)},
      {"imu", imu_health_}, {"lidar_slip", fresh && est_->lidar_slip(now().nanoseconds() * 1e-9)},
      {"pose_valid", est_->aligned && fresh}};
    if (est_->aligned) {
      s["pos"] = rounded_vec(est_->base_position(), 10000.);
      s["rpy_deg"] = rounded_vec(est_->base_rpy() * (180. / pi), 100.);
      s["vel"] = rounded_vec(est_->base_twist().first, 1000.);
    }
    auto msg = std::make_unique<String>();
    msg->data = s.dump();
    status_->publish(std::move(msg));
  }

  std::unique_ptr<Estimator> est_;
  bool instantaneous_scans_;
  std::string odom_frame_, base_frame_, chassis_frame_;
  std::string mag_calibration_status_, d455_calibration_status_;
  json imu_health_ = {{"ok", false}, {"error", "no /imu/mpu/status yet"}};
  std::optional<SteadyClock::time_point> last_imu_;
  int run_id_ = 0;
  std::vector<WheelMeasurement> measurements_;
  std::deque<LaserScan::ConstSharedPtr> pending_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<Imu>::SharedPtr imu_, d455_;
  rclcpp::Subscription<MagneticField>::SharedPtr mag_;
  rclcpp::Subscription<String>::SharedPtr imu_status_;
  rclcpp::Subscription<WheelStates>::SharedPtr wheels_;
  rclcpp::Subscription<Empty>::SharedPtr reset_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_;
  rclcpp::Publisher<Odometry>::SharedPtr odom_;
  rclcpp::Publisher<FlipState>::SharedPtr flip_;
  rclcpp::Publisher<String>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr pose_timer_, flip_timer_, status_timer_;
};
}  // namespace rover_estimation

RCLCPP_COMPONENTS_REGISTER_NODE(rover_estimation::EstimatorNode)
