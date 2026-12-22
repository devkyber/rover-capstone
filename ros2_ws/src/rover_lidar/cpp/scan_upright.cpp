#include "scan_geometry.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rover_interfaces/msg/flip_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <chrono>
#include <cstdint>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>

namespace rover_lidar
{
namespace
{
using geometry_msgs::msg::TransformStamped;
using rover_interfaces::msg::FlipState;
using sensor_msgs::msg::LaserScan;
using namespace std::chrono_literals;

double laser_yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.y * q.y + q.z * q.z));
}

double laser_up(const geometry_msgs::msg::Quaternion & q)
{
  return 1 - 2 * (q.x * q.x + q.y * q.y);
}
}  // namespace

class ScanUpright : public rclcpp::Node
{
public:
  explicit ScanUpright(const rclcpp::NodeOptions & options)
  : Node("scan_upright", options),
    base_(declare_parameter<std::string>("base_frame", "base_link")),
    odom_(declare_parameter<std::string>("odom_frame", "odom")),
    frame_(declare_parameter<std::string>("frame_id", "laser_upright")),
    settle_(rclcpp::Duration::from_seconds(declare_parameter("settle_s", 1.))),
    tf_wait_(rclcpp::Duration::from_seconds(declare_parameter("tf_wait_s", 0.25))),
    // The rover's own tyres and body cannot be obstacles. Inverted, the lid
    // LiDAR sits near the floor and its plane cuts the raised tyres: 474
    // returns inside the collision box vetoed every retrace (vehicle G,
    // 2026-12-12). Straight-tyre envelope from rover.yaml footprint_half.
    self_half_x_(declare_parameter("self_half_x", 0.265)),
    self_half_y_(declare_parameter("self_half_y", 0.28)),
    scan_after_(now() + settle_), buffer_(get_clock()), broadcaster_(this)
  {
    auto static_options = tf2_ros::detail::get_default_transform_listener_static_sub_options();
    static_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    listener_ = std::make_unique<tf2_ros::TransformListener>(buffer_, this, false,
      tf2_ros::DynamicListenerQoS(), tf2_ros::StaticListenerQoS(),
      tf2_ros::detail::get_default_transform_listener_sub_options(), static_options);
    publisher_ = create_publisher<LaserScan>("/scan_upright", rclcpp::SensorDataQoS());
    flip_subscription_ = create_subscription<FlipState>("/rover/flip_state", 10,
      [this](const FlipState & msg) {
        const bool settled = msg.state == FlipState::UPRIGHT || msg.state == FlipState::INVERTED;
        if (msg.state != flip_) {
          pending_.clear();
          scan_after_.reset();
          if (settled) {
            scan_after_ = rclcpp::Time(msg.header.stamp) + settle_;
          }
        }
        flip_ = msg.state;
      });
    scan_subscription_ = create_subscription<LaserScan>("/scan", rclcpp::SensorDataQoS(),
      [this](LaserScan::UniquePtr msg) {
        const rclcpp::Time stamp(msg->header.stamp);
        if (stamp.nanoseconds() == 0) {
          return;
        }
        if (!scan_after_ || stamp < *scan_after_) {
          RCLCPP_INFO_THROTTLE(get_logger(), log_clock_, 10000,
            "holding scans: flip state %d not settled", flip_ ? static_cast<int>(*flip_) : -1);
          return;
        }
        if (pending_.size() == 8) {
          pending_.pop_front();
        }
        pending_.push_back(std::move(msg));
        drain();
      });
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration(20ms), [this]() {drain();});
  }

private:
  void drain()
  {
    const auto clock_now = now();
    while (!pending_.empty()) {
      auto & scan = pending_.front();
      const rclcpp::Time stamp(scan->header.stamp);
      if (clock_now - stamp <= tf_wait_ && !relay(scan, stamp)) {
        return;
      }
      pending_.pop_front();
    }
  }

  bool relay(LaserScan::UniquePtr & scan, const rclcpp::Time & stamp)
  {
    TransformStamped mount, world;
    try {
      // The timer retries missing TF. Use the nonblocking overload so TF
      // callbacks can run on the same executor without a dedicated thread.
      const tf2::TimePoint capture{std::chrono::nanoseconds{stamp.nanoseconds()}};
      mount = buffer_.lookupTransform(base_, scan->header.frame_id, capture);
      world = buffer_.lookupTransform(odom_, scan->header.frame_id, capture);
    } catch (const tf2::TransformException & e) {
      RCLCPP_DEBUG_THROTTLE(get_logger(), log_clock_, 10000,
        "waiting for TF at scan capture: %s", e.what());
      return false;
    }
    const double base_z = laser_up(mount.transform.rotation);
    const double odom_z = laser_up(world.transform.rotation);
    if (std::abs(odom_z) < 0.9 || std::abs(base_z) < 0.9 || odom_z * base_z < 0.) {
      return true;
    }
    if (!relayed_) {
      relayed_ = true;
      RCLCPP_INFO(get_logger(), "relaying scans in %s", frame_.c_str());
    }
    const double yaw = upright(scan->ranges, scan->intensities, scan->angle_min, scan->angle_max,
      scan->angle_increment, laser_yaw(mount.transform.rotation), base_z < 0.);
    mask_self(*scan, mount.transform.translation.x, mount.transform.translation.y, yaw);
    TransformStamped tf;
    tf.header = scan->header;
    tf.header.frame_id = base_;
    tf.child_frame_id = frame_;
    tf.transform.translation = mount.transform.translation;
    tf.transform.rotation.z = std::sin(yaw / 2);
    tf.transform.rotation.w = std::cos(yaw / 2);
    broadcaster_.sendTransform(tf);
    scan->header.frame_id = frame_;
    scan->time_increment = 0.;
    publisher_->publish(std::move(scan));
    return true;
  }

  void mask_self(LaserScan & scan, double tx, double ty, double yaw) const
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      if (!std::isfinite(r)) {
        continue;
      }
      const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const double lx = r * std::cos(a), ly = r * std::sin(a);
      const double x = tx + c * lx - s * ly, y = ty + s * lx + c * ly;
      if (std::abs(x) < self_half_x_ && std::abs(y) < self_half_y_) {
        scan.ranges[i] = std::numeric_limits<float>::infinity();
      }
    }
  }

  const std::string base_, odom_, frame_;
  const rclcpp::Duration settle_, tf_wait_;
  const double self_half_x_, self_half_y_;
  std::optional<rclcpp::Time> scan_after_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Clock log_clock_{RCL_STEADY_TIME};
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  std::optional<std::uint8_t> flip_;
  bool relayed_ = false;
  std::deque<LaserScan::UniquePtr> pending_;
  rclcpp::Publisher<LaserScan>::SharedPtr publisher_;
  rclcpp::Subscription<FlipState>::SharedPtr flip_subscription_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace rover_lidar

RCLCPP_COMPONENTS_REGISTER_NODE(rover_lidar::ScanUpright)
