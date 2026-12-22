#include <chrono>
#include <memory>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rover_interfaces/msg/decision.hpp>
#include <rover_interfaces/msg/flip_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/qos.hpp>

#include "localization_health.hpp"

namespace rover_autonomy {
using geometry_msgs::msg::PoseWithCovarianceStamped;
using geometry_msgs::msg::Transform;
using rover_interfaces::msg::Decision;
using rover_interfaces::msg::FlipState;
using sensor_msgs::msg::LaserScan;
using std_msgs::msg::String;
using tf2_msgs::msg::TFMessage;
using Json = nlohmann::json;

template<class T>
Json nullable(const std::optional<T> & value) {return value ? Json(*value) : Json(nullptr);}

int64_t stamp_ns(const std_msgs::msg::Header & header)
{
  return int64_t(header.stamp.sec) * 1000000000 + header.stamp.nanosec;
}

double yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z));
}

std::optional<Pose> correction(const Transform & transform)
{
  const auto & p = transform.translation;
  const auto & q = transform.rotation;
  for (const auto v : {p.x, p.y, q.x, q.y, q.z, q.w}) {
    if (!std::isfinite(v)) {return std::nullopt;}
  }
  if (std::abs(std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w)) - 1.) > .01) {
    return std::nullopt;
  }
  return Pose{p.x, p.y, yaw(q)};
}

class LocalizationHealthNode : public rclcpp::Node {
public:
  LocalizationHealthNode() : Node("localization_health"), tf_(get_clock())
  {
    map_ = declare_parameter<std::string>("map_frame", "map");
    odom_ = declare_parameter<std::string>("odom_frame", "odom");
    base_ = declare_parameter<std::string>("base_frame", "base_link");
    laser_ = declare_parameter<std::string>("raw_laser_frame", "laser");
    base_height_ = declare_parameter("base_height", 0.);
    travel_distance_ = declare_parameter("minimum_travel_distance", 0.);
    travel_heading_ = declare_parameter("minimum_travel_heading", 0.);
    health_.limits.configure([this](const char * key, double value) {return declare_parameter(key, value);});
    inverted_.configure([this](const char * key, double value) {return declare_parameter(key, value);});
    pub_ = create_publisher<String>("/rover/localization_health", 1);
    scan_sub_ = create_subscription<LaserScan>(
      declare_parameter<std::string>("scan_topic", "/scan_upright"), rclcpp::SensorDataQoS().keep_last(20),
      [this](LaserScan::ConstSharedPtr scan) {
        const auto stamp = stamp_ns(scan->header), time = now().nanoseconds();
        health_.scan(time * 1e-9, stamp, (time - stamp) * 1e-9);
        if (episode_ && stamp >= *episode_) {scan_ = std::move(scan);}
      });
    // The same dynamic TF callback feeds the buffer and observes map -> odom.
    // The health node also works against bags containing the standard TF topics.
    tf_sub_ = create_subscription<TFMessage>("/tf", tf2_ros::DynamicListenerQoS().best_effort(),
      [this](const TFMessage & msg) {on_tf(msg, false);});
    static_sub_ = create_subscription<TFMessage>("/tf_static", tf2_ros::StaticListenerQoS(),
      [this](const TFMessage & msg) {on_tf(msg, true);});
    pose_sub_ = create_subscription<PoseWithCovarianceStamped>("/pose", rclcpp::SensorDataQoS().keep_last(10),
      [this](const PoseWithCovarianceStamped & msg) {
        if (msg.header.frame_id != map_) {return;}
        const auto stamp = stamp_ns(msg.header), time = now().nanoseconds();
        health_.covariance(time * 1e-9, stamp, msg.pose.covariance, (time - stamp) * 1e-9);
      });
    flip_sub_ = create_subscription<FlipState>("/rover/flip_state", 10,
      [this](const FlipState & msg) {on_flip(msg);});
    match_sub_ = create_subscription<Decision>("/rover/decision", 10,
      [this](const Decision & msg) {on_match(msg);});
    timer_ = rclcpp::create_timer(this, get_clock(),
      rclcpp::Duration::from_seconds(health_period_s), [this]() {publish();});
  }

private:
  void on_tf(const TFMessage & msg, bool fixed)
  {
    for (const auto & transform : msg.transforms) {
      try {
        tf_.setTransform(transform, "rover_localization_health", fixed);
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN(get_logger(), "Invalid TF: %s", error.what());
      }
      if (!fixed && transform.header.frame_id == map_ && transform.child_frame_id == odom_) {
        const auto stamp = stamp_ns(transform.header), time = now().nanoseconds();
        health_.transform(time * 1e-9, stamp, correction(transform.transform), (time - stamp) * 1e-9);
      }
    }
  }

  void on_flip(const FlipState & msg)
  {
    const auto stamp = stamp_ns(msg.header);
    if (stamp <= landing_stamp_) {return;}
    landing_stamp_ = stamp;
    std::optional<int64_t> episode;
    if (msg.state == FlipState::UPRIGHT || msg.state == FlipState::INVERTED) {
      const bool landed = unsettled_ || (face_ && *face_ != msg.inverted);
      unsettled_ = false;
      face_ = msg.inverted;
      if (msg.inverted) {episode = landed ? stamp : episode_.value_or(stamp);}
    } else {
      unsettled_ = true;
    }
    if (episode != episode_) {
      episode_ = episode;
      scan_.reset(); quality_.reset(); match_.reset(); verified_.reset();
      fit_base_.reset(); scan_base_.reset();
      fit_stamp_ = quality_stamp_ = 0;
    }
  }

  void on_match(const Decision & msg)
  {
    if (!episode_ || msg.action != "matched" || (msg.decider != "flip_localization" &&
      msg.decider != "flip_localization/verify")) {return;}
    try {
      const auto data = Json::parse(msg.inputs_json);
      if (data.at("landing_stamp_ns").get<int64_t>() != *episode_) {return;}
      auto & fit = msg.decider == "flip_localization" ? match_ : verified_;
      fit = std::make_pair(data.at("scan_stamp_ns").get<int64_t>(), data.at("inlier_fraction").get<double>());
    } catch (const Json::exception & e) {
      RCLCPP_WARN(get_logger(), "Invalid localization fit: %s", e.what());
    }
  }

  Transform lookup(const std::string & target, const std::string & source, int64_t stamp) const
  {
    return tf_.lookupTransform(target, source, tf2::TimePoint{std::chrono::nanoseconds(stamp)}).transform;
  }

  void measure_scan()
  {
    if (!scan_ || stamp_ns(scan_->header) <= quality_stamp_) {return;}
    const auto stamp = stamp_ns(scan_->header);
    try {
      const auto physical = lookup(odom_, laser_, stamp);
      const auto mount = lookup(base_, laser_, stamp);
      const auto base = lookup(odom_, base_, stamp);
      const auto & q = physical.rotation;
      const auto & m = mount.rotation;
      const auto increment = double(scan_->angle_increment), angle_min = double(scan_->angle_min);
      const auto span = scan_->ranges.size() * increment;
      const bool circle = scan_->ranges.size() > 1 && increment > 0. && std::isfinite(span) &&
        std::abs(span - tau) <= std::max(1e-9 * std::max(std::abs(span), tau), .01 * increment);
      const int sign = 1. - 2. * (m.x * m.x + m.y * m.y) < 0. ? -1 : 1;
      double offset = 0.;
      if (circle) {
        offset = sign < 0 ? 2. * angle_min + std::nearbyint((yaw(m) - 2. * angle_min) / increment) * increment :
          -std::nearbyint(yaw(m) / increment) * increment;
      }
      quality_ = scan_quality(scan_->ranges, angle_min, increment, scan_->range_min, scan_->range_max,
        base_height_ + physical.translation.z - base.translation.z, 2. * (q.x * q.z - q.w * q.y),
        2. * (q.y * q.z + q.w * q.x), offset, sign, inverted_);
      quality_stamp_ = stamp;
      scan_base_ = base;
    } catch (const tf2::TransformException &) {
      // TF and the scan can arrive in either order.
    }
  }

  bool near_fit() const
  {
    if (!fit_base_ || !scan_base_) {return false;}
    const auto & a = fit_base_->translation;
    const auto & b = scan_base_->translation;
    const auto heading = std::remainder(yaw(scan_base_->rotation) - yaw(fit_base_->rotation), tau);
    return std::hypot(b.x - a.x, b.y - a.y) <= travel_distance_ && std::abs(heading) <= travel_heading_;
  }

  void remember_fit(int64_t stamp)
  {
    if (stamp <= fit_stamp_) {return;}
    try {
      fit_base_ = lookup(odom_, base_, stamp);
      fit_stamp_ = stamp;
    } catch (const tf2::TransformException &) {}
  }

  Json measure_inverted(double time, HealthReport & health)
  {
    if (!episode_) {return nullptr;}
    measure_scan();
    const auto age = time - quality_stamp_ * 1e-9;
    const auto quality = age >= 0. && age < health_.limits.degraded_age_s ? quality_ : std::nullopt;
    const auto [ok, reason] = inverted_report(*episode_, time, quality, match_, verified_, health,
      health_.pose_stamp, inverted_, near_fit());
    if (reason == "inverted_b5_match") {remember_fit(match_->first);}
    if (reason == "inverted_map_verified") {remember_fit(verified_->first);}
    if (reason == "inverted_slam_fit") {remember_fit(health_.pose_stamp);}
    health.reasons.push_back(reason);
    const Json scan = quality ? Json{{"valid_fraction", quality->valid}, {"floor_fraction", nullable(quality->floor)},
      {"range_p10_m", nullable(quality->p10)}, {"range_p50_m", nullable(quality->p50)},
      {"range_p90_m", nullable(quality->p90)}, {"laser_height_m", quality->height}} : Json(nullptr);
    return {{"landing_stamp_ns", *episode_}, {"b5_match_score", match_ ? Json(match_->second) : Json(nullptr)},
      {"map_verification_score", verified_ ? Json(verified_->second) : Json(nullptr)},
      {"scan_quality", scan}, {"state", ok ? "ok" : "poor"}, {"reason", reason}};
  }

  void publish()
  {
    constexpr const char * levels[] = {"ok", "degraded", "lost"};
    const auto time = now().nanoseconds() * 1e-9;
    auto report = health_.update(time);
    const auto inverted = measure_inverted(time, report);
    const Json data{{"stamp_s", time}, {"inverted", inverted}, {"state", levels[report.state]},
      {"observed_state", levels[report.observed_state]}, {"reasons", report.reasons},
      {"scan_hz", nullable(report.scan_hz)}, {"scan_age_s", nullable(report.scan_age)},
      {"map_odom_age_s", nullable(report.tf_age)}, {"jump_m", report.jump.first}, {"jump_deg", report.jump.second},
      {"jump_age_s", nullable(report.jump_age)}, {"covariance_age_s", nullable(report.covariance_age)},
      {"trigger_jump_m", report.trigger_jump ? Json(report.trigger_jump->first) : Json(nullptr)},
      {"trigger_jump_deg", report.trigger_jump ? Json(report.trigger_jump->second) : Json(nullptr)},
      {"covariance_fresh", report.covariance_fresh}, {"xy_sigma_m", report.sigma ? Json(report.sigma->first) : Json(nullptr)},
      {"yaw_sigma_deg", report.sigma ? Json(report.sigma->second) : Json(nullptr)}};
    String message;
    message.data = data.dump();
    pub_->publish(message);
  }

  LocalizationHealth health_;
  InvertedLimits inverted_;
  tf2_ros::Buffer tf_;
  std::string map_, odom_, base_, laser_;
  double base_height_, travel_distance_, travel_heading_;
  int64_t landing_stamp_ = 0, quality_stamp_ = 0, fit_stamp_ = 0;
  bool unsettled_ = false;
  std::optional<bool> face_;
  std::optional<int64_t> episode_;
  std::optional<ScanQuality> quality_;
  Fit match_, verified_;
  std::optional<Transform> fit_base_, scan_base_;
  LaserScan::ConstSharedPtr scan_;
  rclcpp::Publisher<String>::SharedPtr pub_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<TFMessage>::SharedPtr tf_sub_, static_sub_;
  rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<FlipState>::SharedPtr flip_sub_;
  rclcpp::Subscription<Decision>::SharedPtr match_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace rover_autonomy

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_autonomy::LocalizationHealthNode>());
  rclcpp::shutdown();
}
