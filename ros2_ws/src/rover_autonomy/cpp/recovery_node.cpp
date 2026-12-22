#include <chrono>
#include <cstring>
#include <iomanip>
#include <iterator>
#include <locale>
#include <sstream>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rover_interfaces/msg/moving_person_array.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/qos.hpp>

#include "recovery_people.hpp"
#include "recovery_terrain.hpp"
#include "recovery_view.hpp"

namespace rover_autonomy::recovery {
using geometry_msgs::msg::PointStamped;
using geometry_msgs::msg::PolygonStamped;
using geometry_msgs::msg::PoseArray;
using geometry_msgs::msg::Quaternion;
using geometry_msgs::msg::TransformStamped;
using geometry_msgs::msg::Twist;
using geometry_msgs::msg::TwistStamped;
using nav_msgs::msg::OccupancyGrid;
using nav_msgs::msg::Odometry;
using rover_interfaces::msg::MovingPerson;
using rover_interfaces::msg::MovingPersonArray;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using std_msgs::msg::Bool;
using std_msgs::msg::Header;
using std_msgs::msg::String;
using tf2_msgs::msg::TFMessage;
using Json = nlohmann::json;

constexpr int64_t second_ns = 1000000000;

double steady()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

int64_t stamp(const Header & h)
{
  return int64_t(h.stamp.sec) * second_ns + h.stamp.nanosec;
}

double yaw_of(const Quaternion & q)
{
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}

Pose pose_of(const TransformStamped & tf)
{
  const auto & t = tf.transform;
  return {{t.translation.x, t.translation.y}, yaw_of(t.rotation)};
}

Velocity planar(const Twist & cmd) {return {cmd.linear.x, cmd.linear.y, cmd.angular.z};}
Twist twist(Velocity v)
{
  Twist cmd;
  cmd.linear.x = v.x;
  cmd.linear.y = v.y;
  cmd.angular.z = v.yaw;
  return cmd;
}
bool moving(const Twist & cmd) {return cmd.linear.x || cmd.linear.y || cmd.angular.z;}
Twist scaled(const Twist & cmd, double scale)
{
  return twist({cmd.linear.x * scale, cmd.linear.y * scale, cmd.angular.z * scale});
}

Grid grid_of(OccupancyGrid msg)
{
  return {int(msg.info.width), int(msg.info.height), msg.info.resolution,
    {msg.info.origin.position.x, msg.info.origin.position.y}, std::move(msg.data)};
}

template<class T>
T read_scalar(const uint8_t * data, bool swap)
{
  T value{};
  auto * bytes = reinterpret_cast<uint8_t *>(&value);
  if (swap) {std::reverse_copy(data, data + sizeof(T), bytes);}
  else {std::memcpy(bytes, data, sizeof(T));}
  return value;
}

template<class T>
double cloud_value(const uint8_t * bytes, bool swap) {return read_scalar<T>(bytes, swap);}

std::optional<Points> cloud_xy(const PointCloud2 & msg, bool skip_nans)
{
  const auto field = [&](const char * name) {
    return std::find_if(msg.fields.begin(), msg.fields.end(),
        [&](const PointField & f) {return f.name == name;});
  };
  const auto x = field("x"), y = field("y");
  if (x == msg.fields.end() || y == msg.fields.end() || x->datatype != y->datatype ||
    x->count != 1 || y->count != 1) {return {};}
  using Read = double (*)(const uint8_t *, bool);
  const std::array<std::pair<size_t, Read>, 9> readers{{
    {0, nullptr}, {1, cloud_value<int8_t>}, {1, cloud_value<uint8_t>},
    {2, cloud_value<int16_t>}, {2, cloud_value<uint16_t>}, {4, cloud_value<int32_t>},
    {4, cloud_value<uint32_t>}, {4, cloud_value<float>}, {8, cloud_value<double>}}};
  if (x->datatype == 0 || x->datatype >= readers.size()) {return {};}
  const auto [size, value] = readers[x->datatype];
  if (std::max(x->offset, y->offset) + size > msg.point_step ||
    size_t(msg.width) * msg.point_step > msg.row_step ||
    size_t(msg.height) * msg.row_step > msg.data.size()) {return {};}
  const uint16_t native = 1;
  const bool swap = msg.is_bigendian == (*reinterpret_cast<const uint8_t *>(&native) != 0);
  Points points;
  points.reserve(size_t(msg.height) * msg.width);
  if (msg.width == 0) {return points;}
  for (size_t row = 0; row < msg.height; ++row) {
    const auto * data = msg.data.data() + row * msg.row_step;
    for (size_t col = 0; col < msg.width; ++col, data += msg.point_step) {
      const XY p{value(data + x->offset, swap), value(data + y->offset, swap)};
      if (!skip_nans || msg.is_dense || (!std::isnan(p.x) && !std::isnan(p.y))) {points.push_back(p);}
    }
  }
  return points;
}

bool truthy(const Json & value)
{
  if (value.is_null()) {return false;}
  if (value.is_boolean()) {return value.get<bool>();}
  if (value.is_number()) {return value.get<double>() != 0.;}
  if (value.is_string()) {return !value.get_ref<const std::string &>().empty();}
  return !value.empty();
}

bool finite_coordinate(const Json & value)
{
  if (value.is_number()) {return std::isfinite(value.get<double>());}
  if (!value.is_string()) {return false;}
  std::istringstream input(value.get<std::string>());
  input.imbue(std::locale::classic());
  double n;
  return (input >> n) && std::isfinite(n) && (input >> std::ws).eof();
}

std::string mission_action(const Json & value)
{
  if (!value.is_object()) {return {};}
  const auto field = [&](const char * key) {return value.value(key, Json{});};
  const auto action = field("action");
  if (!action.is_string()) {return {};}
  const auto name = action.get<std::string>();
  if (name == "goto") {
    auto yaw = field("yaw");
    return finite_coordinate(field("x")) && finite_coordinate(field("y")) &&
           (yaw.is_null() || finite_coordinate(yaw)) ? name : "";
  }
  if (name == "patrol") {
    const auto points = field("points");
    if (points.is_array() && std::any_of(points.begin(), points.end(), [](const Json & p) {
          return p.is_array() && p.size() >= 2 && finite_coordinate(p[0]) && finite_coordinate(p[1]);
        })) {return name;}
    return {};
  }
  return name;
}

// rover_autonomy/backup.py BACKUP_HEADINGS: straight reverse, then the
// directions closest to it, for a blocked Nav2 BackUp on a swerve rover.
inline const std::array<double, 7> backup_headings{pi, 5 * pi / 6, -5 * pi / 6, 3 * pi / 4,
  -3 * pi / 4, pi / 2, -pi / 2};

inline std::optional<double> measured_backup_heading(const Points & points, bool surround, bool fresh,
  XY half, double margin, double distance, const Points & drops, const Points & mapped, double map_margin,
  const std::vector<double> & headings)
{
  if (!surround || !fresh) {return {};}
  for (double h : headings) {
    if (std::min({free_distance(points, h, half, margin, distance),
        drop_distance(drops, h, half.norm() + sweep_padding, distance),
        mapped_distance(mapped, h, half, map_margin, distance)}) >= distance - 1e-9)
    {
      return h;
    }
  }
  return {};
}

class Escape : public rclcpp::Node {
public:
  explicit Escape(bool backup) : Node("escape"), tf_(get_clock())
  {
    axis_ = declare_parameter("axis_motion", false);
    const auto geometry = declare_parameter<std::string>("steer_geometry_json", "");
    for (const auto & row : Json::parse(geometry.empty() ? "[]" : geometry)) {
      wheels_.push_back({{row.at(1).get<double>(), row.at(2).get<double>()},
          row.at(3).get<double>(), row.at(4).get<double>(), row.at(5).get<double>()});
    }
    nominal_ = half_ = {declare_parameter("half_length", .21), declare_parameter("half_width", .26)};
    swept_ = {declare_parameter("swept_half_length", half_.x),
      declare_parameter("swept_half_width", half_.y)};
    swept_corner_cut_ = declare_parameter("swept_corner_cut", 0.);
    padding_ = declare_parameter("footprint_padding", 0.);
    terrain_.configure([&](const char * name, double value) {
        const double result = declare_parameter(name, value);
        if (!std::isfinite(result) || result <= 0.) {
          throw std::invalid_argument("terrain ranges, thresholds and braking parameters must be positive");
        }
        return result;
      });
    if (terrain_.terrain_cell >= terrain_.terrain_range / 5.) {
      throw std::invalid_argument("terrain cell is too large for the ramp profile");
    }
    use_depth_ = declare_parameter("use_depth_guard", true);
    forward_only_ = declare_parameter("front_camera_only", false);
    margin_ = declare_parameter("margin", .04);
    wedged_s_ = declare_parameter("wedged_s", 4.);
    lethal_s_ = declare_parameter("lethal_s", 1.);
    speed_ = declare_parameter("speed", .06);
    distance_ = declare_parameter("distance", .20);
    timeout_ = declare_parameter("timeout_s", 6.);
    cooldown_ = declare_parameter("cooldown_s", 8.);
    sensor_timeout_ = declare_parameter("sensor_timeout_s", .35);
    pilot_timeout_ = declare_parameter("pilot_timeout_s", sensor_timeout_);
    if (!(pilot_timeout_ > 0.) || !std::isfinite(pilot_timeout_)) {
      throw std::invalid_argument("invalid pilot timeout");
    }
    require_floor_ = declare_parameter("require_floor_support", false);
    unknown_limit_ = declare_parameter("unknown_floor_speed", unknown_speed);
    if (!std::isfinite(unknown_limit_) || unknown_limit_ <= 0.) {
      throw std::invalid_argument("unknown_floor_speed must be finite and greater than zero");
    }
    odom_stamp_age_ = declare_parameter("odom_stamp_age_s", 1.);
    mission_timeout_ = declare_parameter("mission_timeout_s", 1.5);
    base_ = declare_parameter<std::string>("base_frame", "base_link");
    odom_ = declare_parameter<std::string>("odom_frame", "odom");
    recovery_headings_ = headings(axis_);
    // backup_selector.py _backup_headings
    for (double h : backup_headings) {
      const auto [x, y] = direction(h);
      const bool cardinal = std::abs(x) < 1e-9 || std::abs(y) < 1e-9;
      const auto cmd = wheels_.empty() ? Velocity{x, y, 0.} : limit_twist({x, y, 0.}, wheels_);
      const bool steerable = !wheels_.empty() && std::abs(cmd.x - x) + std::abs(cmd.y - y) < 1e-6;
      if (h == pi || (axis_ && wheels_.empty() && cardinal) || steerable) {backup_headings_.push_back(h);}
    }
    view_headings_ = wheels_.empty() ? recovery_headings_ : headings(false);
    if (!wheels_.empty()) {
      view_headings_.erase(std::remove_if(view_headings_.begin(), view_headings_.end(),
          [&](double h) {
            const auto [x, y] = direction(h);
            const auto cmd = limit_twist({x, y, 0.}, wheels_);
            return std::abs(cmd.x - x) + std::abs(cmd.y - y) >= 1e-6;
          }), view_headings_.end());
    }

    const auto latest = rclcpp::QoS(1).best_effort();
    const auto latched = rclcpp::QoS(1).transient_local();
    selected_ = create_publisher<Twist>("/cmd_vel/autonomy_selected", 1);
    collision_footprint_ = create_publisher<PolygonStamped>(
      declare_parameter<std::string>("collision_footprint_topic", "/rover/collision_footprint"), 1);
    recovery_ = create_publisher<Twist>("/cmd_vel/escape", 1);
    events_ = create_publisher<String>("/rover/escape_event", 10);
    people_tracks_ = create_publisher<MovingPersonArray>("/people/tracks", latest);
    requested_ = create_publisher<Twist>(axis_ ? "cmd_vel/axis_requested" : "cmd_vel/smoother_requested", 1);
    listen("/tf", tf2_ros::DynamicListenerQoS(), &Escape::dynamic_tf);
    listen("/tf_static", tf2_ros::StaticListenerQoS(), &Escape::static_tf);
    listen("/depth/floor_support", 1, &Escape::on_floor);
    listen("/people/confirmed", 1, &Escape::on_people);
    if (forward_only_) {
      listen("/rover/pilot_request", 1, &Escape::on_pilot);
    } else {
      listen("/cmd_vel_nav", 1, &Escape::on_requested);
      listen(final_velocity_topic, 1, &Escape::on_final);
    }
    listen("/cmd_vel_smoothed", 1, &Escape::on_smoothed);
    listen(declare_parameter<std::string>("monitored_velocity_topic", "/cmd_vel/nav"), 1, &Escape::on_monitored);
    listen("/cmd_vel/teleop", 1, &Escape::on_teleop);
    listen("/scan_upright", rclcpp::SensorDataQoS().keep_last(1), &Escape::on_scan);
    listen(declare_parameter<std::string>("footprint_topic", "/local_costmap/published_footprint"),
      1, &Escape::on_footprint);
    listen("/odometry/local", 10, &Escape::on_odom);
    listen("/global_costmap/costmap", 1, &Escape::on_costmap);
    listen("/rover/drive_status", latest, &Escape::on_drive);
    listen("/rover/mission_status", 1, &Escape::on_mission);
    if (use_depth_) {
      listen("/depth/guard", 1, &Escape::on_guard);
      listen("/depth/drop_lips", latched, &Escape::on_drops);
      setup_view();
    }
    listen("/rover/mission/command", 10, &Escape::on_command);
    listen("/rover/estop", latched, &Escape::on_estop);
    if (backup) {
      backup_distance_ = declare_parameter("nav2_backup_distance", early_backup_distance);
      behavior_ = create_publisher<Twist>("/cmd_vel_nav", 1);
      listen("/cmd_vel/behavior_requested", 1, &Escape::on_behavior);
      listen("/local_costmap/costmap", 1, &Escape::on_backup_grid);
    }
    publish_footprint();
    footprint_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(.5),
      [this]() {publish_footprint();});
    tick_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(.1),
      [this]() {tick();});
  }

private:
  template<class Msg>
  void listen(const std::string & topic, const rclcpp::QoS & qos, void (Escape::*fn)(const Msg &))
  {
    subs_.push_back(create_subscription<Msg>(topic, qos,
        [this, fn](const Msg & msg) {(this->*fn)(msg);}));
  }

  void ingest_tf(const TFMessage & msg, bool fixed)
  {
    for (const auto & tf : msg.transforms) {
      try {
        tf_.setTransform(tf, "rover_escape", fixed);
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN(get_logger(), "Invalid TF: %s", error.what());
      }
    }
  }
  void dynamic_tf(const TFMessage & msg) {ingest_tf(msg, false);}
  void static_tf(const TFMessage & msg) {ingest_tf(msg, true);}

  std::optional<TransformStamped> transform(
    const std::string & target, const std::string & source, int64_t ns = 0)
  {
    try {
      return tf_.lookupTransform(target, source, tf2::TimePoint(std::chrono::nanoseconds(ns)));
    } catch (const tf2::TransformException &) {
      return {};
    }
  }

  double expiry(const Header & header, double lifetime, double time)
  {
    const auto ns = stamp(header);
    const double age = (now().nanoseconds() - ns) * 1e-9;
    return !ns || age < -.05 ? -inf : time + lifetime - std::max(0., age);
  }
  double age(int64_t ns) {return std::max(0., (now().nanoseconds() - ns) * 1e-9);}
  XY monitor_half() const {return {std::max(half_.x, swept_.x), std::max(half_.y, swept_.y)};}
  XY physical_half() const {return {std::max(nominal_.x, half_.x - padding_),
      std::max(nominal_.y, half_.y - padding_)};}
  bool active_mission() const
  {
    return std::find(active_missions.begin(), active_missions.end(), mission_) != active_missions.end();
  }
  bool precision_mission() const
  {
    return std::find(precision_missions.begin(), precision_missions.end(), mission_) != precision_missions.end();
  }

  void publish_footprint()
  {
    PolygonStamped msg;
    msg.header.frame_id = base_;
    msg.header.stamp = now();
    // Keep the nominal or last valid shape. blocked() still checks freshness.
    for (auto p : monitor_polygon(half_, swept_, swept_corner_cut_)) {
      geometry_msgs::msg::Point32 point;
      point.x = float(p.x);
      point.y = float(p.y);
      msg.polygon.points.push_back(point);
    }
    collision_footprint_->publish(msg);
  }

  void on_floor(const OccupancyGrid & msg)
  {
    const auto & i = msg.info;
    const auto & q = i.origin.orientation;
    const auto ns = stamp(msg.header);
    const double time = steady(), until = expiry(msg.header, floor_max_age, time);
    if (time >= until || msg.header.frame_id != base_ || std::min(i.height, i.width) < 1 ||
      std::max(i.height, i.width) > 128 || i.origin.position.x < 0. ||
      q.x != 0. || q.y != 0. || q.z != 0. || std::abs(q.w) != 1. ||
      (time < floor_until_ && ns < floor_stamp_)) {return;}
    auto grid = grid_of(msg);
    if (!grid.valid()) {return;}
    if (ns == floor_stamp_) {
      if (time < floor_until_ && grid.width == floor_.width && grid.height == floor_.height &&
        grid.origin.x == floor_.origin.x && grid.origin.y == floor_.origin.y &&
        grid.resolution == floor_.resolution)
      {
        for (size_t k = 0; k < grid.data.size(); ++k) {
          if (grid.data[k] == 100) {floor_.data[k] = 100;}
        }
      }
      return;
    }
    floor_ = std::move(grid);
    floor_stamp_ = ns;
    floor_until_ = until;
  }

  std::pair<Twist, std::string> apply_floor(const Twist & cmd, double time)
  {
    const auto * patch = use_depth_ && time < floor_until_ ? &floor_ : nullptr;
    auto [scale, state] = floor_policy(patch,
      planar(cmd), half_, require_floor_, unknown_limit_, terrain_, wheels_, age(floor_stamp_));
    if (scale == 0.) {
      return {Twist{}, state == Floor::hazard ?
        "confirmed depth hazard in swept path" : "invalid depth-motion input"};
    }
    if (use_depth_ && !patch) {
      const double speed = std::hypot(cmd.linear.x, cmd.linear.y) + monitor_half().norm() * std::abs(cmd.angular.z);
      if (speed > unknown_limit_) {scale = std::min(scale, unknown_limit_ / speed);}
    }
    return {scale == 1. ? cmd : scaled(cmd, scale), ""};
  }

  void on_scan(const LaserScan & msg)
  {
    const double time = steady();
    const auto ns = stamp(msg.header);
    const double until = expiry(msg.header, nav_scan_max_age, time);
    if (ns <= scan_stamp_ || time >= until) {return;}
    scan_stamp_ = ns;
    const bool valid_range = std::any_of(msg.ranges.begin(), msg.ranges.end(), [&](float r) {
      return std::isfinite(r) && r >= msg.range_min && r <= msg.range_max && r > 0.;
    });
    if (msg.header.frame_id.empty() || !std::isfinite(msg.angle_min) ||
      !std::isfinite(msg.angle_increment) || !msg.angle_increment || !valid_range)
    {
      pending_scan_.reset();
      scan_until_ = recovery_scan_until_ = -inf;
      surround_ = false;
      scans_.clear();
      return;
    }
    // The scan relay publishes the transform and scan separately.
    update_scan(time);
    pending_scan_ = PendingScan{msg, until};
    update_scan(time);
  }

  void update_scan(double time)
  {
    if (!pending_scan_) {return;}
    const double until = pending_scan_->until;
    if (time >= until) {pending_scan_.reset(); return;}
    const auto ns = stamp(pending_scan_->scan.header);
    const auto tf = transform(base_, pending_scan_->scan.header.frame_id, ns);
    if (!tf) {return;}
    auto msg = std::move(pending_scan_->scan);
    pending_scan_.reset();
    const auto pose = pose_of(*tf);
    if (!pose.finite()) {return;}
    Points points;
    points.reserve(msg.ranges.size());
    unsigned sectors = 0;
    for (size_t i = 0; i < msg.ranges.size(); ++i) {
      const double r = msg.ranges[i];
      if (!std::isfinite(r) || !(r >= msg.range_min && r <= msg.range_max && r > 0.)) {continue;}
      const double a = msg.angle_min + double(i) * msg.angle_increment + pose.yaw;
      points.push_back(direction(a) * r + pose.position);
      double sector = std::fmod(a, 2 * pi);
      if (sector < 0.) {sector += 2 * pi;}
      sectors |= 1u << std::min(11, int(sector * (12 / (2 * pi))));
    }
    if (time >= recovery_scan_until_) {scans_.clear();}
    points_ = std::move(points);
    surround_ = sectors == 0xfff;
    scan_until_ = until;
    recovery_scan_until_ = std::min(until, until - nav_scan_max_age + sensor_timeout_);
    scans_.push_back({time, msg.ranges, odom_distance_});
    while (!scans_.empty() && time - scans_.front().time > 2.) {scans_.pop_front();}
    if (time < recovery_scan_until_ && ns * 1e-9 - people_.stamp >= people_.config.scan_period_s - 1e-6 &&
      (!people_scan_ || ns > stamp(people_scan_->scan.header)))
    {
      register_people(time);
      people_scan_ = PendingScan{std::move(msg), recovery_scan_until_};
      register_people(time);
    }
  }

  void register_people(double time)
  {
    if (!people_scan_) {return;}
    if (time >= people_scan_->until) {people_scan_.reset(); return;}
    const auto & msg = people_scan_->scan;
    const auto tf = transform(odom_, msg.header.frame_id, stamp(msg.header));
    if (!tf) {return;}
    const auto pose = pose_of(*tf);
    const auto header = msg.header;
    auto scan = std::make_shared<PeopleScan>(PeopleScan{
        std::move(people_scan_->scan.ranges), msg.angle_min, msg.angle_increment,
        msg.range_min, msg.range_max, pose});
    people_scan_.reset();
    const double capture = stamp(header) * 1e-9;
    if (!pose.finite() || !people_.observe(scan, capture)) {return;}
    const auto predictions = people_.predictions(capture);
    if (!predictions.empty() || published_people_) {
      MovingPersonArray out;
      out.header = header;
      out.header.frame_id = odom_;
      out.horizon_s = people_.config.horizon_s;
      for (const auto & p : predictions) {
        MovingPerson person;
        person.x = p.start.x;
        person.y = p.start.y;
        person.vx = p.velocity.x;
        person.vy = p.velocity.y;
        person.radius_m = p.radius;
        person.valid_for_s = p.valid_for;
        person.confirmed = p.confirmed;
        out.people.push_back(person);
      }
      people_tracks_->publish(out);
    }
    published_people_ = !predictions.empty();
  }

  void on_people(const PoseArray & msg)
  {
    const double capture = stamp(msg.header) * 1e-9;
    const double delay = now().nanoseconds() * 1e-9 - capture;
    if (msg.header.frame_id != odom_ || delay < 0. || delay > people_.config.vision_lifetime_s) {return;}
    Points points;
    for (const auto & p : msg.poses) {
      const XY point{p.position.x, p.position.y};
      if (point.finite()) {points.push_back(point);}
    }
    people_.confirm(points, capture);
  }

  void on_footprint(const PolygonStamped & msg)
  {
    pending_footprint_ = msg;
    update_footprint();
  }
  void update_footprint()
  {
    if (!pending_footprint_) {return;}
    const auto & m = *pending_footprint_;
    const double time = steady(), until = expiry(m.header, 1.2, time);
    Points points;
    for (const auto & p : m.polygon.points) {points.push_back({p.x, p.y});}
    if (time >= until || points.size() < 3 || !finite(points)) {
      footprint_until_ = -inf;
      pending_footprint_.reset();
      return;
    }
    const auto tf = transform(base_, m.header.frame_id, stamp(m.header));
    if (!tf) {return;}
    const auto pose = pose_of(*tf);
    XY low{inf, inf}, high{-inf, -inf};
    for (auto p : points) {
      p = pose.world(p);
      low = {std::min(low.x, p.x), std::min(low.y, p.y)};
      high = {std::max(high.x, p.x), std::max(high.y, p.y)};
    }
    if (high.x - low.x < 1e-5 || high.y - low.y < 1e-5) {
      footprint_until_ = -inf;
    } else {
      half_ = {std::max({nominal_.x, std::abs(low.x), std::abs(high.x)}),
        std::max({nominal_.y, std::abs(low.y), std::abs(high.y)})};
      footprint_until_ = until;
    }
    pending_footprint_.reset();
  }

  void on_odom(const Odometry & msg)
  {
    const double time = steady();
    const auto v = planar(msg.twist.twist);
    const auto & p = msg.pose.pose;
    const Pose pose{{p.position.x, p.position.y}, yaw_of(p.orientation)};
    if (expiry(msg.header, odom_stamp_age_, time) <= time || !pose.finite() || !v.finite()) {
      odom_until_ = -inf;
      return;
    }
    // Fresh by arrival once the looser stamp bound admits the sample.
    if (odom_pose_ && time < odom_until_) {odom_distance_ += (pose.position - odom_pose_->position).norm();}
    odom_pose_ = pose;
    odom_speed_ = v.speed();
    odom_yaw_rate_ = v.yaw;
    odom_until_ = time + sensor_timeout_;
    odom_stamp_ = stamp(msg.header);
  }

  void on_drive(const String & msg)
  {
    const auto status = Json::parse(msg.data, nullptr, false);
    if (status.is_object() && status.value("ready", Json{}) == Json(true) &&
      status.value("estop", Json{}) == Json(false)) {drive_until_ = steady() + 1.;}
    else {drive_until_ = -inf; drive_lost();}
  }
  void drive_lost()
  {
    end("drive unavailable");
    want_since_.reset();
    lethal_since_.reset();
  }

  void on_mission(const String & msg)
  {
    const double time = steady();
    const auto status = Json::parse(msg.data, nullptr, false);
    const auto value = status.is_object() ? status.value("state", Json("")) : Json("");
    mission_ = value.is_string() ? value.get<std::string>() : "";
    const bool active = active_mission();
    const auto goal = active ? status.value("goal", Json{}) : Json{};
    goal_active_ = truthy(goal);
    if ((goal_active_ || !active) && goal != goal_) {
      goal_ = goal;
      vetoed_.clear();
    }
    if (inspection_ && !goal_active_) {cancel_view("goal ended", time);}
    if (active) {
      managed_ = true;
      if (await_active_ && !estopped_ && time < drive_until_) {operator_hold_ = await_active_ = false;}
    } else if (managed_ || mission_ == "PAUSED") {
      end("mission " + mission_);
      want_since_.reset();
      lethal_since_.reset();
    }
    if (!precision_mission()) {clear_final();}
    mission_until_ = truthy(value) ? time + mission_timeout_ : -inf;
  }

  void on_command(const String & msg)
  {
    const auto action = mission_action(Json::parse(msg.data, nullptr, false));
    if (action == "pause" || action == "cancel") {
      clear_final();
      operator_hold_ = true;
      await_active_ = false;
      want_since_.reset();
      lethal_since_.reset();
      end(action);
    } else if ((action == "goto" || action == "patrol" || action == "explore" ||
      action == "home" || action == "resume") && !estopped_ && steady() < drive_until_)
    {
      clear_final();
      end("new mission command");
      vetoed_.clear();
      want_since_.reset();
      lethal_since_.reset();
      operator_hold_ = await_active_ = true;
      mission_until_ = -inf;
    }
  }

  void on_estop(const Bool & msg)
  {
    estopped_ = msg.data;
    if (estopped_) {
      if (managed_) {operator_hold_ = true; await_active_ = false;}
      end("E-STOP");
      want_since_.reset();
      lethal_since_.reset();
    }
  }
  void on_teleop(const Twist &)
  {
    manual_until_ = steady() + 1.;
    end("teleop");
  }

  void on_costmap(const OccupancyGrid & msg)
  {
    const double time = steady(), previous = costmap_until_;
    costmap_until_ = -inf;
    if (time >= previous) {lethal_since_.reset();}
    const double until = expiry(msg.header, 2.5, time);
    if (time >= until || !active_mission()) {return;}
    const auto tf = transform(msg.header.frame_id, base_);
    if (!tf) {return;}
    auto grid = grid_of(msg);
    const auto pose = pose_of(*tf);
    if (!grid.valid() || !pose.finite()) {return;}
    const auto delta = pose.position - grid.origin;
    const XY p{delta.x / grid.resolution, delta.y / grid.resolution};
    if (p.x < 0. || p.y < 0. || p.x >= grid.width || p.y >= grid.height) {return;}
    if (grid.at(int(p.x), int(p.y)) < 99) {lethal_since_.reset();}
    else if (!lethal_since_) {lethal_since_ = time;}
    costmap_ = std::move(grid);
    costmap_frame_ = msg.header.frame_id;
    costmap_until_ = until;
  }

  bool slipping() const
  {
    return scans_.size() >= 5 && scans_.back().time - scans_.front().time >= 1.5 &&
           scans_.back().distance - scans_.front().distance > .04 &&
           scan_change(scans_.front().ranges, scans_.back().ranges) < .01;
  }

  void note_demand(const Twist & msg, double time)
  {
    const auto v = planar(msg);
    last_demand_ = {v.x, v.y};
    demand_yaw_ = v.yaw;
    const bool asks = v.speed() >= .02 || std::abs(v.yaw) >= .1;
    if (!asks || slide_ || !active_mission()) {want_since_.reset();}
    else if (!want_since_ || time >= nav_until_) {want_since_ = time;}
    nav_until_ = time + sensor_timeout_;
  }

  void event(const std::string & text)
  {
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
    String msg;
    msg.data = text;
    events_->publish(msg);
  }

  std::optional<Pose> depth_pose(int64_t ns)
  {
    if (depth_tf_ && depth_tf_->first == ns) {return depth_tf_->second;}
    const auto tf = transform(odom_, base_, ns);
    if (!tf) {
      if (!odom_pose_ || std::abs(odom_stamp_ - ns) > 80000000) {return {};}
      return odom_pose_;
    }
    const auto pose = pose_of(*tf);
    if (!pose.finite()) {return {};}
    if (ns) {depth_tf_ = std::make_pair(ns, pose);}
    return pose;
  }

  void on_guard(const PointCloud2 & msg)
  {
    const double time = steady(), until = expiry(msg.header, sensor_timeout_, time);
    const auto ns = stamp(msg.header);
    if (time >= until || msg.header.frame_id != base_ || ns <= guard_stamp_) {return;}
    const auto pose = depth_pose(ns);
    if (!pose) {return;}
    auto points = cloud_xy(msg, true);
    if (!points) {return;}
    register_points(*points, *pose);
    guard_points_ = std::move(*points);
    guard_stamp_ = ns;
    guard_until_ = until;
  }

  void on_drops(const PointCloud2 & msg)
  {
    const auto ns = stamp(msg.header);
    if (msg.header.frame_id != odom_ || ns <= drop_stamp_ || ns > now().nanoseconds() + 50000000) {return;}
    auto points = cloud_xy(msg, false);
    if (points && finite(*points)) {
      drop_points_ = std::move(*points);
      drop_stamp_ = ns;
    }
  }

  Points points_in_base(const Points & points) const {return odom_pose_ ? local(points, *odom_pose_) : Points{};}
  Points depth_points(double time) const {return time < guard_until_ ? points_in_base(guard_points_) : Points{};}
  Points recovery_points(double time) const
  {
    Points points = points_;
    const auto depth = depth_points(time);
    points.insert(points.end(), depth.begin(), depth.end());
    return points;
  }

  struct RecoveryMap {std::optional<Pose> pose; Points lethal; double margin;};
  RecoveryMap recovery_map(double time, double horizon)
  {
    if (time >= costmap_until_) {return {{}, {}, margin_};}
    const auto tf = transform(costmap_frame_, base_);
    if (!tf) {return {{}, {}, margin_};}
    const auto pose = pose_of(*tf);
    if (!pose.finite()) {return {{}, {}, margin_};}
    const double margin = margin_ + costmap_.resolution / std::sqrt(2.);
    return {pose, lethal_points(costmap_, pose, monitor_half().norm() + margin + horizon), margin};
  }

  void send(Twist cmd, bool recovery = false)
  {
    if (use_depth_ && moving(cmd)) {
      const auto points = depth_points(steady());
      const auto v = planar(cmd);
      const auto half = monitor_half();
      const double delay = age(guard_stamp_);
      double scale = swept_limit(points, v, half, terrain_, delay);
      if (scale) {scale = std::min(scale, wheel_swept_limit(points, v, wheels_, terrain_, delay));}
      scale = std::min(scale, drop_motion_limit(points_in_base(drop_points_), v, half.norm(), terrain_));
      if (scale < 1.) {cmd = scaled(cmd, scale);}
    }
    // Recovery and inspection can also call send directly. A refreshed retained
    // guard cannot stand in for current collision evidence.
    const double delivery = steady();
    if (forward_only_) {ForwardSource::clean_yaw(cmd.linear.x, cmd.angular.z);}
    if (forward_only_ && cmd.linear.x > 0. && delivery >= source_.until) {cmd = Twist{};}
    if (use_depth_ && (delivery >= collision_until_ || delivery >= guard_until_)) {cmd = Twist{};}
    // With only a forward depth camera, no backup or lateral escape can
    // substitute for looking at the travel corridor. Manual Layer 0 is separate.
    if (forward_only_ && (cmd.linear.x < 0. || cmd.linear.y != 0. || recovery)) {cmd = Twist{};}
    forwarding_ = moving(cmd);
    selected_->publish(cmd);
    if (recovery) {
      if (!forwarding_) {monitor_stop_.reset(); last_monitor_stop_.reset();}
      recovery_->publish(cmd);
    }
  }

  void on_monitored(const Twist & msg)
  {
    if (!slide_ || !forwarding_) {return;}
    if (moving(msg)) {monitor_stop_.reset(); last_monitor_stop_.reset(); return;}
    const double time = steady();
    if (!last_monitor_stop_ || time - *last_monitor_stop_ >= sensor_timeout_) {monitor_stop_ = time;}
    last_monitor_stop_ = time;
    if (monitor_stop_ && time - *monitor_stop_ >= .5) {
      vetoed_.push_back(slide_->heading);
      end("collision monitor veto");
    }
  }
  bool unvetoed(double heading) const
  {
    return std::none_of(vetoed_.begin(), vetoed_.end(), [&](double veto) {
        return std::abs(std::remainder(heading - veto, 2 * pi)) <= 7.5 * pi / 180;
      });
  }
  void end(const std::string & reason)
  {
    source_.until = -inf;
    if (reason == "teleop" || reason == "E-STOP" || reason == "drive unavailable" ||
      reason == "pause" || reason == "cancel" || reason == "new mission command" ||
      reason.rfind("mission ", 0) == 0) {backup_heading_.reset();}
    if (use_depth_) {cancel_view(reason, steady());}
    if (slide_) {
      slide_.reset();
      want_since_.reset();
      lethal_since_.reset();
      monitor_stop_.reset();
      last_monitor_stop_.reset();
      last_end_ = steady();
      send(Twist{}, true);
      event("escape ended: " + reason);
    } else if (forwarding_) {send(Twist{});}
  }
  std::string blocked(double time) const
  {
    if (estopped_ || operator_hold_) {return "operator or mission stop";}
    if (time >= drive_until_) {return "drive unavailable";}
    if (time < manual_until_) {return "teleop";}
    if (time >= scan_until_) {return "scan unavailable";}
    if (time >= odom_until_) {return "odometry unavailable";}
    if (use_depth_ && time >= collision_until_) {return "depth collision cloud expired";}
    if (use_depth_ && time >= guard_until_) {return "depth guard expired";}
    if (time >= footprint_until_) {return "costmap footprint unavailable";}
    if (managed_ && !active_mission()) {return "mission inactive";}
    if (managed_ && time >= mission_until_) {return "mission heartbeat expired";}
    return "";
  }

  void on_pilot(const TwistStamped & msg)
  {
    const double time = steady();
    const auto ns = stamp(msg.header);
    const bool valid = msg.header.frame_id == base_ && planar(msg.twist).finite() &&
      ns > 0 && ns <= now().nanoseconds();
    const bool support = !use_depth_ ||
      (time < floor_until_ && ForwardSource::observed(floor_, nominal_.y));
    if (!source_.accept(valid ? ns : 0, time, expiry(msg.header, pilot_timeout_, time),
        msg.twist.linear.x > 0., support)) {
      forward_requested(Twist{});
      return;
    }
    forward_requested(msg.twist);
  }

  void on_requested(const Twist & cmd)
  {
    if (steady() >= final_until_) {
      final_until_ = -inf;
      forward_requested(cmd);
    }
  }
  void on_final(const TwistStamped & msg)
  {
    const double time = steady(), until = expiry(msg.header, sensor_timeout_, time);
    if (time >= until || msg.header.frame_id != base_ || !precision_mission() || !blocked(time).empty()) {
      return;
    }
    final_until_ = until;
    forward_requested(msg.twist);
  }
  void clear_final()
  {
    if (final_until_ != -inf) {
      final_until_ = -inf;
      requested_->publish(Twist{});
    }
  }
  void forward_requested(const Twist & cmd)
  {
    if (!axis_) {requested_->publish(cmd); return;}
    const auto v = planar(cmd);
    Velocity limited;
    if (v.finite()) {
      if (!wheels_.empty()) {limited = limit_twist(v, wheels_);}
      else if (v.x && !v.y) {limited.x = v.x;}
      else if (v.y && !v.x) {limited.y = v.y;}
      else if (!v.x && !v.y) {limited.yaw = v.yaw;}
    }
    requested_->publish(twist(limited));
  }

  void on_smoothed(const Twist & msg)
  {
    if (slide_) {return;}
    const double time = steady();
    auto reason = blocked(time);
    auto cmd = msg;
    if (forward_only_) {ForwardSource::clean_yaw(cmd.linear.x, cmd.angular.z);}
    const auto v = planar(cmd);
    if (!v.finite()) {reason = "invalid velocity";}
    if (reason.empty() && forward_only_ && v.x > 0. && time >= source_.until) {
      reason = "pilot scan expired";
    }
    if (reason.empty() && !wheels_.empty()) {cmd = twist(limit_twist(v, wheels_));}
    else if (axis_ && int(bool(v.x)) + int(bool(v.y)) + int(bool(v.yaw)) > 1 && reason.empty()) {
      reason = "changing motion axis";
    }
    const bool requested = moving(cmd);
    const auto demand = reason.empty() ? cmd : Twist{};
    if (reason.empty()) {std::tie(cmd, reason) = apply_floor(cmd, steady());}
    if (requested && reason != block_reason_) {
      if (!reason.empty()) {event("autonomy held: " + reason);}
      block_reason_ = reason;
    }
    note_demand(demand, time);
    if (!forward_only_ && use_depth_ && blocked(time).empty() && v.finite() && tick_view(time)) {return;}
    send(reason.empty() ? cmd : Twist{});
  }

  void hold_behavior()
  {
    behavior_->publish(Twist{});
  }

  void on_backup_grid(const OccupancyGrid & msg)
  {
    backup_grid_until_ = -inf;
    const double time = steady(), until = expiry(msg.header, 2.5, time);
    const auto & q = msg.info.origin.orientation;
    if (time >= until || std::abs(q.x) + std::abs(q.y) + std::abs(q.z) +
      std::abs(std::abs(q.w) - 1.) > 1e-5) {return;}
    auto grid = grid_of(msg);
    if (!grid.valid()) {return;}
    backup_grid_ = std::move(grid);
    backup_grid_frame_ = msg.header.frame_id;
    backup_grid_until_ = until;
  }

  std::optional<bool> backup_clear(double time, double heading, double distance)
  {
    if (time >= std::min(costmap_until_, backup_grid_until_)) {return {};}
    bool clear = true;
    for (const auto & entry : {std::make_pair(&costmap_, costmap_frame_),
        std::make_pair(&backup_grid_, backup_grid_frame_)})
    {
      const auto tf = transform(entry.second, base_);
      if (!tf) {return {};}
      const auto checked = backup_grid_clear(*entry.first, pose_of(*tf), heading,
        distance, monitor_half(), margin_);
      if (!checked) {return {};}
      clear = clear && *checked;
    }
    const auto half = monitor_half();
    return clear && free_distance(recovery_points(time), heading, half, margin_, distance) >= distance - 1e-9 &&
           drop_distance(points_in_base(drop_points_), heading, half.norm() + sweep_padding, distance) >= distance - 1e-9;
  }

  void on_behavior(const Twist & msg)
  {
    const auto v = planar(msg);
    const double time = steady();
    if (!v.finite()) {backup_heading_.reset(); hold_behavior(); return;}
    if (v.x >= 0. || v.y || v.yaw) {
      backup_heading_.reset();
    }
    if (v.x < 0.) {
      if (!surround_ || time >= recovery_scan_until_) {hold_behavior(); return;}
      // A planar scan cannot clear a blind reverse of a below-scan hazard.
      // The depth-enabled path needs its registered guard and a usable map.
      if (v.y || v.yaw || slide_ || !blocked(time).empty() ||
        (use_depth_ && time >= guard_until_))
      {
        hold_behavior();
        return;
      }
      std::optional<double> heading;
      if (backup_heading_) {
        double desired = *backup_heading_ - odom_pose_->yaw;
        if (wheels_.empty() && axis_) {desired = std::round(desired / (pi / 2)) * (pi / 2);}
        const auto d = direction(desired);
        const auto projected = wheels_.empty() ? Velocity{d.x, d.y, 0.} : limit_twist({d.x, d.y, 0.}, wheels_);
        if (projected.speed() == 0.) {hold_behavior(); return;}
        const double h = std::atan2(projected.y, projected.x);
        const double remaining = std::max(.01, backup_distance_ -
          (odom_pose_->position - backup_start_).dot(direction(*backup_heading_)));
        const auto clear = backup_clear(time, h, remaining);
        if (!clear) {hold_behavior(); return;}
        if (*clear) {heading = h;}
        else {backup_heading_.reset();}
      }
      if (!heading) {
        for (double h : backup_headings_) {
          const auto clear = backup_clear(time, h, backup_distance_);
          if (!clear) {hold_behavior(); return;}
          if (*clear) {heading = h; break;}
        }
      }
      if (!heading) {hold_behavior(); return;}
      const auto [x, y] = direction(*heading);
      const double speed = -v.x;
      if (*heading != pi && !backup_heading_) {
        std::ostringstream text;
        text << "reverse blocked: backing " << std::fixed << std::setprecision(0) << *heading * (180 / pi) <<
          " deg instead";
        event(text.str());
      }
      if (!backup_heading_) {
        backup_heading_ = *heading + odom_pose_->yaw;
        backup_start_ = odom_pose_->position;
      }
      behavior_->publish(twist({std::abs(x) > 1e-9 ? speed * x : 0., std::abs(y) > 1e-9 ? speed * y : 0., 0.}));
      return;
    }
    behavior_->publish(msg);
  }

  void run_slide(double time)
  {
    const auto slide = *slide_;
    const double remaining = slide.distance - (odom_pose_->position - slide.start).norm();
    if (remaining <= 0. || time - slide.time >= timeout_) {
      end(remaining <= 0. ? "distance reached" : "timeout");
      return;
    }
    const auto half = monitor_half();
    const double h = slide.heading;
    if (free_distance(recovery_points(time), h, half, margin_, remaining, physical_half()) < remaining - 1e-9) {
      end("obstacle in remaining slide");
      return;
    }
    const auto map = recovery_map(time, remaining);
    if (mapped_distance(map.lethal, h, half, map.margin, remaining) < remaining - 1e-9) {
      end("mapped obstacle in remaining slide");
      return;
    }
    if (drop_distance(points_in_base(drop_points_), h, half.norm() + sweep_padding, remaining) < remaining - 1e-9) {
      end("drop in remaining slide");
      return;
    }
    const auto [x, y] = direction(h);
    auto [cmd, reason] = apply_floor(twist({std::abs(x) > 1e-9 ? speed_ * x : 0.,
          std::abs(y) > 1e-9 ? speed_ * y : 0., 0.}), time);
    if (!reason.empty()) {end(reason);}
    else {send(cmd, true);}
  }

  void tick()
  {
    update_footprint();
    const double time = steady();
    update_scan(time);
    if (time >= final_until_) {clear_final();}
    register_people(time);
    const auto block = blocked(time);
    if (time >= drive_until_) {drive_lost(); return;}
    if (!block.empty()) {
      end(block);
      want_since_.reset();
      lethal_since_.reset();
      return;
    }
    if (forward_only_) {return;}
    if (!active_mission() || time >= recovery_scan_until_ || !surround_) {
      if (use_depth_) {cancel_view("mission or scan coverage unavailable", time);}
      if (slide_) {end("mission or scan coverage unavailable");}
      if (!active_mission() || !surround_) {
        want_since_.reset();
        lethal_since_.reset();
      }
      return;
    }
    if (!slide_ && use_depth_ && tick_view(time)) {return;}
    if (slide_) {run_slide(time); return;}
    if (time - last_end_ < cooldown_) {return;}
    const bool still = odom_speed_ < .01 && std::abs(odom_yaw_rate_) < .03;
    const bool slip = want_since_ && !still && slipping();
    if (want_since_ && !still && !slip) {want_since_ = time;}
    const bool stuck = want_since_ && time < nav_until_ && time - *want_since_ > wedged_s_;
    const bool lethal = lethal_since_ && time < costmap_until_ && time - *lethal_since_ > lethal_s_;
    if (!stuck && !lethal) {return;}
    const std::string why = stuck ? (slip ? "wedged: wheel slip" : "wedged") : "start in lethal space";
    const auto drops = points_in_base(drop_points_), points = recovery_points(time);
    const auto map = recovery_map(time, .4);
    const auto half = monitor_half(), physical = physical_half();
    const double radius = half.norm() + sweep_padding;
    std::optional<Path> path;
    double want = distance_;
    if (!stuck && !axis_ && map.pose) {
      if (const auto cell = nearest_free(costmap_, *map.pose)) {
        const double h = cell->heading, need = std::clamp(cell->distance + .10, .15, .4);
        if (unvetoed(h) && free_distance(points, h, half, margin_, need, physical) >= need &&
          mapped_distance(map.lethal, h, half, map.margin, need) >= need &&
          drop_distance(drops, h, radius, need) >= need)
        {
          path = Path{h, need};
          want = need;
        }
      }
    }
    if (!path) {
      std::vector<double> angles;
      std::copy_if(recovery_headings_.begin(), recovery_headings_.end(), std::back_inserter(angles),
        [&](double h) {return unvetoed(h);});
      path = choose_heading(points, half, margin_, angles, physical, drops, radius, map.lethal, map.margin);
    }
    if (!path) {event(why + ", no free direction"); last_end_ = time; return;}
    const auto [h, reach] = *path;
    const double goal = std::min(want, reach);
    slide_ = Slide{time, h, goal, odom_pose_->position};
    lethal_since_.reset();
    std::ostringstream text;
    text << why << ": sliding " << std::fixed << std::setprecision(2) << goal << " m toward " <<
      std::setprecision(0) << h * (180 / pi) << " deg";
    event(text.str());
  }

  void setup_view();
  void on_camera(const CameraInfo & msg);
  void on_candidates(const PointCloud2 & msg);
  void on_objects(const PointCloud2 & msg);
  void on_collision(const PointCloud2 & msg);
  void on_arc(const nav_msgs::msg::Path & msg);
  void on_carrot(const PointStamped & msg);
  void on_local_grid(const OccupancyGrid & msg);
  void join_view(bool collision, const Header & header, Points points);
  std::optional<Points> arc_targets(double time);
  void lease(const Points & points);
  void cancel_view(const std::string & reason, double time, bool stop = true);
  bool view_exclusive(double time);
  bool tick_view(double time);

  tf2_ros::Buffer tf_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr footprint_timer_, tick_timer_;
  rclcpp::Publisher<Twist>::SharedPtr selected_, recovery_, requested_, behavior_;
  rclcpp::Publisher<PolygonStamped>::SharedPtr collision_footprint_;
  rclcpp::Publisher<String>::SharedPtr events_;
  rclcpp::Publisher<MovingPersonArray>::SharedPtr people_tracks_;
  rclcpp::Publisher<PointCloud2>::SharedPtr lease_;

  bool axis_, use_depth_, require_floor_;
  bool forward_only_ = false;
  ForwardSource source_;
  double pilot_timeout_;
  std::string base_, odom_, costmap_frame_;
  Wheels wheels_;
  XY nominal_, half_, swept_;
  double swept_corner_cut_;
  double padding_, margin_, wedged_s_, lethal_s_, speed_, distance_, timeout_, cooldown_,
    sensor_timeout_, unknown_limit_, odom_stamp_age_, mission_timeout_, backup_distance_{};
  TerrainConfig terrain_;
  std::vector<double> recovery_headings_, view_headings_, backup_headings_;
  std::optional<double> backup_heading_;
  XY backup_start_;
  Grid backup_grid_;
  std::string backup_grid_frame_;
  double backup_grid_until_ = -inf;

  std::optional<PolygonStamped> pending_footprint_;
  Points points_, guard_points_, drop_points_;
  Grid floor_, costmap_;
  int64_t scan_stamp_ = 0, floor_stamp_ = 0, guard_stamp_ = 0, drop_stamp_ = 0, odom_stamp_ = 0;
  double collision_until_ = -inf;
  int64_t collision_stamp_ = 0;
  double footprint_until_ = -inf, floor_until_ = -inf, guard_until_ = -inf,
    scan_until_ = -inf, recovery_scan_until_ = -inf, odom_until_ = -inf, costmap_until_ = -inf;
  bool surround_ = false, published_people_ = false;
  struct ScanSample {double time; std::vector<float> ranges; double distance;};
  std::deque<ScanSample> scans_;
  struct PendingScan {LaserScan scan; double until;};
  std::optional<PendingScan> pending_scan_, people_scan_;
  PeopleTracker people_;
  std::optional<Pose> odom_pose_;
  std::optional<std::pair<int64_t, Pose>> depth_tf_;
  double odom_speed_ = 0., odom_yaw_rate_ = 0., odom_distance_ = 0.;

  double drive_until_ = -inf, mission_until_ = -inf, manual_until_ = -inf, nav_until_ = -inf,
    final_until_ = -inf, last_end_ = -inf;
  std::string mission_, block_reason_;
  Json goal_;
  bool managed_ = false, await_active_ = false, operator_hold_ = false, estopped_ = false,
    goal_active_ = false, forwarding_ = false;
  XY last_demand_;
  double demand_yaw_{}, view_horizon_{};
  std::optional<double> want_since_, lethal_since_, monitor_stop_, last_monitor_stop_;
  struct Slide {double time, heading, distance; XY start;};
  std::optional<Slide> slide_;
  std::vector<double> vetoed_;

  double view_wait_{}, turn_speed_{}, voxel_{}, view_minimum_{}, monitor_timeout_{},
    fence_until_ = -inf, retry_ = -inf;
  int64_t cancel_stamp_ = 0;
  std::optional<CameraView> camera_;
  std::optional<double> blocked_at_;
  struct Snapshot {int64_t stamp; double until; Points full, candidates;};
  std::optional<Snapshot> snapshot_;
  std::array<std::deque<std::pair<int64_t, Points>>, 2> pending_;
  struct Arc {int64_t stamp; double until; Pose start; Points path;};
  std::optional<Arc> arc_;
  std::optional<std::pair<double, Grid>> local_grid_;
  std::deque<std::pair<int64_t, double>> carrots_;
  struct Inspection {
    Points targets;
    double side = 0.;
    bool lateral = false;
    double heading = 0.;
  };
  std::optional<Inspection> inspection_;
  // The depth producer owns vacancy. Pair loss and registration expiry cannot
  // withdraw occupancy; the latched complete snapshot also survives our restart.
  Points occupancy_;
  int64_t objects_stamp_ = 0;
};

void Escape::setup_view()
{
  view_wait_ = declare_parameter("reobserve_blocked_s", 2.5);
  turn_speed_ = declare_parameter("reobserve_turn_rad_s", .38);
  voxel_ = declare_parameter("reobserve_voxel", .05);
  view_minimum_ = declare_parameter("reobserve_min_range", .4);
  monitor_timeout_ = declare_parameter("reobserve_monitor_timeout", 1.);
  view_horizon_ = declare_parameter("reobserve_horizon", monitor_timeout_);
  if (std::min({view_wait_, turn_speed_, voxel_, view_minimum_, monitor_timeout_, view_horizon_}) <= 0.) {
    throw std::invalid_argument("positive re-observation parameters required");
  }
  if (declare_parameter("reobserve_rpp_arc", false)) {
    listen("/lookahead_collision_arc", 1, &Escape::on_arc);
    listen("/lookahead_point", 1, &Escape::on_carrot);
    listen("/local_costmap/costmap", 1, &Escape::on_local_grid);
  }
  lease_ = create_publisher<PointCloud2>("/depth/reobserve_request", 1);
  listen(declare_parameter<std::string>("reobserve_camera_info", "/camera/camera/depth/camera_info"),
    rclcpp::SensorDataQoS().keep_last(10), &Escape::on_camera);
  listen("/depth/collision", 1, &Escape::on_collision);
  listen("/depth/reobserve_candidates", 1, &Escape::on_candidates);
  listen("/depth/objects", rclcpp::QoS(1).transient_local(), &Escape::on_objects);
}

void Escape::on_objects(const PointCloud2 & msg)
{
  const auto ns = stamp(msg.header);
  if (msg.header.frame_id != odom_ || ns <= objects_stamp_ ||
    ns > now().nanoseconds() + 50000000) {return;}
  if (auto points = cloud_xy(msg, true)) {
    occupancy_ = std::move(*points);
    objects_stamp_ = ns;
  }
}

void Escape::on_camera(const CameraInfo & msg)
{
  const double fx = msg.k[0], cx = msg.k[2], right = double(msg.width) - 1 - cx;
  if (!std::isfinite(fx) || fx <= 0. || !(cx > 0. && right > 0.)) {return;}
  const auto tf = transform(base_, msg.header.frame_id, stamp(msg.header));
  if (!tf) {return;}
  const auto & q = tf->transform.rotation;
  const auto & t = tf->transform.translation;
  const XY forward{2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x)};
  const double horiz = forward.norm(), tangent = std::min(cx, right) / fx;
  const XY origin{t.x, t.y};
  if (origin.finite() && std::isfinite(tangent) && std::isfinite(horiz) && horiz > .1 && tangent > 0.) {
    camera_ = CameraView{origin, std::atan2(forward.y, forward.x),
      (view_minimum_ + voxel_) / horiz, .85 * tangent};
  }
}

void Escape::on_candidates(const PointCloud2 & msg)
{
  if (msg.header.frame_id != odom_) {return;}
  if (auto points = cloud_xy(msg, true)) {join_view(false, msg.header, std::move(*points));}
}

void Escape::on_collision(const PointCloud2 & msg)
{
  const auto ns = stamp(msg.header);
  const double time = steady(), until = expiry(msg.header, std::min(sensor_timeout_, monitor_timeout_), time);
  if (msg.header.frame_id != base_ || msg.height != 1 || ns <= collision_stamp_ || until <= time) {return;}
  const auto pose = depth_pose(ns);
  if (!pose) {return;}
  if (auto points = cloud_xy(msg, false); points && finite(*points)) {
    collision_until_ = until;
    collision_stamp_ = ns;
    register_points(*points, *pose);
    join_view(true, msg.header, std::move(*points));
  }
}

void Escape::on_arc(const nav_msgs::msg::Path & msg)
{
  const double time = steady(), until = expiry(msg.header, sensor_timeout_, time);
  arc_.reset();
  if (msg.header.frame_id != odom_ || msg.poses.empty() || msg.poses.size() > 32 || until <= time) {return;}
  const auto ns = stamp(msg.header);
  const auto start = depth_pose(ns);
  if (!start) {return;}
  Points points;
  for (const auto & p : msg.poses) {points.push_back({p.pose.position.x, p.pose.position.y});}
  if (finite(points)) {arc_ = Arc{ns, until, *start, std::move(points)};}
}

void Escape::on_carrot(const PointStamped & msg)
{
  const XY p{msg.point.x, msg.point.y};
  if (msg.header.frame_id != base_ || !p.finite()) {return;}
  const double chord = p.dot(p);
  carrots_.emplace_back(stamp(msg.header), chord > .001 ? 2 * p.y / chord : 0.);
  if (carrots_.size() > 6) {carrots_.pop_front();}
}

void Escape::on_local_grid(const OccupancyGrid & msg)
{
  const double time = steady(), until = expiry(msg.header, .8, time);
  local_grid_.reset();
  const auto & q = msg.info.origin.orientation;
  if (msg.header.frame_id != odom_ || until <= time || std::abs(q.x) + std::abs(q.y) +
    std::abs(q.z) + std::abs(std::abs(q.w) - 1.) > 1e-5) {return;}
  auto grid = grid_of(msg);
  if (grid.valid()) {local_grid_ = std::make_pair(until, std::move(grid));}
}

void Escape::join_view(bool collision, const Header & header, Points points)
{
  const auto ns = stamp(header);
  const double time = steady(), until = expiry(header, sensor_timeout_, time);
  if (until <= time || (snapshot_ && ns <= snapshot_->stamp)) {return;}
  // Before the retained snapshot arrives, even an unmatched measured cloud
  // establishes occupancy. An empty cloud never establishes vacancy.
  if (collision && !objects_stamp_) {
    const auto known = cells(occupancy_, voxel_);
    const auto added = in_cells(points, known, voxel_, false);
    occupancy_.insert(occupancy_.end(), added.begin(), added.end());
  }
  auto & queue = pending_[collision];
  queue.emplace_back(ns, std::move(points));
  if (queue.size() > 4) {queue.pop_front();}
  const auto & other = pending_[!collision];
  const auto pair = std::find_if(other.rbegin(), other.rend(), [&](const auto & item) {return item.first == ns;});
  if (pair != other.rend()) {
    const auto & same = queue.back().second, & opposite = pair->second;
    auto full = collision ? same : opposite;
    const auto & candidates = collision ? opposite : same;
    full.insert(full.end(), candidates.begin(), candidates.end());
    snapshot_ = Snapshot{ns, until, std::move(full), candidates};
  }
}

std::optional<Points> Escape::arc_targets(double time)
{
  if (!arc_ || !local_grid_ || time >= std::min(arc_->until, local_grid_->first)) {return {};}
  const auto carrot = std::find_if(carrots_.rbegin(), carrots_.rend(),
      [&](const auto & item) {return item.first == arc_->stamp;});
  if (carrot == carrots_.rend()) {return {};}
  auto laser = points_;
  register_points(laser, *odom_pose_);
  return projected_blockers(arc_->path, carrot->second, arc_->start, local_grid_->second, half_,
    monitor_half() + XY{margin_, margin_}, snapshot_->full, snapshot_->candidates, laser, voxel_);
}

void Escape::lease(const Points & points)
{
  PointCloud2 msg;
  msg.header.stamp = now();
  msg.header.frame_id = odom_;
  msg.height = 1;
  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2Fields(3, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32,
    "z", 1, PointField::FLOAT32);
  modifier.resize(points.size());
  if (!points.empty()) {
    sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y");
    for (auto p : points) {
      *x = float(p.x);
      *y = float(p.y);
      ++x;
      ++y;
    }
  }
  lease_->publish(msg);
}

void Escape::cancel_view(const std::string & reason, double time, bool stop)
{
  (void)time;
  blocked_at_.reset();
  if (!inspection_) {return;}
  inspection_.reset();
  if (stop) {send(Twist{}, true);}
  event("memory re-observation ended: " + reason);
}

bool Escape::view_exclusive(double time)
{
  (void)time;
  // Inspection never owns the command stream. Accept each new navigation
  // demand immediately and reroute only while it intersects unresolved memory.
  return false;
}

bool Escape::tick_view(double time)
{
  if (!odom_pose_ ||
      !goal_active_ || time >= nav_until_ || last_demand_.norm() < .01) {
    cancel_view("fresh navigation or observations unavailable",time,false);
    return false;
  }
  const auto pose = *odom_pose_;
  const auto guard = depth_points(time);
  if (!objects_stamp_) {
    auto seen = snapshot_ ? snapshot_->full : Points{};
    if (!snapshot_) {for (auto p : guard) {seen.push_back(pose.world(p));}}
    const auto added = in_cells(seen, cells(occupancy_, voxel_), voxel_, false);
    occupancy_.insert(occupancy_.end(), added.begin(), added.end());
  }
  const auto & full = occupancy_;
  const auto & candidates = occupancy_;
  const auto half = monitor_half();
  // Floor, wheel, drop, swept limits and the collision monitor still apply.
  const auto scene = local(full,pose);
  const Velocity demand{last_demand_.x, last_demand_.y, demand_yaw_};
  // A committed straight sidestep must reach the same voxel clearance
  // that selected it. Early handover left the corner in the next partial
  // depth image. Accept a changed heading or a new arc immediately.
  const double heading = std::atan2(demand.y,demand.x);
  const bool finishing = inspection_ && inspection_->lateral &&
    std::cos(heading-inspection_->heading) > .99 && std::abs(demand.yaw) < .01;
  if (!finishing && clears_memory(scene,demand,half_,half,margin_,view_horizon_)) {
    cancel_view("commanded arc clears memory",time,false);
    return false;
  }
  if (inspection_) {
    inspection_->targets=in_cells(inspection_->targets,cells(full,voxel_),voxel_);
    if (inspection_->targets.empty()) {cancel_view("observed occupancy changed",time,false);}
  }
  // Only memory on the demanded corridor can initiate a detour. Keep all live
  // and retained obstacles in the clearance search, on either face.
  const auto lookahead = last_demand_*(inspection_lead/(.30*last_demand_.norm()));
  auto targets = memory_blockers(full,candidates,pose,points_,half,margin_,voxel_,lookahead);
  if (targets.empty() && !inspection_) {
    cancel_view("navigation clears unresolved occupancy",time,false);
    return false;
  }
  auto points = points_;
  points.insert(points.end(),scene.begin(),scene.end());
  points.insert(points.end(),guard.begin(),guard.end());
  double side = inspection_ ? inspection_->side : 0.;
  bool lateral = inspection_ && inspection_->lateral;
  const double turn = std::abs(demand_yaw_)*view_horizon_*half.norm() > margin_ ? demand_yaw_ : 0.;
  const auto velocity = flowing_view(points,last_demand_,half,margin_+voxel_,wheels_,side,lateral,voxel_,turn);
  if (!velocity) {
    if (inspection_) {inspection_->lateral=lateral;}
    // A clear demand passes immediately, including a new lateral goal. An
    // enclosed scene has no moving detour: keep its unresolved occupancy and
    // enforce separation here even when registration cannot support the guard.
    if (SlideGeometry(points,half,margin_,inspection_lead).free(
        std::atan2(last_demand_.y,last_demand_.x),{},true) >= inspection_lead-1.e-6) {
      cancel_view("navigation clears unresolved occupancy",time,false);
      return false;
    }
    send(Twist{},true);
    return true;
  }
  auto [cmd, reason] = apply_floor(twist(*velocity),time);
  if (!reason.empty()) {
    send(Twist{},true);
    return true;
  }
  if (!inspection_) {event("re-observing memory along a moving detour");}
  if (targets.empty() && inspection_) {targets=inspection_->targets;}
  inspection_ = Inspection{std::move(targets),side,lateral,heading};
  send(cmd,true);
  return true;
}

int run_selector(int argc, char ** argv, bool backup)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Escape>(backup));
  rclcpp::shutdown();
  return 0;
}

}  // namespace rover_autonomy::recovery
