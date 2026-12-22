#include "depth_pipeline.hpp"
#include "depth_occlusion.hpp"
#include "depth_pose.hpp"
#include "depth_trace.hpp"

#include <algorithm>
#include <chrono>
#include <ctime>
#include <iterator>
#include <map>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rover_interfaces/msg/wheel_states.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace rover_autonomy::depth {
namespace {
using Header = std_msgs::msg::Header;
using ImageMsg = sensor_msgs::msg::Image;
using CameraInfo = sensor_msgs::msg::CameraInfo;
using LaserScan = sensor_msgs::msg::LaserScan;
using PointCloud = sensor_msgs::msg::PointCloud2;
using PointField = sensor_msgs::msg::PointField;
using OccupancyGrid = nav_msgs::msg::OccupancyGrid;
using Odometry = nav_msgs::msg::Odometry;
using String = std_msgs::msg::String;
using Json = nlohmann::json;
using SteadyClock = std::chrono::steady_clock;
using TimePoint = SteadyClock::time_point;

constexpr size_t info_history = 4;
constexpr size_t pending_images = 2;
constexpr double preview_period = .25;
constexpr size_t preview_points = 2400;

int64_t stamp_ns(const Header & h)
{
  return int64_t(h.stamp.sec)*1000000000+h.stamp.nanosec;
}

Header header(const std::string & frame, const builtin_interfaces::msg::Time & stamp)
{
  Header h;
  h.frame_id = frame;
  h.stamp = stamp;
  return h;
}

double wall_s(TimePoint a, TimePoint b)
{
  return std::chrono::duration<double>(a-b).count();
}

double thread_s()
{
#ifdef CLOCK_THREAD_CPUTIME_ID
  timespec time{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID,&time);
  return time.tv_sec+time.tv_nsec*1e-9;
#else
  return double(std::clock())/CLOCKS_PER_SEC;
#endif
}

double rounded(double value, double precision = 100.)
{
  return std::nearbyint(precision*value)/precision;
}

std::vector<PointField> xyz_fields()
{
  const std::array<std::string,3> names{"x","y","z"};
  std::vector<PointField> fields(3);
  for (size_t i = 0; i < fields.size(); ++i) {
    fields[i].name = names[i];
    fields[i].offset = 4*i;
    fields[i].datatype = PointField::FLOAT32;
    fields[i].count = 1;
  }
  return fields;
}

PointCloud cloud(const Header & h, const Locations & points, double z)
{
  static const auto fields = xyz_fields();
  PointCloud msg;
  msg.header = h;
  msg.height = 1;
  msg.width = points.size();
  msg.fields = fields;
  msg.point_step = 12;
  msg.row_step = msg.width*msg.point_step;
  msg.is_dense = true;
  msg.data.resize(msg.row_step);
  for (size_t i = 0; i < points.size(); ++i) {
    const std::array<float,3> xyz{float(points[i].x()),float(points[i].y()),float(z)};
    std::memcpy(msg.data.data()+12*i,xyz.data(),12);
  }
  return msg;
}

Locations centers(const Keys & keys, double voxel)
{
  Locations points;
  points.reserve(keys.size());
  for (const auto & k : keys) {points.push_back(centre(k,voxel));}
  return points;
}

Locations active(const KeyedCloud & points, const Keys & exclusions)
{
  if (exclusions.empty()) {return points.points;}
  Locations result;
  for (size_t i = 0; i < points.points.size(); ++i) {
    if (!exclusions.count(points.keys[i])) {result.push_back(points.points[i]);}
  }
  return result;
}

Eigen::Quaterniond quaternion(const geometry_msgs::msg::Quaternion & q)
{
  return {q.w,q.x,q.y,q.z};
}

std::string base64(const std::vector<uint8_t> & bytes)
{
  static constexpr char alphabet[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string result;
  result.reserve(4*((bytes.size()+2)/3));
  for (size_t i = 0; i < bytes.size(); i += 3) {
    const uint32_t block = (uint32_t(bytes[i])<<16) |
      (i+1 < bytes.size() ? uint32_t(bytes[i+1])<<8 : 0) |
      (i+2 < bytes.size() ? bytes[i+2] : 0);
    result.push_back(alphabet[(block>>18)&63]);
    result.push_back(alphabet[(block>>12)&63]);
    result.push_back(i+1 < bytes.size() ? alphabet[(block>>6)&63] : '=');
    result.push_back(i+2 < bytes.size() ? alphabet[block&63] : '=');
  }
  return result;
}
}  // namespace

class DepthNode : public rclcpp::Node {
public:
  DepthNode()
  : Node("depth_obstacles"), tf_(get_clock(),tf2::durationFromSec(5.))
  {
    Config cfg;
    cfg.configure([&](const char * key, auto value) {return declare_parameter(key,value);});
    base_frame_ = declare_parameter<std::string>("base_frame","base_link");
    odom_frame_ = declare_parameter<std::string>("retention_frame","odom");
    laser_frame_ = declare_parameter<std::string>("laser_frame","laser");
    const auto depth_topic = declare_parameter<std::string>("depth_topic","/camera/camera/depth/image_rect_raw");
    const auto info_topic = declare_parameter<std::string>("info_topic","/camera/camera/depth/camera_info");
    const double rate = declare_parameter("process_hz",10.);
    scale_ = declare_parameter("depth_scale",.001);
    chassis_frame_ = declare_parameter<std::string>("chassis_frame","chassis_link");
    const auto wheels = Json::parse(declare_parameter<std::string>("self_wheels_json",self_wheels_json));
    self_geometry_.radius = declare_parameter("self_tyre_radius",self_tyre_radius);
    self_geometry_.half_width = .5*declare_parameter("self_tyre_width",self_tyre_width);
    self_geometry_.module_radius = declare_parameter("self_module_radius",self_module_radius);
    const double steering_age = declare_parameter("self_steering_max_age_s",self_steering_max_age_s);
    if (!wheels.is_array() || wheels.size() != 4 ||
        !(self_geometry_.radius > 0. && self_geometry_.half_width > 0. &&
        self_geometry_.module_radius > 0. && steering_age > 0.) ||
        !std::isfinite(self_geometry_.radius+self_geometry_.half_width+self_geometry_.module_radius+steering_age)) {
      throw std::invalid_argument("invalid depth occlusion geometry");
    }
    steering_max_age_ = int64_t(steering_age*1.e9);
    for (const auto & w : wheels) {
      self_geometry_.wheels.push_back({w.at(0).get<std::string>(),w.at(1).get<double>(),
        w.at(2).get<double>(),w.at(3).get<double>(),w.at(4).get<double>(),w.at(5).get<double>()});
      const auto & v = self_geometry_.wheels.back();
      if (!std::isfinite(v.x+v.y+v.offset+v.min_deg+v.max_deg) ||
          v.min_deg > v.max_deg || v.max_deg-v.min_deg > 360.) {
        throw std::invalid_argument("invalid wheel geometry or steering limits");
      }
    }
    const auto footprint = declare_parameter("hold_footprint_half",std::vector<double>{0.,0.});
    if (!(rate > 0 && std::isfinite(rate) && scale_ > 0 && std::isfinite(scale_)) ||
        footprint.size() != 2) {
      throw std::invalid_argument("invalid depth rate, scale or footprint");
    }
    period_ = 1./rate;
    pipeline_ = std::make_unique<Pipeline>(cfg,declare_parameter("obstacle_confirm_frames",3),
      XY(footprint[0],footprint[1]));
    // Do not queue fresh poses behind a missing UDP fragment. Static mounts
    // still use transient reliable QoS. The capture stamp must still match.
    listener_ = std::make_unique<tf2_ros::TransformListener>(
      tf_,this,true,rclcpp::SensorDataQoS().keep_last(100));
    publish_mount();

    const auto input = rclcpp::SensorDataQoS().keep_last(10);
    const rclcpp::SensorDataQoS sensor;
    const auto retained = rclcpp::QoS(1).transient_local();
    patch_ = create_publisher<OccupancyGrid>("/depth/floor_support",1);
    obstacles_ = create_publisher<PointCloud>("/depth/obstacles",5);
    low_marks_ = create_publisher<PointCloud>("/depth/low_marks",5);
    guard_ = create_publisher<PointCloud>("/depth/guard",5);
    motion_ = create_publisher<PointCloud>("/depth/motion_samples",sensor);
    collision_ = create_publisher<PointCloud>("/depth/collision",1);
    candidates_ = create_publisher<PointCloud>("/depth/reobserve_candidates",1);
    objects_ = create_publisher<PointCloud>("/depth/objects",retained);
    drops_ = create_publisher<PointCloud>("/depth/drop_lips",retained);
    floor_ = create_publisher<PointCloud>("/depth/floor",5);
    clear_ = create_publisher<PointCloud>("/depth/clear",5);
    caution_ = create_publisher<PointCloud>("/depth/terrain_caution",sensor);
    preview_ = create_publisher<String>("/rover/depth_view",sensor);
    status_ = create_publisher<String>("/rover/depth_status",5);
    sample_ = create_publisher<ImageMsg>("/rover/depth_sample/image",sensor);
    sample_info_ = create_publisher<CameraInfo>("/rover/depth_sample/camera_info",sensor);
    drops_->publish(cloud(header(odom_frame_,now()),{},0.));

    depth_sub_ = create_subscription<ImageMsg>(depth_topic,rclcpp::SensorDataQoS().keep_last(1),
      [this](ImageMsg::ConstSharedPtr msg) {on_image(std::move(msg));});
    info_sub_ = create_subscription<CameraInfo>(info_topic,rclcpp::SensorDataQoS().keep_last(info_history),
      [this](CameraInfo::ConstSharedPtr msg) {
        const auto stamp = stamp_ns(msg->header);
        infos_[stamp] = std::move(msg);
        if (infos_.size() > info_history) {infos_.erase(infos_.begin());}
        if (pending_.count(stamp)) {try_frame();}
      });
    odom_sub_ = create_subscription<Odometry>("/odometry/local",input,[this](const Odometry & msg) {
      if (msg.header.frame_id == odom_frame_ && msg.child_frame_id == base_frame_) {
        const auto & p = msg.pose.pose.position;
        const auto q = quaternion(msg.pose.pose.orientation);
        if (std::abs(q.squaredNorm()-1.) > .01 || !q.coeffs().allFinite()) {return;}
        poses_.update(stamp_ns(msg.header),{q.normalized().toRotationMatrix(),XYZ(p.x,p.y,p.z)});
        const auto & angular = msg.twist.twist.angular;
        pipeline_->memory().add_yaw(stamp_ns(msg.header)*1.e-9,quaternion(msg.pose.pose.orientation),
          angular.y,angular.z);
        try_frame();
      }
    });
    scan_sub_ = create_subscription<LaserScan>("/scan_upright",input,
      [this](const LaserScan & msg) {on_scan(msg);});
    drive_sub_ = create_subscription<String>("/rover/drive_status",rclcpp::QoS(1),
      [this](const String & msg) {on_drive(msg);});
    wheels_sub_ = create_subscription<rover_interfaces::msg::WheelStates>("/rover/wheel_states",input,
      [this](const rover_interfaces::msg::WheelStates & msg) {
        if (!drive_healthy_ || msg.wheels.size() != self_geometry_.wheels.size()) {return;}
        SteeringDegrees angles{},rates{};
        for (size_t i = 0; i < self_geometry_.wheels.size(); ++i) {
          const auto wheel = std::find_if(msg.wheels.begin(),msg.wheels.end(),[&](const auto & w) {
            return w.name == self_geometry_.wheels[i].name;
          });
          if (wheel == msg.wheels.end() || wheel->hardware_error ||
              !std::isfinite(wheel->steer) || !std::isfinite(wheel->steer_rate)) {steering_.clear(); return;}
          angles[i] = wheel->steer*180/pi; rates[i] = wheel->steer_rate*180/pi;
        }
        steering_.update(stamp_ns(msg.header),angles,rates);
      });
    reobserve_sub_ = create_subscription<PointCloud>("/depth/reobserve_request",1,
      [this](const PointCloud & msg) {on_reobserve(msg);});
    memory_timer_ = rclcpp::create_timer(this,get_clock(),rclcpp::Duration::from_seconds(.05),
      [this]() {if (!try_frame()) {update_memory(false);}});
    status_timer_ = rclcpp::create_timer(this,get_clock(),rclcpp::Duration::from_seconds(1.),
      [this]() {report();});
    RCLCPP_INFO(get_logger(),"Depth obstacles from %s, backend %s",depth_topic.c_str(),pipeline_->backend());
  }

private:
  struct Pending {
    ImageMsg::ConstSharedPtr msg;
    TimePoint received;
  };

  std::unique_ptr<Pipeline> pipeline_;
  tf2_ros::Buffer tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> mount_;
  std::string base_frame_, odom_frame_, laser_frame_, error_;
  std::string chassis_frame_;
  SelfGeometry self_geometry_;
  SteeringHistory steering_;
  PoseHistory poses_;
  bool drive_healthy_ = false;
  int64_t steering_max_age_;
  double period_, scale_;
  int64_t last_image_ = 0, guard_stamp_ = 0;
  int frames_ = 0;
  int stale_inputs_ = 0, superseded_inputs_ = 0, tf_lookup_misses_ = 0;
  std::optional<double> latest_input_age_ms_;
  double snapshot_time_ = -infinity;
  std::optional<TimePoint> preview_at_, sample_at_;
  int64_t last_capture_ = 0;
  std::optional<TimePoint> next_frame_;
  ReobservationLease reobserve_;
  Locations last_drops_;
  Json stats_ = Json::object();
  std::map<int64_t,Pending> pending_;
  std::map<int64_t,CameraInfo::ConstSharedPtr> infos_;
  rclcpp::Subscription<ImageMsg>::SharedPtr depth_sub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<String>::SharedPtr drive_sub_;
  rclcpp::Subscription<rover_interfaces::msg::WheelStates>::SharedPtr wheels_sub_;
  rclcpp::Subscription<PointCloud>::SharedPtr reobserve_sub_;
  rclcpp::Publisher<PointCloud>::SharedPtr obstacles_, low_marks_, guard_, collision_, motion_, candidates_, objects_,
    drops_, floor_, clear_, caution_;
  rclcpp::Publisher<OccupancyGrid>::SharedPtr patch_;
  rclcpp::Publisher<String>::SharedPtr preview_, status_;
  rclcpp::Publisher<ImageMsg>::SharedPtr sample_;
  rclcpp::Publisher<CameraInfo>::SharedPtr sample_info_;
  rclcpp::TimerBase::SharedPtr memory_timer_, status_timer_;

  const Config & cfg() const {return pipeline_->config();}

  SelfOcclusion self(const Pose & sensor, int64_t stamp) const
  {
    const auto held = steering_.held(stamp,steering_max_age_,self_steering_lag_s,self_steering_accel_deg_s2);
    return held ? self_geometry_.model(sensor,*held) : self_geometry_.model(sensor,std::nullopt);
  }

  void publish_mount()
  {
    const auto parent = declare_parameter<std::string>("parent_frame","chassis_link");
    const auto child = declare_parameter<std::string>("frame_id","camera_link");
    const auto xyz = declare_parameter("mount_xyz",std::vector<double>{.21,0.,0.});
    const auto rpy = declare_parameter("mount_rpy_deg",std::vector<double>{0.,0.,0.});
    if (xyz.size() != 3 || rpy.size() != 3) {throw std::invalid_argument("invalid camera mount");}
    const Eigen::Quaterniond orientation =
      Eigen::AngleAxisd(radians(rpy[2]),XYZ::UnitZ()) *
      Eigen::AngleAxisd(radians(rpy[1]),XYZ::UnitY()) *
      Eigen::AngleAxisd(radians(rpy[0]),XYZ::UnitX());
    geometry_msgs::msg::TransformStamped msg;
    msg.header = header(parent,now());
    msg.child_frame_id = child;
    msg.transform.translation.x = xyz[0];
    msg.transform.translation.y = xyz[1];
    msg.transform.translation.z = xyz[2];
    msg.transform.rotation.x = orientation.x();
    msg.transform.rotation.y = orientation.y();
    msg.transform.rotation.z = orientation.z();
    msg.transform.rotation.w = orientation.w();
    mount_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
    mount_->sendTransform(msg);
  }

  std::optional<Pose> lookup(const std::string & target,const std::string & source,int64_t stamp,
    Header * actual = nullptr) const
  {
    try {
      const auto msg = tf_.lookupTransform(target,source,tf2::TimePoint{std::chrono::nanoseconds(stamp)});
      const auto & tf = msg.transform;
      Pose pose{quaternion(tf.rotation).toRotationMatrix(),
        XYZ(tf.translation.x,tf.translation.y,tf.translation.z)};
      if (!pose.rotation.allFinite() || !pose.translation.allFinite()) {return {};}
      if (actual) {*actual = msg.header;}
      return pose;
    } catch (const tf2::TransformException &) {
      return {};
    }
  }

  void on_image(ImageMsg::ConstSharedPtr msg)
  {
    const auto received = SteadyClock::now();
    const auto stamp = stamp_ns(msg->header);
    const double age = (now().nanoseconds()-stamp)*1.e-9;
    latest_input_age_ms_ = stamp ? std::optional<double>(age*1000.) : std::nullopt;
    if (!stamp || !(age >= -.05 && age < capture_max_age)) {
      ++stale_inputs_;
      error_ = "stale camera capture";
      return;
    }
    if (stamp <= last_image_) {return;}
    last_image_ = stamp;
    pending_.emplace(stamp,Pending{std::move(msg),received});
    if (pending_.size() > pending_images) {
      pending_.erase(pending_.begin());
      ++superseded_inputs_;
    }
    try_frame();
  }

  bool try_frame()
  {
    if (pending_.empty()) {return false;}
    const auto time = SteadyClock::now();
    const auto now_ns = now().nanoseconds();
    const auto first_fresh = pending_.upper_bound(now_ns-int64_t(capture_max_age*1.e9));
    if (first_fresh != pending_.begin()) {
      pending_.erase(pending_.begin(),first_fresh);
      error_ = "capture expired before processing";
    }
    if (next_frame_ && time < *next_frame_) {return false;}
    // Prefer the newest ready exposure. The previous image bridges a late
    // TF or CameraInfo sample without allowing a backlog to drain in bursts.
    for (auto it = pending_.rbegin(); it != pending_.rend(); ++it) {
      const auto stamp = it->first;
      if ((stamp-now_ns)*1.e-9 > .05) {continue;}
      const auto calibration = infos_.find(stamp);
      if (calibration == infos_.end()) {
        error_ = "awaiting native camera info";
        continue;
      }
      const auto msg = it->second.msg;
      const auto & info = *calibration->second;
      const Intrinsics k{info.k[0],info.k[4],info.k[2],info.k[5]};
      const bool floating = msg->encoding == "32FC1";
      const Image data{std::shared_ptr<const uint8_t>(msg,msg->data.data()),int(msg->width),int(msg->height),
        msg->step,floating,bool(msg->is_bigendian),floating ? 1. : scale_};
      const auto reject = [&](const std::string & reason) {
        error_ = reason;
        pending_.erase(std::prev(it.base()));
        pipeline_->reset_confirmation();
        return false;
      };
      if (msg->width != info.width || msg->height != info.height ||
          msg->header.frame_id != info.header.frame_id || !k.valid()) {
        return reject("depth calibration mismatch");
      }
      if (!floating && msg->encoding != "16UC1") {return reject("unsupported encoding " + msg->encoding);}
      if (!data.valid(msg->data.size())) {return reject("invalid depth image size or row stride");}
      const auto camera = lookup(base_frame_,msg->header.frame_id,stamp);
      const auto base = poses_.at(stamp);
      const auto chassis = lookup(chassis_frame_,msg->header.frame_id,stamp);
      if (!camera || !base || !chassis) {
        ++tf_lookup_misses_;
        error_ = !base ? "awaiting capture odometry" :
          (!chassis ? "awaiting camera mount" : "awaiting capture-time camera transform");
        continue;
      }
      const auto wait = [](double seconds) {
        return std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<double>(seconds));
      };
      next_frame_ = next_frame_ ? std::max(*next_frame_+wait(period_),time+wait(.2*period_)) :
        time+wait(.2*period_);
      process(it->second,{stamp*1.e-9,data,k,*camera,*base,
        self(*chassis,stamp),stamp},stamp);
      if (stamp != pending_.begin()->first) {++superseded_inputs_;}
      pending_.erase(pending_.begin(),it.base());
      update_memory(true);
      if ((!sample_at_ || wall_s(time,*sample_at_) >= .5) && sample_->get_subscription_count()) {
        publish_sample(*msg,data,k);
        sample_at_ = time;
      }
      return true;
    }
    return false;
  }

  void on_scan(const LaserScan & msg)
  {
    const auto stamp = stamp_ns(msg.header);
    const double age = (now().nanoseconds()-stamp)*1.e-9;
    if (!stamp || age < -.05 || age >= capture_max_age || msg.header.frame_id.empty()) {return;}
    const auto base = poses_.at(stamp);
    const auto local = lookup(base_frame_,msg.header.frame_id,stamp);
    const auto chassis = lookup(chassis_frame_,msg.header.frame_id,stamp);
    if (base && local && chassis) {
      const Pose pose{base->rotation*local->rotation,base->world(local->translation)};
      pipeline_->memory().clear_scan({stamp*1.e-9,msg.angle_min,msg.angle_increment,msg.range_min,
        msg.range_max,msg.ranges,pose,self(*chassis,stamp),stamp});
    }
  }

  void on_drive(const String & msg)
  {
    const auto status = Json::parse(msg.data,nullptr,false);
    if (!status.is_object() || status.value("ready",Json{}) != Json(true) ||
        status.value("bus_failures",Json{}) != Json(0)) {drive_healthy_ = false; steering_.clear(); return;}
    drive_healthy_ = true;
    const auto angles = status.value("steer_deg",Json{}), write = status.value("wheel_write",Json{});
    if (!angles.is_object() || !write.is_object()) {steering_.clear(); return;}
    const auto stamp = write.value("stamp_ns",Json{});
    if (!stamp.is_number_integer() || stamp.get<int64_t>() <= 0) {steering_.clear(); return;}
    SteeringDegrees degrees{};
    for (size_t i = 0; i < self_geometry_.wheels.size(); ++i) {
      const auto angle = angles.value(self_geometry_.wheels[i].name,Json{});
      if (!angle.is_number() || !std::isfinite(angle.get<double>())) {steering_.clear(); return;}
      degrees[i] = angle.get<double>();
    }
    steering_.update(stamp.get<int64_t>(),degrees);
  }

  void on_reobserve(const PointCloud & msg)
  {
    static const auto fields = xyz_fields();
    const double stamp = stamp_ns(msg.header)*1.e-9, age = now().nanoseconds()*1.e-9-stamp;
    if (msg.header.frame_id != odom_frame_ || !(age >= -.05 && age < reobserve_duration) ||
        msg.fields != fields || msg.is_bigendian || msg.height != 1 || msg.point_step != 12 ||
        12*size_t(msg.width) != msg.row_step || msg.data.size() != msg.row_step) {
      return;
    }
    Keys keys;
    for (size_t i = 0; i < msg.width; ++i) {
      std::array<float,3> xyz;
      std::memcpy(xyz.data(),msg.data.data()+12*i,12);
      const Eigen::Vector2f xy(xyz[0],xyz[1]);
      const Eigen::Vector2f bins = xy/float(cfg().voxel);
      if (!bins.allFinite() || bins.cwiseAbs().maxCoeff() >= float(INT64_MAX)) {return;}
      const Key key{floor_index(bins.x()),floor_index(bins.y())};
      if ((xy.cast<double>()-centre(key,cfg().voxel)).cwiseAbs().maxCoeff() > 1.e-4) {return;}
      keys.insert(key);
    }
    reobserve_.request(stamp,keys);
  }

  void publish_guard(const Header & h, const Locations & points)
  {
    const auto stamp = stamp_ns(h);
    if (stamp > guard_stamp_) {
      guard_->publish(cloud(h,points,cfg().mark_height));
      guard_stamp_ = stamp;
    }
  }

  void refresh_guard(int64_t time)
  {
    const double interval = std::min(period_,capture_max_age/2)*1.e9;
    if (time-guard_stamp_ < interval) {return;}
    const auto latest = poses_.latest();
    if (!latest) {return;}
    const auto & [stamp,pose] = *latest;
    if (time-stamp >= 0 && (time-stamp)*1.e-9 < capture_max_age/2 &&
        stamp-guard_stamp_ >= interval) {
      publish_guard(header(base_frame_,rclcpp::Time(stamp)),pipeline_->memory().clouds(false,pose).braking.points);
    }
  }

  void update_memory(bool updated)
  {
    const auto t = now();
    const auto ns = t.nanoseconds();
    const double s = ns*1.e-9;
    auto & memory = pipeline_->memory();
    memory.expire(s);
    const auto delayed = ns-int64_t(capture_max_age*1.e9);
    if (pending_.empty() && std::isfinite(memory.pose_stamp()) && delayed*1.e-9 > memory.pose_stamp()) {
      if (const auto pose = poses_.at(delayed)) {
        memory.advance_without_camera(delayed*1.e-9,*pose);
        updated = true;
      }
    }
    if (std::isfinite(memory.pose_stamp()) && s-memory.last_stamp() >= capture_max_age/2) {refresh_guard(ns);}
    const auto h = header(odom_frame_,t);
    if (memory.dirty && (memory.withdrawn || s-snapshot_time_ >= .20)) {
      objects_->publish(cloud(h,memory.snapshot(),0.));
      snapshot_time_ = s;
      memory.dirty = memory.withdrawn = false;
    }
    if (updated) {
      auto drops = memory.drop_snapshot();
      if (drops != last_drops_) {
        drops_->publish(cloud(h,drops,0.));
        last_drops_ = std::move(drops);
      }
    }
  }

  void process(const Pending & pending, const Capture & f, int64_t stamp)
  {
    const auto start = SteadyClock::now();
    const double cpu = thread_s(), age = (now().nanoseconds()-stamp)*1.e-6;
    const std::string backend = pipeline_->backend();
    const auto r = pipeline_->update(f,[&]() {return lookup(base_frame_,laser_frame_,stamp);});
    const double pipeline_ms = wall_s(SteadyClock::now(),start)*1000., pipeline_cpu = (thread_s()-cpu)*1000.;
    if (backend != pipeline_->backend()) {
      RCLCPP_WARN(get_logger(),"D455 CUDA processing failed. Using the native CPU backend.");
    }
    const auto h = header(base_frame_,pending.msg->header.stamp);
    const auto world = header(odom_frame_,h.stamp);
    const double z = cfg().mark_height;
    const auto & memory = pipeline_->memory();
    const auto candidates = memory.candidates(r.guard.braking.keys,f.stamp);
    auto collision = cloud(h,r.guard.measured.points,z);
    const double publish_age = (now().nanoseconds()-stamp)*1.e-9;
    if (!(publish_age >= -.05 && publish_age < live_publish_max_age)) {
      error_ = "capture expired before live publish";
      stats_["capture_age_at_publish_ms"] = rounded(publish_age*1000.);
      return;
    }
    // The safety consumers receive same-exposure evidence before diagnostics.
    collision_->publish(std::move(collision));
    OccupancyGrid patch;
    patch.header = h;
    patch.info.resolution = patch_resolution;
    patch.info.width = r.patch.width;
    patch.info.height = r.patch.height;
    patch.info.origin.position.x = r.patch.x;
    patch.info.origin.position.y = r.patch.y;
    patch.info.origin.orientation.w = 1.;
    patch.data = r.patch.values;
    patch_->publish(std::move(patch));
    publish_guard(h,r.guard.braking.points);
    candidates_->publish(cloud(world,centers(candidates,cfg().voxel),0.));
    // Moving feet need not occupy one voxel across three exposures. Use
    // unconfirmed above-floor samples only for predicting motion in odom.
    if (motion_->get_subscription_count()) {
      Points samples;
      for (const auto & point : r.evidence.obstacles) {
        if (point.head<2>().squaredNorm() <= 9.) {samples.push_back(f.base.world(point));}
      }
      motion_->publish(cloud(world,thin(samples,cfg().voxel),0.));
    }
    Locations current = r.obstacles;
    current.insert(current.end(),r.drops.begin(),r.drops.end());
    obstacles_->publish(cloud(h,current,z));
    low_marks_->publish(cloud(h,r.low_marks,z));
    caution_->publish(cloud(world,r.caution,0.));
    if (floor_->get_subscription_count()) {floor_->publish(cloud(h,r.floor,z));}
    clear_->publish(cloud(h,r.evidence.clear,z));
    if ((!preview_at_ || wall_s(start,*preview_at_) >= preview_period) && preview_->get_subscription_count()) {
      publish_preview(r);
      preview_at_ = start;
    }
    const auto & e = r.evidence;
    stats_ = {
      {"valid_fraction",rounded(double(e.points.size())/std::max<size_t>(1,e.sampled),1000.)},
      {"obstacles_raw",thin(e.obstacles,cfg().voxel).size()}, {"obstacles",r.obstacles.size()},
      {"drops",r.drops.size()}, {"drop_candidates",e.lips.size()}, {"crest_caution_cells",e.crests.size()},
      {"floor",r.floor.size()}, {"below_plane_samples",e.crossings.size()},
      {"raw_elevated_samples",e.elevated.size()}, {"qualified_protrusion_samples",e.obstacles.size()},
      {"floor_model",bool(e.reference.fitted)}, {"floor_reference",e.reference.gravity_fit ? "gravity_fit" :
        e.reference.fitted ? "axle_fit" : e.reference.observed ? "axle_samples" : "gravity_prior"},
      {"unknown_floor_cells",r.unknown}, {"confirmed_hazard_cells",r.blocked},
      {"forward_floor_observed",r.unknown+r.blocked == 0}, {"guard_cells",r.guard.braking.points.size()},
      {"terrain_caution_cells",r.caution.size()}, {"pipeline_ms",rounded(pipeline_ms)},
      {"pipeline_cpu_ms",rounded(pipeline_cpu)}, {"callback_ms",rounded(wall_s(SteadyClock::now(),start)*1000.)},
      {"callback_cpu_ms",rounded((thread_s()-cpu)*1000.)}, {"capture_age_ms",rounded(age)},
      {"capture_age_at_publish_ms",rounded(publish_age*1000.)},
      {"self_occlusion_full_sweep",!steering_.held(stamp,steering_max_age_,self_steering_lag_s,
        self_steering_accel_deg_s2).has_value()},
      {"capture_queue_ms",rounded(wall_s(start,pending.received)*1000.)}, {"depth_backend",pipeline_->backend()}};
    // Express the measured plane in gravity-aligned odom. A prior (or a
    // handful of axle-height returns) cannot establish a measured grade.
    stats_["body_tilt_deg"] = rounded(std::acos(std::clamp(f.base.rotation(2,2), -1., 1.))*180./pi);
    stats_["floor_grade_deg"] = nullptr;
    if (e.reference.fitted) {
      const XYZ normal = f.base.rotation * XYZ(-e.reference.plane.x(),-e.reference.plane.y(),1.);
      if (normal.allFinite() && normal.z() > 0.) {
        stats_["floor_grade_deg"] = rounded(std::atan2(normal.head<2>().norm(),normal.z())*180./pi);
      }
    }
    ++frames_;
    last_capture_ = stamp;
    error_.clear();
  }

  void publish_preview(const Result & r)
  {
    const auto & points = r.evidence.points;
    const size_t stride = std::max<size_t>(1,(points.size()+preview_points-1)/preview_points);
    std::vector<uint8_t> bytes;
    for (size_t i = 0; i < points.size(); i += stride) {
      for (double p : points[i]) {
        const auto cm = uint16_t(int16_t(std::nearbyint(float(p)*100.f)));
        bytes.push_back(cm&255);
        bytes.push_back(cm>>8);
      }
    }
    const auto preview = [&](const Locations & xy,size_t limit) {
      auto result = Json::array();
      const size_t step = std::max<size_t>(1,(xy.size()+limit-1)/limit);
      for (size_t i = 0; i < xy.size(); i += step) {
        result.push_back({rounded(xy[i].x()),rounded(xy[i].y())});
      }
      return result;
    };
    String msg;
    msg.data = Json{{"type","depth_cloud"},{"xyz_cm",base64(bytes)},{"points",bytes.size()/6},
      {"floor_z",-cfg().base_height},{"obstacles",preview(r.obstacles,300)},{"drops",preview(r.drops,150)}}.dump();
    preview_->publish(std::move(msg));
  }

  void publish_sample(const ImageMsg & src, const Image & image, const Intrinsics & k)
  {
    const auto stride = std::max({cfg().decimation,1+(image.width-1)/160,1+(image.height-1)/120});
    ImageMsg msg;
    msg.header = src.header;
    msg.encoding = src.encoding;
    msg.is_bigendian = src.is_bigendian;
    msg.height = 1+(image.height-1)/stride;
    msg.width = 1+(image.width-1)/stride;
    const size_t bytes = image.pixel_size();
    msg.step = msg.width*bytes;
    msg.data.resize(msg.height*msg.step);
    for (size_t row = 0; row < msg.height; ++row) {
      for (size_t col = 0; col < msg.width; ++col) {
        std::memcpy(msg.data.data()+row*msg.step+col*bytes,
          image.data.get()+row*stride*image.step+col*stride*bytes,bytes);
      }
    }
    CameraInfo info;
    info.header = msg.header;
    info.width = msg.width;
    info.height = msg.height;
    info.k = {k.fx/stride,0.,k.cx/stride,0.,k.fy/stride,k.cy/stride,0.,0.,1.};
    info.p = {k.fx/stride,0.,k.cx/stride,0.,0.,k.fy/stride,k.cy/stride,0.,0.,0.,1.,0.};
    info.r = {1.,0.,0.,0.,1.,0.,0.,0.,1.};
    sample_info_->publish(std::move(info));
    sample_->publish(std::move(msg));
  }

  void report()
  {
    const double age = last_capture_ ? (now().nanoseconds()-last_capture_)*1.e-9 : infinity;
    stats_["ok"] = error_.empty() && age >= -.05 && age < live_publish_max_age;
    stats_["rate_hz"] = frames_;
    stats_["latest_input_age_ms"] = latest_input_age_ms_ ? Json(rounded(*latest_input_age_ms_)) : Json(nullptr);
    stats_["stale_inputs"] = stale_inputs_;
    stats_["superseded_inputs"] = superseded_inputs_;
    stats_["tf_lookup_misses"] = tf_lookup_misses_;
    stats_["age_s"] = std::isfinite(age) ? Json(rounded(age,100.)) : Json(nullptr);
    stats_["error"] = error_;
    auto & trace = pipeline_->memory().trace;
    stats_["memory_trace"] = memory_report(trace,cfg().voxel);
    stats_["memory_trace"]["frame_id"] = odom_frame_;
    String msg;
    msg.data = stats_.dump();
    status_->publish(std::move(msg));
    trace.reset_window();
    frames_ = 0;
    stale_inputs_ = superseded_inputs_ = tf_lookup_misses_ = 0;
  }
};
}  // namespace rover_autonomy::depth

int main(int argc, char ** argv)
{
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<rover_autonomy::depth::DepthNode>());
  rclcpp::shutdown();
  return 0;
}
