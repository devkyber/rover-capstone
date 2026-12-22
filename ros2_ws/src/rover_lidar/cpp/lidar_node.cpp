#include <asm/termbits.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <map>
#include <memory>
#include <system_error>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rover_interfaces/msg/wheel_states.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

#include "ld_protocol.hpp"
#include "wheel_returns.hpp"

namespace rover_lidar {
using namespace std::chrono_literals;
using Steady = std::chrono::steady_clock;
using rover_interfaces::msg::WheelStates;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using std_msgs::msg::String;
using Json = nlohmann::json;

class SerialPort {
public:
  SerialPort(const std::string & path, int baud)
  : fd_(::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC))
  {
    if (fd_ < 0) {throw std::system_error(errno, std::generic_category(), path);}
    try {
      termios2 config{};
      if (::ioctl(fd_, TCGETS2, &config) < 0) {fail("get terminal settings");}
      config.c_iflag = config.c_oflag = config.c_lflag = 0;
      config.c_cflag = CLOCAL | CREAD | CS8 | BOTHER;
      config.c_ispeed = config.c_ospeed = baud;
      config.c_cc[VMIN] = config.c_cc[VTIME] = 0;
      if (::ioctl(fd_, TCSETS2, &config) < 0) {fail("set terminal settings");}
      if (::ioctl(fd_, TCFLSH, TCIFLUSH) < 0) {fail("flush serial input");}
    } catch (...) {
      ::close(fd_);
      throw;
    }
  }

  ~SerialPort() {::close(fd_);}
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  const std::vector<uint8_t> & read()
  {
    int waiting = 0;
    if (::ioctl(fd_, FIONREAD, &waiting) < 0) {fail("query serial input");}
    bytes_.resize(std::max(1, waiting));
    const auto count = ::read(fd_, bytes_.data(), bytes_.size());
    if (count < 0 && errno != EAGAIN && errno != EINTR) {fail("read serial input");}
    if (count == 0) {
      pollfd descriptor{fd_, POLLIN, 0};
      if (::poll(&descriptor, 1, 0) > 0 && (descriptor.revents & (POLLHUP | POLLERR | POLLNVAL))) {
        throw std::system_error(EIO, std::generic_category(), "serial device disconnected");
      }
    }
    bytes_.resize(std::max<ssize_t>(0, count));
    return bytes_;
  }

private:
  [[noreturn]] static void fail(const char * message)
  {
    throw std::system_error(errno, std::generic_category(), message);
  }

  int fd_;
  std::vector<uint8_t> bytes_;
};

Quaternion quaternion(const std::vector<double> & degrees)
{
  const double roll = radians(degrees.at(0)) / 2., pitch = radians(degrees.at(1)) / 2.,
    yaw = radians(degrees.at(2)) / 2.;
  const double cr = std::cos(roll), sr = std::sin(roll), cp = std::cos(pitch), sp = std::sin(pitch),
    cy = std::cos(yaw), sy = std::sin(yaw);
  return {cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy};
}

class LidarNode final : public rclcpp::Node {
public:
  explicit LidarNode(const rclcpp::NodeOptions & options) : Node("lidar", options)
  {
    port_ = declare_parameter<std::string>("port", "/dev/lidar");
    baud_ = declare_parameter<int>("baud", 921600);
    frame_ = declare_parameter<std::string>("frame_id", "laser");
    const auto parent = declare_parameter<std::string>("parent_frame", "chassis_link");
    const auto xyz = declare_parameter("mount_xyz", std::vector<double>{0., 0., 0.});
    const auto rotation = quaternion(declare_parameter("mount_rpy_deg", std::vector<double>{0., 0., 0.}));
    const Vector origin{xyz.at(0), xyz.at(1), xyz.at(2)};
    const auto mode = declare_parameter<std::string>("tyre_filter_mode", "calibrated_echo");
    const auto model = Json::parse(declare_parameter<std::string>("wheel_geometry_json", "[]"));
    std::vector<Wheel> wheels;
    for (const auto & wheel : model) {
      wheels.push_back({wheel.at(0).get<std::string>(), wheel.at(1).get<double>(),
        wheel.at(2).get<double>(), wheel.at(3).get<double>()});
    }
    cad_bearings_ = !wheels.empty() && (mode == "cad_solid" || mode == "cad_echo");
    assembler_ = std::make_unique<ScanAssembler>(declare_parameter("angle_resolution_deg", .2),
      radians(declare_parameter("angle_offset_deg", 0.)), declare_parameter("range_min", .05),
      declare_parameter("range_max", 25.), cad_bearings_);
    if (!wheels.empty()) {
      const auto radius = declare_parameter("wheel_radius", .1) + declare_parameter("tyre_radius_margin", 0.);
      wheel_returns_ = std::make_unique<WheelReturns>(std::move(wheels), radius,
        declare_parameter("tyre_echo_half_width", .02), origin, rotation, *assembler_,
        declare_parameter("tyre_outer_radius", 0.), .5 * declare_parameter("tyre_width", 0.), mode);
      wheels_sub_ = create_subscription<WheelStates>("/rover/wheel_states", rclcpp::SensorDataQoS().keep_last(10),
        [this](const WheelStates & msg) {on_wheels(msg);});
    }
    raw_ = create_publisher<LaserScan>("/scan", rclcpp::SensorDataQoS());
    external_ = create_publisher<LaserScan>("/scan_external", rclcpp::SensorDataQoS());
    bearings_ = create_publisher<PointCloud2>("/rover/lidar_beam_bearings", rclcpp::SensorDataQoS());
    status_ = create_publisher<String>("/rover/lidar_status", 10);
    rclcpp::PublisherOptions static_options;
    static_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    mount_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(
      this, tf2_ros::StaticBroadcasterQoS(), static_options);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = parent;
    tf.child_frame_id = frame_;
    tf.transform.translation.x = origin[0]; tf.transform.translation.y = origin[1]; tf.transform.translation.z = origin[2];
    tf.transform.rotation.w = rotation[0]; tf.transform.rotation.x = rotation[1];
    tf.transform.rotation.y = rotation[2]; tf.transform.rotation.z = rotation[3];
    mount_->sendTransform(tf);
    poll_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration(10ms), [this]() {poll();});
    status_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration(1s), [this]() {status();});
  }

private:
  bool open()
  {
    const auto time = Steady::now();
    if (time < next_try_) {return false;}
    next_try_ = time + 2s;
    try {
      serial_ = std::make_unique<SerialPort>(port_, baud_);
      error_.clear();
      RCLCPP_INFO(get_logger(), "LiDAR on %s at %d baud", port_.c_str(), baud_);
    } catch (const std::system_error & e) {
      error_ = "cannot open " + port_ + ": " + e.what();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%s", error_.c_str());
    }
    return bool(serial_);
  }

  void poll()
  {
    if (!serial_ && !open()) {return;}
    try {
      const auto & bytes = serial_->read();
      if (bytes.empty()) {return;}
      reader_.feed(bytes.data(), bytes.size(), [this](const Packet & packet) {
        if (auto turn = assembler_->add(packet)) {publish(*turn);}
      });
    } catch (const std::system_error & e) {
      serial_.reset();
      error_ = std::string("read failed: ") + e.what();
      RCLCPP_ERROR(get_logger(), "%s", error_.c_str());
    }
  }

  void on_wheels(const WheelStates & msg)
  {
    std::map<std::string, double> angles;
    for (const auto & wheel : msg.wheels) {
      if (wheel.hardware_error == 0) {
        angles[wheel.name] = wheel.steer;
      }
    }
    wheel_returns_->update(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, angles);
  }

  void publish_bearings(const std_msgs::msg::Header & header, const std::vector<float> & values)
  {
    if (values.empty()) {return;}
    auto cloud = std::make_unique<PointCloud2>();
    cloud->header = header;
    cloud->height = 1;
    cloud->width = values.size();
    cloud->fields.resize(1);
    cloud->fields[0].name = "bearing";
    cloud->fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud->fields[0].count = 1;
    cloud->point_step = sizeof(float);
    cloud->row_step = cloud->width * cloud->point_step;
    cloud->data.resize(cloud->row_step);
    std::memcpy(cloud->data.data(), values.data(), cloud->data.size());
    bearings_->publish(std::move(cloud));
  }

  void publish(const Turn & turn)
  {
    const double scan_time = turn.speed_dps > 0. ? 360. / turn.speed_dps : .1;
    const auto stamp = now().nanoseconds() - int64_t(scan_time * 1e9);
    auto msg = std::make_unique<LaserScan>();
    const int64_t remainder = (stamp % 1000000000 + 1000000000) % 1000000000;
    msg->header.stamp.sec = (stamp - remainder) / 1000000000;
    msg->header.stamp.nanosec = remainder;
    msg->header.frame_id = frame_;
    msg->angle_min = 0.;
    msg->angle_increment = assembler_->resolution;
    msg->angle_max = assembler_->resolution * (assembler_->count - 1);
    msg->scan_time = scan_time;
    msg->time_increment = scan_time / assembler_->count;
    msg->range_min = assembler_->minimum;
    msg->range_max = assembler_->maximum;
    msg->ranges.assign(turn.ranges.begin(), turn.ranges.end());
    msg->intensities = turn.intensities;
    const bool record = bearings_->get_subscription_count() > 0;
    assembler_->capture_bearings = cad_bearings_ || record;
    if (record) {publish_bearings(msg->header, turn.bearings);}
    raw_->publish(*msg);
    if (wheel_returns_) {
      const auto indices = wheel_returns_->mask(
        turn, stamp * 1e-9, scan_time, &edge_candidates_, &occluded_);
      for (const auto i : indices) {
        msg->ranges[i] = std::numeric_limits<float>::quiet_NaN();
        msg->intensities[i] = 0.;
      }
      self_hits_ = indices.size();
    }
    external_->publish(std::move(msg));
    ++scans_;
  }

  void status()
  {
    const auto time = Steady::now();
    const auto rate = scans_ / std::chrono::duration<double>(time - rate_start_).count();
    scans_ = 0;
    rate_start_ = time;
    const Json data{{"ok", serial_ && rate > 0.}, {"error", error_}, {"port", port_},
      {"rate_hz", std::round(rate * 100.) / 100.}, {"speed_dps", std::round(assembler_->speed_dps * 10.) / 10.},
      {"crc_errors", reader_.bad}, {"tyre_returns", self_hits_},
      {"unresolved_tyre_edge_bins", edge_candidates_},
      {"occluded_tyre_bins", occluded_},
      {"tyre_filter_mode", wheel_returns_ ? wheel_returns_->mode : "off"}};
    String message;
    message.data = data.dump();
    status_->publish(message);
  }

  std::string port_, frame_, error_ = "starting";
  int baud_;
  bool cad_bearings_;
  size_t self_hits_ = 0, scans_ = 0;
  std::vector<size_t> edge_candidates_;
  std::vector<size_t> occluded_;
  Steady::time_point rate_start_ = Steady::now(), next_try_ = Steady::time_point::min();
  PacketReader reader_;
  std::unique_ptr<SerialPort> serial_;
  std::unique_ptr<ScanAssembler> assembler_;
  std::unique_ptr<WheelReturns> wheel_returns_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> mount_;
  rclcpp::Publisher<LaserScan>::SharedPtr raw_, external_;
  rclcpp::Publisher<PointCloud2>::SharedPtr bearings_;
  rclcpp::Publisher<String>::SharedPtr status_;
  rclcpp::Subscription<WheelStates>::SharedPtr wheels_sub_;
  rclcpp::TimerBase::SharedPtr poll_timer_, status_timer_;
};
}  // namespace rover_lidar

RCLCPP_COMPONENTS_REGISTER_NODE(rover_lidar::LidarNode)
