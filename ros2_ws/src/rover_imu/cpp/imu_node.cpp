#include "mpu9250.hpp"

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <std_msgs/msg/string.hpp>

namespace rover_imu {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

class LinuxRegisters final : public Registers {
public:
  LinuxRegisters(const std::string & path, bool spi, int address)
  : spi_(spi), address_(address), fd_(::open(path.c_str(), O_RDWR | O_CLOEXEC))
  {
    if (fd_ < 0) {throw std::system_error(errno, std::generic_category(), path);}
    if (spi_) {
      try {
        uint8_t mode = SPI_MODE_3, width = 8;
        checked_ioctl(SPI_IOC_WR_MODE, &mode);
        checked_ioctl(SPI_IOC_WR_BITS_PER_WORD, &width);
        checked_ioctl(SPI_IOC_WR_MAX_SPEED_HZ, &speed_);
      } catch (...) {
        ::close(fd_);
        throw;
      }
    }
  }

  ~LinuxRegisters() override {::close(fd_);}
  LinuxRegisters(const LinuxRegisters &) = delete;
  LinuxRegisters & operator=(const LinuxRegisters &) = delete;

  Bytes read(uint8_t reg, uint16_t length) override
  {
    if (spi_) {
      Bytes tx(length + 1);
      tx[0] = reg | 0x80;
      const auto rx = spi_transfer(tx);
      return {rx.begin() + 1, rx.end()};
    }
    Bytes bytes(length);
    i2c_msg messages[] = {{address_, 0, 1, &reg}, {address_, I2C_M_RD, length, bytes.data()}};
    i2c_rdwr_ioctl_data request{messages, 2};
    checked_ioctl(I2C_RDWR, &request);
    return bytes;
  }

  void write(uint8_t reg, uint8_t value) override
  {
    if (spi_) {
      spi_transfer({static_cast<uint8_t>(reg & 0x7f), value});
    } else {
      uint8_t bytes[] = {reg, value};
      i2c_msg message{address_, 0, 2, bytes};
      i2c_rdwr_ioctl_data request{&message, 1};
      checked_ioctl(I2C_RDWR, &request);
    }
  }

private:
  void checked_ioctl(unsigned long request, void * data)
  {
    if (::ioctl(fd_, request, data) < 0) {
      throw std::system_error(errno, std::generic_category(), spi_ ? "SPI" : "I2C");
    }
  }

  Bytes spi_transfer(const Bytes & tx)
  {
    Bytes rx(tx.size());
    spi_ioc_transfer transfer{};
    transfer.tx_buf = reinterpret_cast<uintptr_t>(tx.data());
    transfer.rx_buf = reinterpret_cast<uintptr_t>(rx.data());
    transfer.len = tx.size();
    transfer.speed_hz = speed_;
    transfer.bits_per_word = 8;
    checked_ioctl(SPI_IOC_MESSAGE(1), &transfer);
    return rx;
  }

  bool spi_;
  uint16_t address_;
  int fd_;
  uint32_t speed_ = 1000000;
};

class ImuNode final : public rclcpp::Node {
public:
  ImuNode() : Node("imu_mpu")
  {
    interface_ = declare_parameter<std::string>("interface", "i2c");
    device_ = declare_parameter<std::string>("device", interface_ == "spi" ? "/dev/spidev0.0" : "/dev/i2c-7");
    address_ = declare_parameter<int>("i2c_address", 0x68);
    frame_ = declare_parameter<std::string>("frame_id", "imu_mpu");
    const auto path = ament_index_cpp::get_package_share_directory("rover_imu") + "/config/mpu_accel.json";
    std::ifstream file(path);
    if (!file) {throw std::runtime_error("cannot open " + path);}
    const auto bias = nlohmann::json::parse(file).at("accel_bias_mps2").get<std::vector<double>>();
    if (bias.size() != 3 || !std::all_of(bias.begin(), bias.end(), [](double v) {return std::isfinite(v);})) {
      throw std::invalid_argument("accel_bias_mps2 must contain three finite sensor-axis offsets");
    }
    std::copy(bias.begin(), bias.end(), accel_bias_.begin());
    imu_ = create_publisher<sensor_msgs::msg::Imu>("/imu/mpu/data_raw", 50);
    mag_ = create_publisher<sensor_msgs::msg::MagneticField>("/imu/mpu/mag", 10);
    status_ = create_publisher<std_msgs::msg::String>("/imu/mpu/status", 1);
    poll_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration(20ms), [this]() {poll();});
    status_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration(1s), [this]() {status();});
  }

private:
  void open()
  {
    try {
      registers_ = std::make_unique<LinuxRegisters>(device_, interface_ == "spi", address_);
      mpu_ = std::make_unique<Mpu9250>(*registers_, interface_ == "spi");
      mpu_->start();
      error_.clear();
      last_stamp_.reset();
      RCLCPP_INFO(get_logger(), "MPU id 0x%02x on %s, magnetometer %s",
        unsigned(mpu_->id), device_.c_str(), mpu_->has_mag ? "yes" : "no");
    } catch (const std::exception & e) {
      disconnect(e.what());
    }
  }

  void disconnect(std::string error)
  {
    error_ = std::move(error);
    mpu_.reset();
    registers_.reset();
  }

  void poll()
  {
    const auto steady = Clock::now();
    if (!mpu_) {
      if (steady >= next_try_) {next_try_ = steady + 2s; open();}
      return;
    }
    std::vector<Sample> samples;
    std::optional<Axes> magnetic;
    try {
      samples = mpu_->read_fifo();
      magnetic = mpu_->read_mag();
    } catch (const std::exception & e) {
      disconnect(std::string("read failed: ") + e.what());
      return;
    }
    if (!samples.empty() && samples.front().accel == Axes{} && samples.front().gyro == Axes{}) {
      disconnect("all-zero data (sensor lost power?)");
      return;
    }
    const auto stamp_now = now();
    auto stamp = stamp_now.nanoseconds();
    constexpr int64_t dt = 1000000000 / Mpu9250::sample_hz;
    stamp -= (static_cast<int64_t>(samples.size()) - 1) * dt;
    for (const auto & sample : samples) {
      const auto sample_stamp = last_stamp_ && stamp <= *last_stamp_ ? *last_stamp_ + 1000 : stamp;
      last_stamp_ = sample_stamp;
      sensor_msgs::msg::Imu msg;
      msg.header.frame_id = frame_;
      const int64_t remainder = (sample_stamp % 1000000000 + 1000000000) % 1000000000;
      msg.header.stamp.sec = (sample_stamp - remainder) / 1000000000;
      msg.header.stamp.nanosec = remainder;
      msg.orientation_covariance[0] = -1.;
      assign(msg.angular_velocity, sample.gyro);
      msg.linear_acceleration.x = sample.accel[0] - accel_bias_[0];
      msg.linear_acceleration.y = sample.accel[1] - accel_bias_[1];
      msg.linear_acceleration.z = sample.accel[2] - accel_bias_[2];
      imu_->publish(msg);
      stamp += dt;
    }
    count_ += samples.size();
    if (magnetic) {
      sensor_msgs::msg::MagneticField msg;
      msg.header.frame_id = frame_;
      msg.header.stamp = stamp_now;
      assign(msg.magnetic_field, *magnetic, 1e-6);
      mag_->publish(msg);
    }
  }

  static void assign(geometry_msgs::msg::Vector3 & msg, const Axes & data, double scale = 1.)
  {
    msg.x = data[0] * scale;
    msg.y = data[1] * scale;
    msg.z = data[2] * scale;
  }

  void status()
  {
    const auto steady = Clock::now();
    const double elapsed = std::chrono::duration<double>(steady - rate_start_).count();
    const auto rate = std::round(count_ / std::max(elapsed, 1e-3) * 10) / 10;
    count_ = 0;
    rate_start_ = steady;
    nlohmann::json data{{"ok", mpu_ && error_.empty()}, {"error", error_},
      {"interface", interface_}, {"device", device_}, {"rate_hz", rate},
      {"accel_bias_mps2", accel_bias_}};
    if (mpu_) {
      data["who_am_i"] = mpu_->id;
      data["magnetometer"] = mpu_->has_mag;
      data["fifo_overflows"] = mpu_->fifo_overflows;
    }
    std_msgs::msg::String msg;
    msg.data = data.dump();
    status_->publish(msg);
  }

  std::string interface_, device_, frame_, error_ = "not started";
  Axes accel_bias_{};
  int address_;
  size_t count_ = 0;
  Clock::time_point rate_start_ = Clock::now(), next_try_ = Clock::time_point::min();
  std::optional<int64_t> last_stamp_;
  std::unique_ptr<LinuxRegisters> registers_;
  std::unique_ptr<Mpu9250> mpu_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr poll_timer_, status_timer_;
};
}  // namespace rover_imu

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover_imu::ImuNode>());
  rclcpp::shutdown();
}
