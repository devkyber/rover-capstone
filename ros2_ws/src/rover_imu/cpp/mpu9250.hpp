#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

namespace rover_imu {

using Bytes = std::vector<uint8_t>;
using Axes = std::array<double, 3>;
struct Sample {Axes gyro, accel;};

class Registers {
public:
  virtual ~Registers() = default;
  virtual Bytes read(uint8_t reg, uint16_t length) = 0;
  virtual void write(uint8_t reg, uint8_t value) = 0;
};

class Mpu9250 {
public:
  static constexpr int sample_hz = 200;
  using Milliseconds = std::chrono::milliseconds;
  using Sleep = std::function<void(Milliseconds)>;

  Mpu9250(Registers & registers, bool spi,
    Sleep sleep = [](Milliseconds delay) {std::this_thread::sleep_for(delay);})
  : registers_(registers), interface_disable_(spi ? 0x10 : 0), sleep_(std::move(sleep)) {}

  void start()
  {
    write(0x6b, 0x80);  // reset and select PLL clock
    sleep_(Milliseconds(100));
    write(user_ctrl, interface_disable_);
    write(0x6b, 0x01);
    sleep_(Milliseconds(50));
    id = registers_.read(0x75, 1).at(0);
    if (id != 0x71 && id != 0x73 && id != 0x70) {
      char message[48];
      std::snprintf(message, sizeof(message), "WHO_AM_I 0x%02X: no MPU-9250 answering", unsigned(id));
      throw std::runtime_error(message);
    }
    write(0x6c, 0x00);  // all axes on
    write(0x1a, 0x02);  // gyro DLPF 92 Hz
    write(0x19, 1000 / sample_hz - 1);
    write(0x1b, 0x18);  // +/- 2000 deg/s
    write(0x1c, 0x18);  // +/- 16 g
    write(0x1d, 0x02);  // accel DLPF 99 Hz
    has_mag = false;
    if (id != 0x70) {
      for (int attempt = 0; attempt < 3 && !has_mag; ++attempt) {
        has_mag = start_mag();
      }
      if (!has_mag) {
        // A partially configured internal I2C master stalls the FIFO.
        write(slave_ctrl, 0);
        write(user_ctrl, interface_disable_ | master_reset);
        sleep_(Milliseconds(10));
        write(user_ctrl, interface_disable_);
        write(master_ctrl, 0);
      }
    }
    reset_fifo();
  }

  static std::vector<Sample> parse_fifo(const Bytes & bytes)
  {
    std::vector<Sample> samples;
    samples.reserve(bytes.size() / sample_bytes);
    for (size_t i = 0; i + sample_bytes <= bytes.size(); i += sample_bytes) {
      Sample sample;
      for (size_t axis = 0; axis < 3; ++axis) {
        const auto a = i + axis * 2;
        sample.accel[axis] = signed_word(bytes[a], bytes[a + 1]) * 9.80665 / 2048.0;
        sample.gyro[axis] = signed_word(bytes[a + 6], bytes[a + 7]) * gyro_scale;
      }
      samples.push_back(sample);
    }
    return samples;
  }

  std::vector<Sample> read_fifo()
  {
    int count = 0;
    if (registers_.read(0x3a, 1).at(0) & 0x10) {
      count = fifo_bytes;
    } else {
      const auto bytes = registers_.read(0x72, 2);
      count = ((bytes.at(0) & 0x1f) << 8) | bytes.at(1);
    }
    if (count >= fifo_bytes - sample_bytes) {
      ++fifo_overflows;
      reset_fifo();
      return {};
    }
    count -= count % sample_bytes;
    return count ? parse_fifo(registers_.read(0x74, static_cast<uint16_t>(count))) : std::vector<Sample>{};
  }

  static std::optional<Axes> convert_mag(const Bytes & bytes, const Axes & adjust)
  {
    if (bytes.size() < 7 || (bytes[6] & 0x08)) {return std::nullopt;}
    Axes values;
    for (size_t axis = 0; axis < 3; ++axis) {
      values[axis] = signed_word(bytes[axis * 2 + 1], bytes[axis * 2]) * adjust[axis] * 0.15;
    }
    return Axes{values[1], values[0], -values[2]};
  }

  std::optional<Axes> read_mag()
  {
    return has_mag ? convert_mag(registers_.read(external_data, 7), mag_adjust_) : std::nullopt;
  }

  uint8_t id = 0;
  bool has_mag = false;
  uint64_t fifo_overflows = 0;

private:
  static constexpr int sample_bytes = 12, fifo_bytes = 512;
  static constexpr double gyro_scale = (1.0 / 16.4) * (3.14159265358979323846 / 180.0);
  static constexpr uint8_t user_ctrl = 0x6a, master_ctrl = 0x24, master_reset = 0x02,
    master_enable = 0x20, slave_addr = 0x25, slave_reg = 0x26, slave_ctrl = 0x27,
    slave_out = 0x63, external_data = 0x49, ak_addr = 0x0c;

  static int signed_word(uint8_t hi, uint8_t lo)
  {
    const int word = (hi << 8) | lo;
    return word < 0x8000 ? word : word - 0x10000;
  }

  void write(uint8_t reg, uint8_t value) {registers_.write(reg, value);}

  void ak_write(uint8_t reg, uint8_t value)
  {
    write(slave_addr, ak_addr);
    write(slave_reg, reg);
    write(slave_out, value);
    write(slave_ctrl, 0x81);
    sleep_(Milliseconds(10));
  }

  void ak_read_setup(uint8_t reg, uint8_t count)
  {
    write(slave_addr, ak_addr | 0x80);
    write(slave_reg, reg);
    write(slave_ctrl, 0x80 | count);
  }

  bool start_mag()
  {
    write(user_ctrl, interface_disable_ | master_reset);
    sleep_(Milliseconds(10));
    write(user_ctrl, interface_disable_ | master_enable);
    write(master_ctrl, 0x0d);  // 400 kHz
    sleep_(Milliseconds(10));
    ak_write(0x0b, 0x01);
    sleep_(Milliseconds(100));
    ak_read_setup(0x00, 1);
    sleep_(Milliseconds(10));
    if (registers_.read(external_data, 1).at(0) != 0x48) {return false;}
    ak_write(0x0a, 0x00);
    ak_write(0x0a, 0x0f);  // fuse ROM adjustment
    ak_read_setup(0x10, 3);
    sleep_(Milliseconds(10));
    const auto adjustment = registers_.read(external_data, 3);
    for (size_t axis = 0; axis < 3; ++axis) {
      mag_adjust_[axis] = (adjustment.at(axis) - 128) / 256.0 + 1.0;
    }
    ak_write(0x0a, 0x00);
    ak_write(0x0a, 0x16);  // continuous 100 Hz, 16-bit
    ak_read_setup(0x03, 7);
    return true;
  }

  void reset_fifo()
  {
    const auto control = static_cast<uint8_t>(interface_disable_ | (has_mag ? master_enable : 0));
    write(0x23, 0);
    write(user_ctrl, static_cast<uint8_t>(control | 0x04));
    sleep_(Milliseconds(1));
    write(user_ctrl, static_cast<uint8_t>(control | 0x40));
    write(0x23, 0x78);  // accelerometer and all three gyro axes
  }

  Registers & registers_;
  uint8_t interface_disable_;
  Sleep sleep_;
  Axes mag_adjust_{1., 1., 1.};
};
}  // namespace rover_imu
