#pragma once

#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace rover_lidar {
inline constexpr double circle_rad = 6.28318530717958647692;
inline constexpr double radians(double degrees) {return degrees * (circle_rad / 360.);}
inline double wrap_positive(double angle, double period = circle_rad)
{
  angle = std::fmod(angle, period);
  return angle < 0. ? angle + period : angle;
}

struct Point {
  double angle_deg, range, intensity;
};

struct Packet {
  double speed_dps;
  std::array<Point, 12> points;
};

inline constexpr auto crc_table()
{
  std::array<uint8_t, 256> table{};
  for (size_t i = 0; i < table.size(); ++i) {
    auto crc = static_cast<uint8_t>(i);
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc << 1) ^ ((crc & 0x80) ? 0x4d : 0);
    }
    table[i] = crc;
  }
  return table;
}

class PacketReader {
public:
  template<class Callback>
  void feed(const uint8_t * data, size_t size, Callback receive)
  {
    buffer_.insert(buffer_.end(), data, data + size);
    size_t i = 0;
    for (; i + packet_size <= buffer_.size();) {
      const auto * packet = buffer_.data() + i;
      if (packet[0] != 0x54 || packet[1] != 0x2c) {++i; continue;}
      uint8_t crc = 0;
      for (size_t j = 0; j < packet_size - 1; ++j) {crc = table_[crc ^ packet[j]];}
      if (crc != packet[packet_size - 1]) {++bad; ++i; continue;}
      receive(decode(packet));
      i += packet_size;
    }
    buffer_.erase(buffer_.begin(), buffer_.begin() + i);
  }

  size_t bad = 0;

private:
  static constexpr size_t packet_size = 47;
  static constexpr auto table_ = crc_table();
  std::vector<uint8_t> buffer_;

  static Packet decode(const uint8_t * packet)
  {
    auto word = [packet](size_t i) {return packet[i] | (packet[i + 1] << 8);};
    Packet result{double(word(2)), {}};
    const double start = word(4) / 100., end = word(42) / 100.;
    const double step = wrap_positive(end - start, 360.) / (result.points.size() - 1);
    for (size_t i = 0; i < result.points.size(); ++i) {
      const size_t index = 6 + 3 * i;
      result.points[i] = {wrap_positive(start + i * step, 360.), word(index) / 1000., double(packet[index + 2])};
    }
    return result;
  }
};

struct Turn {
  // Preserve double precision until the wheel mask is evaluated, as the Python node does.
  std::vector<double> ranges;
  std::vector<float> intensities, bearings;
  double speed_dps = 0.;
};

class ScanAssembler {
public:
  ScanAssembler(double resolution_deg, double offset_rad, double min_range, double max_range, bool capture)
  : count(bin_count(resolution_deg)), resolution(circle_rad / count), offset(offset_rad),
    minimum(min_range), maximum(max_range), capture_bearings(capture)
  {
    clear();
  }

  std::optional<Turn> add(const Packet & packet)
  {
    std::optional<Turn> done;
    speed_dps = packet.speed_dps;
    for (const auto & point : packet.points) {
      if (last_angle_ && point.angle_deg < *last_angle_ - 180.) {
        if (complete()) {
          turn_.speed_dps = speed_dps;
          done = std::move(turn_);
        } else {
          ++dropped;
        }
        clear();
      } else if (last_angle_ && first_angle_) {
        max_gap_ = std::max(max_gap_, point.angle_deg - *last_angle_);
      }
      if (!first_angle_) {first_angle_ = point.angle_deg;}
      last_angle_ = point.angle_deg;
      if (!(minimum <= point.range && point.range <= maximum)) {continue;}
      const double angle = wrap_positive(-radians(point.angle_deg) + offset);
      const size_t k = size_t(angle / resolution + .5) % count;
      if (point.range < turn_.ranges[k]) {
        turn_.ranges[k] = point.range;
        turn_.intensities[k] = static_cast<float>(point.intensity);
        if (!turn_.bearings.empty()) {turn_.bearings[k] = static_cast<float>(angle);}
      }
    }
    return done;
  }

  const size_t count;
  const double resolution, offset, minimum, maximum;
  bool capture_bearings;
  double speed_dps = 0.;
  // Publish only continuous turns. Serial loss under CPU load produced a
  // 258-of-1800-beam first turn that seeded SLAM front-only (vehicle
  // 2026-12-11 23:44). Packets span ~1.8 deg; 15 deg rejects lost packets.
  double max_gap_deg = 15.;
  size_t dropped = 0;

  bool complete() const
  {
    if (!first_angle_ || !last_angle_) {return false;}
    const double wrap_gap = *first_angle_ + 360. - *last_angle_;
    return std::max({max_gap_, wrap_gap, *first_angle_}) <= max_gap_deg;
  }

private:
  static size_t bin_count(double resolution_deg)
  {
    const auto bins = std::nearbyint(360. / resolution_deg);
    if (!std::isfinite(bins) || bins < 1.) {throw std::invalid_argument("Invalid LiDAR angular resolution");}
    return size_t(bins);
  }

  void clear()
  {
    turn_.ranges.assign(count, std::numeric_limits<double>::infinity());
    turn_.intensities.assign(count, 0.f);
    if (capture_bearings) {turn_.bearings.assign(count, std::numeric_limits<float>::quiet_NaN());}
    else {turn_.bearings.clear();}
    first_angle_.reset();
    max_gap_ = 0.;
  }

  Turn turn_;
  std::optional<double> last_angle_;
  std::optional<double> first_angle_;
  double max_gap_ = 0.;
};
}  // namespace rover_lidar
