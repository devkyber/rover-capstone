#include "wheel_returns.hpp"

#include <iomanip>
#include <iostream>
#include <map>
#include <memory>

using namespace rover_lidar;

int main()
{
  std::cout << std::setprecision(17);
  PacketReader reader;
  std::unique_ptr<ScanAssembler> scan;
  std::unique_ptr<WheelReturns> filter;
  std::vector<Wheel> wheels;
  std::string action;
  while (std::cin >> action) {
    if (action == "scanner") {
      double resolution, offset;
      std::cin >> resolution >> offset;
      scan = std::make_unique<ScanAssembler>(resolution, offset, .05, 25., true);
      scan->max_gap_deg = 360.;  // sparse fixtures; continuity is tested separately
    } else if (action == "packet") {
      std::string hex;
      std::cin >> hex;
      std::vector<uint8_t> bytes;
      for (size_t k = 0; k < hex.size(); k += 2) {
        bytes.push_back(static_cast<uint8_t>(std::stoi(hex.substr(k, 2), nullptr, 16)));
      }
      reader.feed(bytes.data(), bytes.size(), [&](const Packet & packet) {
        std::cout << "packet " << packet.speed_dps;
        for (const auto & point : packet.points) {
          std::cout << ' ' << point.angle_deg << ' ' << point.range << ' ' << point.intensity;
        }
        std::cout << '\n';
        if (auto turn = scan->add(packet)) {
          std::cout << "turn " << turn->speed_dps;
          for (size_t k = 0; k < turn->ranges.size(); ++k) {
            if (std::isfinite(turn->ranges[k])) {
              std::cout << ' ' << k << ' ' << turn->ranges[k] << ' ' << turn->intensities[k] << ' ' << turn->bearings[k];
            }
          }
          std::cout << '\n';
        }
      });
    } else if (action == "filter") {
      std::string mode;
      double radius, width, outer, tyre_width;
      Vector origin;
      Quaternion q;
      size_t count;
      std::cin >> mode >> radius >> width >> outer >> tyre_width;
      for (auto & v : origin) {std::cin >> v;}
      for (auto & v : q) {std::cin >> v;}
      std::cin >> count;
      wheels.resize(count);
      for (auto & w : wheels) {std::cin >> w.name >> w.x >> w.y >> w.offset;}
      filter = std::make_unique<WheelReturns>(wheels, radius, width, origin, q, *scan, outer, tyre_width, mode);
    } else if (action == "steer") {
      double time;
      std::cin >> time;
      std::map<std::string, double> angles;
      for (const auto & wheel : wheels) {
        std::string value;
        std::cin >> value;
        angles[wheel.name] = std::stod(value);
      }
      filter->update(time, angles);
    } else if (action == "turn") {
      double time, duration;
      size_t count;
      bool exact;
      std::cin >> time >> duration >> count >> exact;
      Turn turn;
      turn.ranges.resize(scan->count, std::numeric_limits<double>::infinity());
      if (exact) {turn.bearings.resize(scan->count, std::numeric_limits<float>::quiet_NaN());}
      for (size_t k = 0; k < count; ++k) {
        size_t bin;
        std::cin >> bin >> turn.ranges[bin];
        if (exact) {std::cin >> turn.bearings[bin];}
      }
      std::cout << "mask";
      for (const auto bin : filter->mask(turn, time, duration)) {std::cout << ' ' << bin;}
      std::cout << '\n';
    } else {return 1;}
  }
  std::cout << "bad " << reader.bad << '\n';
}
