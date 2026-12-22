#include "localization_health.hpp"

#include <iomanip>
#include <iostream>

using namespace rover_autonomy;

void print(const std::optional<double> & value)
{
  if (value) {std::cout << *value << ' ';} else {std::cout << "null ";}
}

void report(const HealthReport & value)
{
  std::cout << value.state << ' ' << value.observed_state << ' ' << value.covariance_fresh << ' ';
  for (const auto & field : {value.scan_hz, value.scan_age, value.tf_age, value.jump_age, value.covariance_age}) {
    print(field);
  }
  std::cout << value.jump.first << ' ' << value.jump.second << ' ';
  print(value.trigger_jump ? std::optional<double>(value.trigger_jump->first) : std::nullopt);
  print(value.trigger_jump ? std::optional<double>(value.trigger_jump->second) : std::nullopt);
  print(value.sigma ? std::optional<double>(value.sigma->first) : std::nullopt);
  print(value.sigma ? std::optional<double>(value.sigma->second) : std::nullopt);
  for (const auto & reason : value.reasons) {std::cout << reason << ' ';}
  std::cout << '\n';
}

int main()
{
  std::cout << std::setprecision(17);
  LocalizationHealth health;
  HealthReport evidence;
  std::optional<ScanQuality> quality;
  InvertedLimits limits;
  std::string action;
  while (std::cin >> action) {
    if (action == "scan" || action == "tf" || action == "pose") {
      double now, delay;
      int64_t stamp;
      std::cin >> now >> stamp >> delay;
      if (action == "scan") {health.scan(now, stamp, delay);}
      if (action == "tf") {
        Pose pose;
        for (auto & v : pose) {std::cin >> v;}
        health.transform(now, stamp, pose, delay);
      }
      if (action == "pose") {
        std::array<double, 36> cov{};
        for (const int i : {0, 1, 6, 7, 35}) {std::cin >> cov[i];}
        health.covariance(now, stamp, cov, delay);
      }
    } else if (action == "report") {
      double now;
      std::cin >> now;
      evidence = health.update(now);
      report(evidence);
    } else if (action == "quality") {
      double angle_min, step, minimum, maximum, height, x, y, offset;
      int sign;
      size_t count;
      std::cin >> angle_min >> step >> minimum >> maximum >> height >> x >> y >> offset >> sign >> count;
      std::vector<double> ranges(count);
      for (auto & range : ranges) {
        std::string input;
        std::cin >> input;
        range = std::stod(input);
      }
      quality = scan_quality(ranges, angle_min, step, minimum, maximum, height, x, y, offset, sign, limits);
      print(quality->valid); print(quality->floor); print(quality->p10);
      print(quality->p50); print(quality->p90); print(quality->height);
      std::cout << '\n';
    } else if (action == "inverted") {
      int64_t episode, native, match_stamp, verified_stamp;
      double now;
      bool near;
      std::cin >> episode >> now >> native >> match_stamp >> verified_stamp >> near;
      const Fit match = match_stamp ? Fit({match_stamp, .55}) : std::nullopt;
      const Fit verified = verified_stamp ? Fit({verified_stamp, .68}) : std::nullopt;
      const auto [ok, reason] = inverted_report(episode, now, quality, match, verified, evidence, native, limits, near);
      std::cout << ok << ' ' << reason << '\n';
    } else {return 1;}
  }
}
