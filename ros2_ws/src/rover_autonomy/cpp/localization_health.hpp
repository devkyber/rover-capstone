#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "health_defaults.hpp"

namespace rover_autonomy {
constexpr double tau = 6.28318530717958647692;
using Pose = std::array<double, 3>;
using Pair = std::pair<double, double>;

inline double degrees(double angle) {return angle * (360. / tau);}

struct HealthReport {
  int state = 1, observed_state = 1;
  std::vector<std::string> reasons;
  std::optional<double> scan_hz, scan_age, tf_age, jump_age, covariance_age;
  Pair jump{0., 0.};
  std::optional<Pair> trigger_jump, sigma;
  bool covariance_fresh = false;
};

class LocalizationHealth {
public:
  HealthLimits limits;

  void scan(double now, int64_t stamp, double delay)
  {
    clock(now);
    if (stamp <= scan_stamp_) {return;}
    scan_stamp_ = stamp;
    last_scan_ = now - std::max(0., delay);
    if (!first_scan_) {first_scan_ = now;}
    if (scans_.size() == 256) {scans_.pop_front();}
    scans_.push_back(now);
  }

  void transform(double now, int64_t stamp, const std::optional<Pose> & correction, double delay)
  {
    clock(now);
    if (stamp <= 0 || stamp < tf_stamp_ || !correction) {return;}
    if (stamp > tf_stamp_) {
      tf_stamp_ = stamp;
      last_tf_ = now - std::max(0., delay);
    }
    auto old = std::exchange(correction_, correction);
    if (!old || old == correction) {return;}
    const auto & a = *old;
    const auto & b = *correction;
    const auto distance = std::hypot(b[0] - a[0], b[1] - a[1]);
    const auto angle = std::abs(degrees(std::remainder(b[2] - a[2], tau)));
    jump_ = {distance, angle};
    jump_time_ = now;
    if (distance >= limits.lost_jump_m || angle >= limits.lost_jump_deg) {
      trigger_jump(2, now);
    } else if ((distance >= limits.degraded_jump_m || angle >= limits.degraded_jump_deg) &&
      (jump_level_ < 2 || now >= *jump_until_)) {
      trigger_jump(1, now);
    }
  }

  void covariance(double now, int64_t stamp, const std::array<double, 36> & cov, double delay)
  {
    clock(now);
    if (stamp <= pose_stamp) {return;}
    pose_stamp = stamp;
    last_pose_ = now - std::max(0., delay);
    sigma_ = match_sigma(cov);
  }

  HealthReport update(double now)
  {
    clock(now);
    while (!scans_.empty() && scans_.front() <= now - limits.scan_window_s) {scans_.pop_front();}
    HealthReport report;
    if (first_scan_ && now - *first_scan_ >= limits.scan_window_s) {
      report.scan_hz = scans_.size() / limits.scan_window_s;
    }
    report.scan_age = age(now, last_scan_);
    report.tf_age = age(now, last_tf_);
    report.jump_age = age(now, jump_time_);
    report.covariance_age = age(now, last_pose_);
    report.covariance_fresh = sigma_ && *report.covariance_age <= limits.covariance_max_age_s;
    report.sigma = sigma_;
    report.jump = jump_;
    report.trigger_jump = trigger_jump_;
    int observed = 0;
    auto degrade = [&](int level, std::string reason) {
      observed = std::max(observed, level);
      report.reasons.push_back(std::move(reason));
    };
    auto check_age = [&](const std::optional<double> & value, const std::string & source) {
      if (!value || *value >= limits.degraded_age_s) {
        degrade(value.value_or(now - *start_) >= limits.lost_age_s ? 2 : 1,
          source + (value ? "_stale" : "_missing"));
      }
    };
    check_age(report.scan_age, "scan");
    check_age(report.tf_age, "map_odom");
    if (report.scan_hz && *report.scan_hz < limits.min_scan_hz) {degrade(1, "scan_rate");}
    if (jump_until_ && now < *jump_until_) {degrade(jump_level_, "map_odom_jump");}
    if (report.covariance_fresh && (sigma_->first >= limits.degraded_xy_sigma_m ||
      sigma_->second >= limits.degraded_yaw_sigma_deg)) {degrade(1, "scan_match_covariance");}
    if (observed >= level_) {
      level_ = observed;
      better_since_.reset();
    } else {
      if (!better_since_) {better_since_ = now;}
      if (now - *better_since_ >= limits.recovery_s) {
        level_ = observed;
        better_since_.reset();
      } else {
        report.reasons.push_back("recovering");
      }
    }
    report.state = level_;
    report.observed_state = observed;
    return report;
  }

  int64_t pose_stamp = 0;

private:
  static std::optional<Pair> match_sigma(const std::array<double, 36> & c)
  {
    const double xx = c[0], xy = c[1], yx = c[6], yy = c[7], yaw = c[35];
    for (const auto v : {xx, xy, yx, yy, yaw}) {if (!std::isfinite(v)) {return std::nullopt;}}
    if (std::min({xx, yy, yaw}) < 0.) {return std::nullopt;}
    const double major = (xx + yy + std::hypot(xx - yy, xy + yx)) / 2.;
    if (!std::isfinite(major) || major <= 0. || major > xx + yy + 1e-9) {return std::nullopt;}
    return Pair{std::sqrt(major), degrees(std::sqrt(yaw))};
  }

  static std::optional<double> age(double now, const std::optional<double> & stamp)
  {
    return stamp ? std::optional<double>(now - *stamp) : std::nullopt;
  }

  void clock(double now)
  {
    if (now_ && now < *now_) {*this = LocalizationHealth{limits};}
    if (!start_) {start_ = now;}
    now_ = now;
  }

  void trigger_jump(int level, double now)
  {
    jump_level_ = level;
    jump_until_ = now + limits.jump_hold_s;
    trigger_jump_ = jump_;
  }

  explicit LocalizationHealth(HealthLimits config) : limits(config) {}

public:
  LocalizationHealth() = default;

private:
  int64_t scan_stamp_ = 0, tf_stamp_ = 0;
  std::deque<double> scans_;
  std::optional<double> start_, now_, first_scan_, last_scan_, last_tf_, last_pose_;
  std::optional<Pose> correction_;
  std::optional<Pair> sigma_, trigger_jump_;
  Pair jump_{0., 0.};
  std::optional<double> jump_time_, jump_until_, better_since_;
  int level_ = 1, jump_level_ = 0;
};

struct ScanQuality {
  double valid, height;
  std::optional<double> floor, p10, p50, p90;
};

template<class Ranges>
ScanQuality scan_quality(const Ranges & ranges, double angle_min, double increment, double min_range,
  double max_range, double height, double vertical_x, double vertical_y, double offset,
  int sign, const InvertedLimits & limits)
{
  const auto floor_band = std::min(limits.floor_tolerance_m, .4 * std::max(0., height));
  std::vector<double> valid;
  valid.reserve(ranges.size());
  size_t floor = 0;
  for (size_t i = 0; i < ranges.size(); ++i) {
    const auto distance = ranges[i];
    if (!std::isfinite(distance) || !(min_range <= distance && distance < max_range)) {continue;}
    valid.push_back(distance);
    const auto angle = offset + sign * (angle_min + i * increment);
    const auto dz = vertical_x * std::cos(angle) + vertical_y * std::sin(angle);
    const auto range_band = limits.floor_range_tolerance_m + limits.floor_range_tolerance_fraction * distance;
    if (height > 0. && dz < -1e-6 && std::abs(height + distance * dz) <= std::min(floor_band, -dz * range_band)) {
      ++floor;
    }
  }
  ScanQuality quality{double(valid.size()) / std::max<size_t>(1, ranges.size()), height, {}, {}, {}, {}};
  if (!valid.empty()) {
    std::sort(valid.begin(), valid.end());
    quality.floor = double(floor) / valid.size();
    quality.p10 = valid[size_t(.10 * (valid.size() - 1))];
    quality.p50 = valid[size_t(.50 * (valid.size() - 1))];
    quality.p90 = valid[size_t(.90 * (valid.size() - 1))];
  }
  return quality;
}

using Fit = std::optional<std::pair<int64_t, double>>;

inline std::pair<bool, std::string> inverted_report(int64_t episode, double now,
  const std::optional<ScanQuality> & scan, const Fit & match, const Fit & verified,
  const HealthReport & health, int64_t native_stamp, const InvertedLimits & limits, bool near_fit)
{
  if (!scan) {return {false, "inverted_scan_missing"};}
  if (scan->valid < limits.min_valid_fraction) {return {false, "inverted_sparse_returns"};}
  if (scan->floor && *scan->floor >= limits.max_floor_fraction) {return {false, "inverted_floor_returns"};}
  if (!scan->p50 || *scan->p50 < limits.min_median_range_m) {return {false, "inverted_short_range"};}
  if (!health.tf_age || *health.tf_age >= limits.fit_max_age_s) {return {false, "inverted_map_transform_missing"};}
  const auto fresh = [&](int64_t stamp) {
    const double age = now - stamp * 1e-9;
    return stamp >= episode && age >= 0. && age <= limits.fit_max_age_s;
  };
  const auto match_stamp = match && fresh(match->first) ? match->first : 0;
  const auto verified_stamp = verified && fresh(verified->first) ? verified->first : 0;
  const bool suspect = std::any_of(health.reasons.begin(), health.reasons.end(), [](const std::string & reason) {
    return reason == "scan_match_covariance" || reason == "map_odom_jump";
  });
  if (fresh(native_stamp) && native_stamp >= std::max(match_stamp, verified_stamp) &&
    health.covariance_fresh && !suspect) {return {true, "inverted_slam_fit"};}
  if (verified_stamp > match_stamp && !suspect) {return {true, "inverted_map_verified"};}
  if (match_stamp && match_stamp >= verified_stamp) {return {true, "inverted_b5_match"};}
  if (near_fit && !suspect) {return {true, "inverted_still_near_fit"};}
  return {false, "inverted_no_fresh_fit"};
}
}  // namespace rover_autonomy
