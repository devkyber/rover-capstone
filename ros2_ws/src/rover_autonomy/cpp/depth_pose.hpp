#pragma once

#include "depth_geometry.hpp"

namespace rover_autonomy::depth {

// A TF lookup can interpolate across arbitrarily long delivery gaps. Retained
// marks need a bounded bracket from the estimator that owns odom -> base_link.
class PoseHistory {
public:
  static constexpr int64_t max_gap_ns = 100000000;
  bool update(int64_t stamp, const Pose & pose)
  {
    if (stamp <= 0 || !pose.rotation.allFinite() || !pose.translation.allFinite() ||
        (pose.rotation.transpose()*pose.rotation-Matrix::Identity()).norm() > 1.e-5 ||
        std::abs(pose.rotation.determinant()-1.) > 1.e-5) {return false;}
    if (!samples_.empty() && stamp < samples_.back().first-5000000000LL) {return false;}
    const auto it = std::lower_bound(samples_.begin(),samples_.end(),stamp,
      [](const auto & sample, int64_t t) {return sample.first < t;});
    if (it != samples_.end() && it->first == stamp) {return false;}
    samples_.insert(it,{stamp,pose});
    while (samples_.size() > 256) {samples_.pop_front();}
    return true;
  }

  std::optional<Pose> at(int64_t stamp) const
  {
    const auto high = std::lower_bound(samples_.begin(),samples_.end(),stamp,
      [](const auto & sample, int64_t t) {return sample.first < t;});
    if (high != samples_.end() && high->first == stamp) {return high->second;}
    if (high == samples_.begin() || high == samples_.end()) {return {};}
    const auto low = std::prev(high);
    if (high->first-low->first > max_gap_ns) {return {};}
    const double weight = double(stamp-low->first)/double(high->first-low->first);
    return Pose{Eigen::Quaterniond(low->second.rotation).slerp(weight,
      Eigen::Quaterniond(high->second.rotation)).toRotationMatrix(),
      (1.-weight)*low->second.translation+weight*high->second.translation};
  }

  std::optional<std::pair<int64_t,Pose>> latest() const
  {return samples_.empty() ? std::nullopt : std::optional(samples_.back());}

private:
  std::deque<std::pair<int64_t,Pose>> samples_;
};
}  // namespace rover_autonomy::depth
