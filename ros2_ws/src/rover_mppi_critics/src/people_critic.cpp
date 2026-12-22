#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <utility>
#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/create_publisher.hpp"
#include "rover_interfaces/msg/moving_person_array.hpp"
#include "rover_interfaces/msg/people_critic_stats.hpp"
#include "tf2/utils.h"

#include "people_cost.hpp"

namespace mppi::critics
{

class PeopleCritic : public CriticFunction
{
public:
  void initialize() override
  {
    auto get = parameters_handler_->getParamGetter(name_);
    const rover_mppi::PersonCostConfig defaults;
    get(config_.comfort_m, "comfort_m", defaults.comfort_m, ParameterType::Static);
    get(config_.minimum_m, "minimum_m", defaults.minimum_m, ParameterType::Static);
    get(config_.comfort_weight, "comfort_weight", defaults.comfort_weight, ParameterType::Static);
    get(config_.minimum_weight, "minimum_weight", defaults.minimum_weight, ParameterType::Static);
    get(config_.passing_weight, "passing_weight", defaults.passing_weight, ParameterType::Static);
    get(config_.confirmed_scale, "confirmed_scale", defaults.confirmed_scale, ParameterType::Static);
    for (float value : {config_.comfort_m, config_.minimum_m, config_.comfort_weight,
      config_.minimum_weight, config_.passing_weight, config_.confirmed_scale})
    {
      if (!std::isfinite(value) || value <= 0.0f) {
        throw std::invalid_argument("PeopleCritic settings must be finite and positive");
      }
    }
    if (config_.minimum_m >= config_.comfort_m) {
      throw std::invalid_argument("PeopleCritic minimum_m must be less than comfort_m");
    }

    auto node = parent_.lock();
    clock_ = node->get_clock();
    const auto latest_only = rclcpp::SensorDataQoS().keep_last(1);
    tracks_ = node->create_subscription<TrackArray>("/people/tracks", latest_only,
      [this](TrackArray::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = std::move(msg);
      });
    stats_ = rclcpp::create_publisher<Stats>(*node, "~/people_critic_stats", latest_only);
  }

  void score(CriticData & data) override
  {
    const auto started = std::chrono::steady_clock::now();
    const auto now = clock_->now();
    const auto & x = data.trajectories.x;
    const auto & y = data.trajectories.y;
    const std::size_t batch = x.shape(0);
    const auto [count, steps] = prepare(data, now);
    float sum = 0.0f, max = 0.0f;
    if (count) {
      for (std::size_t b = 0; b < batch; ++b) {
        float cost = 0.0f;
        for (std::size_t i = 0; i < count; ++i) {
          cost += rover_mppi::person_trajectory_cost(people_[i], [&](std::size_t t) {
            return rover_mppi::XY{x(b, t), y(b, t)};
          });
        }
        data.costs(b) += cost;
        sum += cost;
        max = std::max(max, cost);
      }
    }
    if (stats_->get_subscription_count()) {
      Stats stats;
      stats.header.stamp = now;
      stats.header.frame_id = data.state.pose.header.frame_id;
      stats.tracks = count;
      stats.trajectories = batch;
      stats.prediction_steps = steps;
      stats.elapsed_us = std::chrono::duration<float, std::micro>(
        std::chrono::steady_clock::now() - started).count();
      stats.mean_cost = batch ? sum / static_cast<float>(batch) : 0.0f;
      stats.max_cost = max;
      stats_->publish(stats);
    }
  }

private:
  using TrackArray = rover_interfaces::msg::MovingPersonArray;
  using Stats = rover_interfaces::msg::PeopleCriticStats;
  using XY = rover_mppi::XY;

  static XY route_forward(const CriticData & data, XY robot)
  {
    for (std::size_t i = 1; i < data.path.x.size(); ++i) {
      const XY offset = XY{data.path.x(i), data.path.y(i)} - robot;
      const float length_sq = offset.norm_sq();
      if (length_sq > 0.20f * 0.20f) {
        return offset * (1.0f / std::sqrt(length_sq));
      }
    }
    const auto & q = data.state.pose.pose.orientation;
    const double yaw = tf2::getYaw(tf2::Quaternion(q.x, q.y, q.z, q.w));
    return {static_cast<float>(std::cos(yaw)), static_cast<float>(std::sin(yaw))};
  }

  std::pair<std::size_t, std::size_t> prepare(const CriticData & data, const rclcpp::Time & now)
  {
    TrackArray::ConstSharedPtr snapshot;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      snapshot = latest_;
    }
    const auto & pose = data.state.pose;
    if (!snapshot || snapshot->people.empty() || snapshot->header.frame_id != pose.header.frame_id ||
      !std::isfinite(snapshot->horizon_s) || snapshot->horizon_s <= 0.0f ||
      !std::isfinite(data.model_dt) || data.model_dt <= 0.0f)
    {
      return {0, 0};
    }
    const float age = (now - rclcpp::Time(snapshot->header.stamp, now.get_clock_type())).seconds();
    if (age < 0.0f) {
      return {0, 0};
    }
    const std::size_t rollout_steps = data.trajectories.x.shape(1);
    const std::size_t steps = std::min(static_cast<float>(rollout_steps),
      std::floor(snapshot->horizon_s / data.model_dt + 1e-5f));
    if (steps == 0) {
      return {0, 0};
    }
    const XY robot{static_cast<float>(pose.pose.position.x), static_cast<float>(pose.pose.position.y)};
    candidates_.clear();
    for (const auto & p : snapshot->people) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.vx) ||
        !std::isfinite(p.vy) || !std::isfinite(p.radius_m) || p.radius_m < 0.0f ||
        !std::isfinite(p.valid_for_s) || age >= p.valid_for_s)
      {
        continue;
      }
      rover_mppi::PersonTrack track{{p.x, p.y}, {p.vx, p.vy}, p.radius_m, p.confirmed};
      if (track.velocity.norm_sq() <= 0.0f) {
        continue;
      }
      track.position = track.position + track.velocity * age;
      const float distance = std::sqrt(rover_mppi::encounter_distance_sq(track, robot,
        steps * data.model_dt)) - track.radius;
      candidates_.push_back({distance, track});
    }
    if (candidates_.empty()) {
      return {0, 0};
    }
    const std::size_t count = std::min(people_.size(), candidates_.size());
    std::partial_sort(candidates_.begin(), candidates_.begin() + count, candidates_.end(),
      [](const Candidate & a, const Candidate & b) {return a.distance < b.distance;});
    const auto forward = route_forward(data, robot);
    const float radius = costmap_ros_->getLayeredCostmap()->getCircumscribedRadius();
    for (std::size_t i = 0; i < count; ++i) {
      rover_mppi::prepare_person(people_[i], candidates_[i].track, forward, radius,
        data.model_dt, steps, config_);
    }
    return {count, steps};
  }

  struct Candidate
  {
    float distance;
    rover_mppi::PersonTrack track;
  };

  rover_mppi::PersonCostConfig config_;
  std::array<rover_mppi::PersonCost, 3> people_;
  std::vector<Candidate> candidates_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<Stats>::SharedPtr stats_;
  std::mutex mutex_;
  TrackArray::ConstSharedPtr latest_;
  rclcpp::Subscription<TrackArray>::SharedPtr tracks_;
};

}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::PeopleCritic, mppi::critics::CriticFunction)
