#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace rover_mppi
{

struct XY
{
  float x{}, y{};

  XY operator+(XY other) const {return {x + other.x, y + other.y};}
  XY operator-(XY other) const {return {x - other.x, y - other.y};}
  XY operator*(float scale) const {return {x * scale, y * scale};}
  float dot(XY other) const {return x * other.x + y * other.y;}
  float norm_sq() const {return dot(*this);}
};

struct PersonCostConfig
{
  float comfort_m{0.50f};
  float minimum_m{0.35f};
  float comfort_weight{8.0f};
  float minimum_weight{35.0f};
  float passing_weight{0.35f};
  float confirmed_scale{1.25f};
};

struct PersonTrack
{
  XY position, velocity;
  float radius;
  bool confirmed;
};

struct PersonCost
{
  std::vector<XY> positions;
  XY person_heading, route_right;
  float comfort_sq{}, inverse_comfort_sq{}, inverse_minimum_sq{};
  float comfort_weight{}, minimum_weight{}, ahead_weight{}, left_weight{}, inverse_comfort{};
};

inline float encounter_distance_sq(const PersonTrack & person, XY robot, float horizon)
{
  const XY offset = person.position - robot;
  const float time = std::clamp(-offset.dot(person.velocity) / person.velocity.norm_sq(),
    0.0f, horizon);
  return (offset + person.velocity * time).norm_sq();
}

inline void prepare_person(
  PersonCost & out, const PersonTrack & person, XY route_forward, float robot_radius,
  float dt, std::size_t steps, const PersonCostConfig & config)
{
  out.positions.clear();
  const float speed_sq = person.velocity.norm_sq();
  if (speed_sq <= 0.0f) {
    return;
  }
  out.positions.resize(steps);
  for (std::size_t i = 0; i < steps; ++i) {
    // Humble integrates one model step into trajectory column zero.
    out.positions[i] = person.position + person.velocity * ((i + 1) * dt);
  }
  const float scale = person.confirmed ? config.confirmed_scale : 1.0f;
  const float radii = robot_radius + person.radius;
  const float comfort = radii + config.comfort_m * std::max(1.0f, scale);
  const float minimum = radii + config.minimum_m;
  out.comfort_sq = comfort * comfort;
  out.inverse_comfort_sq = 1.0f / out.comfort_sq;
  out.inverse_minimum_sq = 1.0f / (minimum * minimum);
  out.inverse_comfort = 1.0f / comfort;
  out.person_heading = person.velocity * (1.0f / std::sqrt(speed_sq));
  out.route_right = {route_forward.y, -route_forward.x};
  const float parallel = std::min(1.0f, std::abs(route_forward.dot(out.person_heading)));
  out.comfort_weight = config.comfort_weight * scale;
  out.minimum_weight = config.minimum_weight * scale;
  // Crossing: penalize being ahead of the person. Parallel or head-on:
  // prefer the rover's right. Blend the two so small heading changes are smooth.
  out.ahead_weight = config.passing_weight * out.comfort_weight * (1.0f - parallel);
  out.left_weight = config.passing_weight * out.comfort_weight * parallel;
}

inline float person_step_cost(const PersonCost & person, XY offset)
{
  const float distance_sq = offset.norm_sq();
  if (distance_sq >= person.comfort_sq) {
    return 0.0f;
  }
  const float comfort = 1.0f - distance_sq * person.inverse_comfort_sq;
  const float close = std::max(0.0f, 1.0f - distance_sq * person.inverse_minimum_sq);
  const float ahead = std::max(0.0f, offset.dot(person.person_heading));
  const float left = std::max(0.0f, -offset.dot(person.route_right));
  return (person.comfort_weight + (person.ahead_weight * ahead + person.left_weight * left) *
    person.inverse_comfort) * comfort * comfort + person.minimum_weight * close * close;
}

template<typename PositionAt>
float person_trajectory_cost(const PersonCost & person, PositionAt position_at)
{
  if (person.positions.empty()) {
    return 0.0f;
  }
  float sum = 0.0f, peak = 0.0f;
  for (std::size_t i = 0; i < person.positions.size(); ++i) {
    const float cost = person_step_cost(person, position_at(i) - person.positions[i]);
    sum += cost;
    peak = std::max(peak, cost);
  }
  // A short close pass still counts. The mean differentiates trajectories
  // with the same nearest approach by how long they stay close.
  return peak + sum / static_cast<float>(person.positions.size());
}

}  // namespace rover_mppi
