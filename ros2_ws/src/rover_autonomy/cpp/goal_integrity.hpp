#pragma once

#include <cmath>
#include <string>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

namespace rover_autonomy
{
struct GoalBounds
{
  double x, y, resolution;
  unsigned int width, height;

  bool contains(double px, double py) const
  {
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(resolution) &&
           resolution > 0. && width > 0 && height > 0 &&
           std::isfinite(px) && std::isfinite(py) &&
           px >= x && py >= y && px < x + width * resolution && py < y + height * resolution;
  }
};

inline bool finite_pose(const geometry_msgs::msg::Pose & p)
{
  const auto & q = p.orientation;
  return std::isfinite(p.position.x) && std::isfinite(p.position.y) &&
         std::isfinite(p.position.z) && std::isfinite(q.x) && std::isfinite(q.y) &&
         std::isfinite(q.z) && std::isfinite(q.w) &&
         std::abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) < 1e-3;
}

inline bool valid_goal_path(
  const nav_msgs::msg::Path & path, const geometry_msgs::msg::PoseStamped & goal,
  const GoalBounds & bounds, const std::string & frame, double tolerance)
{
  if (goal.header.frame_id != frame || path.header.frame_id != frame ||
    !finite_pose(goal.pose) || !bounds.contains(goal.pose.position.x, goal.pose.position.y) ||
    path.poses.empty() || !std::isfinite(tolerance) || tolerance < 0.)
  {
    return false;
  }
  for (const auto & p : path.poses) {
    if (p.header.frame_id != frame || !finite_pose(p.pose) ||
      !bounds.contains(p.pose.position.x, p.pose.position.y))
    {
      return false;
    }
  }
  const auto & end = path.poses.back().pose;
  // Smac's tolerance is in cell coordinates; allow the half-cell diagonal
  // introduced by mapToWorld even for KnownSpace's zero search tolerance.
  return std::hypot(end.position.x - goal.pose.position.x, end.position.y - goal.pose.position.y)
         <= tolerance + bounds.resolution * std::sqrt(.5) + 1e-6;
}
}  // namespace rover_autonomy
