#include <memory>
#include <mutex>
#include <string>
#include "goal_integrity.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "nav2_smac_planner/smac_planner_2d.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rover_autonomy
{
// Humble SmacPlanner2D ignores worldToMap(false) before setStart/setGoal.
// Validate with the SAME costmap mutex held across the original planner;
// a static-layer resize cannot invalidate the check before its search.
class CheckedSmacPlanner : public nav2_smac_planner::SmacPlanner2D
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    parent_ = parent;
    name_ = name;
    costmap_ = costmap;
    nav2_smac_planner::SmacPlanner2D::configure(parent, name, tf, costmap);
    // Bounds-only use of GetCostmap: no cell copy or extra grid publication.
    // Humble's stock get_costmap callback does not lock against resize.
    bounds_service_ = parent.lock()->create_service<nav2_msgs::srv::GetCostmap>(
      name + "/get_goal_bounds",
      [this](const std::shared_ptr<nav2_msgs::srv::GetCostmap::Request>,
        std::shared_ptr<nav2_msgs::srv::GetCostmap::Response> response) {
        auto map = costmap_->getCostmap();
        std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
        response->map.header.frame_id = costmap_->getGlobalFrameID();
        response->map.header.stamp = parent_.lock()->now();
        auto & m = response->map.metadata;
        m.origin.position.x = map->getOriginX();
        m.origin.position.y = map->getOriginY();
        m.origin.orientation.w = 1.;
        m.resolution = map->getResolution();
        m.size_x = map->getSizeInCellsX();
        m.size_y = map->getSizeInCellsY();
      });
  }

  void cleanup() override
  {
    bounds_service_.reset();
    nav2_smac_planner::SmacPlanner2D::cleanup();
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    auto map = costmap_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    const GoalBounds bounds{map->getOriginX(), map->getOriginY(), map->getResolution(),
      map->getSizeInCellsX(), map->getSizeInCellsY()};
    const auto frame = costmap_->getGlobalFrameID();
    auto node = parent_.lock();
    if (!node) {return {};}
    if (start.header.frame_id != frame || goal.header.frame_id != frame ||
      !finite_pose(start.pose) || !finite_pose(goal.pose) ||
      !bounds.contains(start.pose.position.x, start.pose.position.y) ||
      !bounds.contains(goal.pose.position.x, goal.pose.position.y))
    {
      RCLCPP_WARN(node->get_logger(), "Goal integrity: rejecting %s start/goal outside current %s grid",
        name_.c_str(), frame.c_str());
      return {};
    }
    auto path = nav2_smac_planner::SmacPlanner2D::createPlan(start, goal);
    const auto tolerance = node->get_parameter(name_ + ".tolerance").as_double();
    if (!valid_goal_path(path, goal, bounds, frame, tolerance)) {
      RCLCPP_WARN(node->get_logger(), "Goal integrity: rejecting %s path frame/bounds/endpoint",
        name_.c_str());
      return {};
    }
    return path;
  }

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr parent_;
  std::string name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  rclcpp::Service<nav2_msgs::srv::GetCostmap>::SharedPtr bounds_service_;
};
}  // namespace rover_autonomy

PLUGINLIB_EXPORT_CLASS(rover_autonomy::CheckedSmacPlanner, nav2_core::GlobalPlanner)
