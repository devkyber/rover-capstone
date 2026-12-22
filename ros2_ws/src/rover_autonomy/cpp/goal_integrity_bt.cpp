#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include "behaviortree_cpp_v3/bt_factory.h"
#include "goal_integrity.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rover_autonomy
{
// Keep the exact request (including its stamp) through asynchronous replans.
// Reading {goal} only when ComputePath returns would relabel an old result.
class RememberGoal : public BT::DecoratorNode
{
public:
  RememberGoal(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::DecoratorNode(name, conf) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("path_goal")};
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseStamped goal;
    if (!getInput("goal", goal)) {return BT::NodeStatus::FAILURE;}
    if (child_node_->status() == BT::NodeStatus::IDLE) {requested_ = goal;}
    if (!requested_ || goal != *requested_) {
      resetChild();
      requested_.reset();
      return BT::NodeStatus::FAILURE;
    }
    const auto result = child_node_->executeTick();
    if (result == BT::NodeStatus::SUCCESS) {setOutput("path_goal", *requested_);}
    if (result != BT::NodeStatus::RUNNING) {resetChild(); requested_.reset();}
    return result;
  }

  void halt() override
  {
    requested_.reset();
    BT::DecoratorNode::halt();
  }

private:
  std::optional<geometry_msgs::msg::PoseStamped> requested_;
};

// Outside ALL recovery nodes: absent bounds halt children without clearing or
// backing up. The planner answers under the same mutex as its Smac bounds check.
class LiveGoalBounds : public BT::DecoratorNode
{
public:
  LiveGoalBounds(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::DecoratorNode(name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    client_ = node_->create_client<nav2_msgs::srv::GetCostmap>(
      "GridBased/get_goal_bounds", rmw_qos_profile_services_default, group_);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::OutputPort<nav2_msgs::msg::Costmap::SharedPtr>("grid")};
  }

  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    const auto now = std::chrono::steady_clock::now();
    // One small bounds request at 10 Hz; reuse a response for at most .5 s.
    // A missing response never authorizes movement or recovery manoeuvres.
    if (pending_ && now - requested_ > std::chrono::seconds(1)) {
      client_->remove_pending_request(request_id_);
      pending_ = false;
    }
    if (!pending_ && now - requested_ >= std::chrono::milliseconds(100) && client_->service_is_ready()) {
      requested_ = now;
      pending_ = true;
      request_id_ = client_->async_send_request(
        std::make_shared<nav2_msgs::srv::GetCostmap::Request>(),
        [this](rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedFuture future) {
          map_ = std::make_shared<nav2_msgs::msg::Costmap>(future.get()->map);
          // Age from request time includes service/transport latency.
          received_ = requested_;
          pending_ = false;
        }).request_id;
    }
    geometry_msgs::msg::PoseStamped goal;
    if (!map_ || now - received_ > std::chrono::milliseconds(500)) {
      resetChild();
      return BT::NodeStatus::RUNNING;
    }
    const auto & m = map_->metadata;
    const auto & q = m.origin.orientation;
    const GoalBounds bounds{m.origin.position.x, m.origin.position.y, m.resolution, m.size_x, m.size_y};
    const bool geometry = finite_pose(m.origin) && std::abs(q.x) + std::abs(q.y) + std::abs(q.z) < 1e-6 &&
      std::abs(std::abs(q.w) - 1.) < 1e-6 && m.size_x > 0 && m.size_y > 0 &&
      std::isfinite(m.resolution) && m.resolution > 0;
    if (!geometry) {
      resetChild();
      return BT::NodeStatus::RUNNING;
    }
    if (!getInput("goal", goal) || goal.header.frame_id != map_->header.frame_id ||
      !finite_pose(goal.pose) || !bounds.contains(goal.pose.position.x, goal.pose.position.y))
    {
      resetChild();
      return BT::NodeStatus::FAILURE;  // confirmed invalid goal, outside recovery
    }
    setOutput("grid", map_);
    const auto status = child_node_->executeTick();
    if (status != BT::NodeStatus::RUNNING) {resetChild();}
    return status;
  }

  void halt() override
  {
    map_.reset();  // re-entry must revalidate, even for the same goal
    if (pending_) {client_->remove_pending_request(request_id_); pending_ = false;}
    BT::DecoratorNode::halt();
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr client_;
  nav2_msgs::msg::Costmap::SharedPtr map_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::chrono::steady_clock::time_point requested_{}, received_{};
  bool pending_{false};
  int64_t request_id_{0};
};

// Check before EVERY child tick and explicitly halt the controller when invalid.
// RUNNING allows replans without sending the failure into clear/backup recovery.
class GoalPathValid : public BT::DecoratorNode
{
public:
  GoalPathValid(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::DecoratorNode(name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    node_->get_parameter_or("goal_endpoint_tolerance", tolerance_, .3);
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("path_goal"),
      BT::InputPort<nav2_msgs::msg::Costmap::SharedPtr>("grid")};
  }

  BT::NodeStatus tick() override
  {
    nav_msgs::msg::Path path;
    geometry_msgs::msg::PoseStamped goal, path_goal;
    nav2_msgs::msg::Costmap::SharedPtr map;
    bool valid = getInput("path", path) && getInput("goal", goal) &&
      getInput("path_goal", path_goal) && goal == path_goal && getInput("grid", map) && map;
    if (valid) {
      const auto & m = map->metadata;
      const GoalBounds bounds{m.origin.position.x, m.origin.position.y, m.resolution, m.size_x, m.size_y};
      valid = valid_goal_path(path, goal, bounds, map->header.frame_id, tolerance_);
    }
    if (!valid) {
      resetChild();
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
        "Goal integrity: blocked FollowPath (identity/frame/current bounds/endpoint), goal stamp %d.%09u",
        goal.header.stamp.sec, goal.header.stamp.nanosec);
      return BT::NodeStatus::RUNNING;
    }
    const auto status = child_node_->executeTick();
    if (status != BT::NodeStatus::RUNNING) {resetChild();}
    return status;
  }

private:
  rclcpp::Node::SharedPtr node_;
  double tolerance_;
};
}  // namespace rover_autonomy

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<rover_autonomy::RememberGoal>("RememberGoal");
  factory.registerNodeType<rover_autonomy::LiveGoalBounds>("LiveGoalBounds");
  factory.registerNodeType<rover_autonomy::GoalPathValid>("GoalPathValid");
}
