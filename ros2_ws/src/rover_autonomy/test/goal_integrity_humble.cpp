// Exercise the actual Humble Smac plugin and the loadable BT guard, without actuators.
#include <algorithm>
#include <chrono>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include "behaviortree_cpp_v3/bt_factory.h"
#include "goal_integrity.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "nav2_smac_planner/smac_planner_2d.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

using rover_autonomy::GoalBounds;
using rover_autonomy::valid_goal_path;
using Pose = geometry_msgs::msg::PoseStamped;
using Path = nav_msgs::msg::Path;
using Status = BT::NodeStatus;
using namespace std::chrono_literals;

void require(bool passed, const char * reason)
{
  if (!passed) {throw std::runtime_error(reason);}
}

Pose pose(double x, double y)
{
  Pose result;
  result.header.frame_id = "map";
  result.header.stamp.sec = 10;
  result.pose.position.x = x;
  result.pose.position.y = y;
  result.pose.orientation.w = 1.;
  return result;
}

int dispatches = 0, halts = 0, recoveries = 0;
class RecoveryProbe : public BT::SyncActionNode
{
public:
  using BT::SyncActionNode::SyncActionNode;
  static BT::PortsList providedPorts() {return {};}
  Status tick() override {++recoveries; return Status::SUCCESS;}
};
class FollowProbe : public BT::StatefulActionNode
{
public:
  using BT::StatefulActionNode::StatefulActionNode;
  static BT::PortsList providedPorts() {return {};}
  Status onStart() override {++dispatches; return Status::RUNNING;}
  Status onRunning() override {return Status::RUNNING;}
  void onHalted() override {++halts;}
};

class ComputeProbe : public BT::StatefulActionNode
{
public:
  using BT::StatefulActionNode::StatefulActionNode;
  static BT::PortsList providedPorts() {return {};}
  Status onStart() override {return Status::RUNNING;}
  Status onRunning() override {return Status::SUCCESS;}
  void onHalted() override {}
};

void check_planner()
{
  auto parent = std::make_shared<rclcpp_lifecycle::LifecycleNode>("s3_planner_test");
  auto map_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>("s3_costmap");
  map_ros->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  map_ros->set_parameter(rclcpp::Parameter("global_frame", "map"));
  map_ros->on_configure(rclcpp_lifecycle::State());
  auto map = map_ros->getCostmap();
  const GoalBounds bounds{-1.6338211914196556, -1.670304507941156,
    .05000000074505806, 118, 100};
  map->resizeMap(bounds.width, bounds.height, bounds.resolution, bounds.x, bounds.y);
  std::fill(map->getCharMap(), map->getCharMap() + bounds.width * bounds.height, 0);
  auto start = pose(0., 0.);
  auto target = pose(5.5, .4);

  nav2_smac_planner::SmacPlanner2D raw;
  raw.configure(parent, "raw", nullptr, map_ros);
  const auto wrong = raw.createPlan(start, target);
  if (!wrong.poses.empty()) {
    const auto & end = wrong.poses.back().pose.position;
    require(std::hypot(end.x + .4088211732, end.y - .4546955237) < .003,
      "upstream Smac reproduction differs from recorded index alias");
    std::cout << "Raw Humble Smac reproduced R: " << end.x << ", " << end.y << '\n';
  } else {
    std::cout << "Installed Smac already rejects out-of-bounds R goal\n";
  }
  raw.cleanup();

  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  auto checked = loader.createSharedInstance("rover_autonomy/CheckedSmacPlanner");
  checked->configure(parent, "checked", nullptr, map_ros);
  const std::vector<Pose> outside{target, pose(bounds.x - .01, 0.),
    pose(0., bounds.y - .01), pose(0., bounds.y + bounds.height * bounds.resolution),
    pose(bounds.x + bounds.width * bounds.resolution, 0.)};
  for (const auto & goal : outside) {
    require(checked->createPlan(start, goal).poses.empty(), "out-of-bounds goal escaped planner guard");
    require(checked->createPlan(goal, start).poses.empty(), "out-of-bounds start escaped planner guard");
  }
  auto goal = pose(1., 0.);
  const auto path = checked->createPlan(start, goal);
  require(valid_goal_path(path, goal, bounds, "map", .125), "valid nominal path rejected");
  auto quantized = path;
  quantized.poses.back().pose.position.x = goal.pose.position.x + .32;
  require(valid_goal_path(quantized, goal, bounds, "map", .3), "half-cell endpoint allowance rejected");
  quantized.poses.back().pose.position.x = goal.pose.position.x + .36;
  require(!valid_goal_path(quantized, goal, bounds, "map", .3), "endpoint tolerance exceeded");
  auto bad_frame = goal;
  bad_frame.header.frame_id = "odom";
  require(checked->createPlan(start, bad_frame).poses.empty(), "foreign frame escaped planner guard");
  map->resizeMap(40, 100, bounds.resolution, bounds.x, bounds.y);
  require(checked->createPlan(start, goal).poses.empty(), "resize reused old planner bounds");
  auto bounds_client = parent->create_client<nav2_msgs::srv::GetCostmap>("checked/get_goal_bounds");
  require(bounds_client->wait_for_service(1s), "locked bounds service missing");
  auto future = bounds_client->async_send_request(std::make_shared<nav2_msgs::srv::GetCostmap::Request>());
  require(rclcpp::spin_until_future_complete(parent->get_node_base_interface(), future.future, 1s) ==
    rclcpp::FutureReturnCode::SUCCESS, "locked bounds request did not finish");
  require(future.get()->map.metadata.size_x == 40, "live bounds service missed the resize");
  checked->cleanup();
  checked.reset();
  map_ros->on_cleanup(rclcpp_lifecycle::State());
}

void check_tree(const std::string & plugin)
{
  auto node = std::make_shared<rclcpp::Node>("s3_tree_test");
  auto publisher = node->create_publisher<nav2_msgs::msg::Costmap>(
    "global_costmap/costmap_raw", rclcpp::QoS(1).transient_local().reliable());
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(plugin);
  factory.registerNodeType<FollowProbe>("FollowProbe");
  factory.registerNodeType<ComputeProbe>("ComputeProbe");
  factory.registerNodeType<RecoveryProbe>("RecoveryProbe");
  auto board = BT::Blackboard::create();
  board->set("node", node);
  auto goal = pose(1., 0.);
  Path path;
  path.header = goal.header;
  path.poses = {pose(0., 0.), goal};
  board->set("goal", goal);
  board->set("path_goal", goal);
  board->set("path", path);
  auto tree = factory.createTreeFromText(R"(
    <root main_tree_to_execute="MainTree"><BehaviorTree ID="MainTree">
      <LiveGoalBounds goal="{goal}" grid="{grid}">
        <Fallback>
          <GoalPathValid goal="{goal}" path_goal="{path_goal}" path="{path}" grid="{grid}">
            <FollowProbe/>
          </GoalPathValid>
          <RecoveryProbe/>
        </Fallback>
      </LiveGoalBounds>
    </BehaviorTree></root>)", board);
  nav2_msgs::msg::Costmap map;
  map.header.frame_id = "map";
  map.metadata.origin.position.x = map.metadata.origin.position.y = -2.;
  map.metadata.origin.orientation.w = 1.;
  map.metadata.resolution = .05;
  map.metadata.size_x = map.metadata.size_y = 80;
  map.data.assign(6400, 0);
  auto serve = [&]() {
      return node->create_service<nav2_msgs::srv::GetCostmap>("GridBased/get_goal_bounds",
        [&](const std::shared_ptr<nav2_msgs::srv::GetCostmap::Request>,
          std::shared_ptr<nav2_msgs::srv::GetCostmap::Response> response) {response->map = map;});
    };
  auto service = serve();
  auto advance = [&](std::chrono::milliseconds duration) {
      const auto until = std::chrono::steady_clock::now() + duration;
      do {
        rclcpp::spin_some(node);
        tree.tickRoot();
        std::this_thread::sleep_for(5ms);
      } while (std::chrono::steady_clock::now() < until);
    };
  auto publish = [&]() {
      map.header.stamp = node->now();
      publisher->publish(map);
      std::this_thread::sleep_for(30ms);
    };
  publish();
  advance(500ms);
  require(dispatches == 1, "valid path did not reach FollowPath");
  map.header.stamp = node->now() - rclcpp::Duration::from_seconds(3.);
  publisher->publish(map);
  advance(200ms);
  require(dispatches == 1 && halts == 0 && recoveries == 0,
    "stale unchanged publication falsely cancelled following");
  map.metadata.size_x = 50;  // new +X edge is .5, so the old goal is now outside
  map.data.resize(4000);
  publish();
  advance(200ms);
  require(tree.tickRoot() == Status::FAILURE && halts == 1 && dispatches == 1,
    "live costmap resize did not halt FollowPath");
  map.metadata.size_x = 80;
  map.data.resize(6400);
  auto wrong = path;
  wrong.poses.back() = pose(-.4, .455);
  board->set("path", wrong);  // do not resume before testing the invalid replans
  publish();
  advance(200ms);

  auto rejected = [&]() {
      require(tree.tickRoot() != Status::SUCCESS && dispatches == 1 && recoveries == 0,
        "invalid path reached FollowPath or recovery");
    };
  for (const auto & edge : {pose(-2.01, 0.), pose(2., 0.), pose(0., -2.01), pose(0., 2.)}) {
    board->set("goal", edge);
    board->set("path_goal", edge);
    rejected();
  }
  board->set("goal", goal);
  auto newer = goal;
  newer.header.stamp.sec++;
  board->set("path_goal", newer);
  rejected();  // same endpoint, different goal identity
  board->set("path_goal", goal);
  wrong = path;
  wrong.poses.back() = pose(-.4, .455);
  board->set("path", wrong);
  rejected();
  wrong = path;
  wrong.header.frame_id = "odom";
  board->set("path", wrong);
  rejected();
  wrong = path;
  wrong.poses[0] = pose(-3., 0.);
  board->set("path", wrong);
  rejected();
  map.header.frame_id = "odom";
  publish();
  advance(200ms);
  board->set("path", path);
  rejected();
  map.header.frame_id = "map";
  publish();
  advance(200ms);
  require(tree.tickRoot() == Status::RUNNING && dispatches == 2, "valid replanned path did not resume");
  service.reset();
  advance(800ms);
  require(tree.tickRoot() == Status::RUNNING && halts == 2 && recoveries == 0,
    "missing live bounds failed to halt, or triggered blind recovery");
  tree.haltTree();

  auto identity = factory.createTreeFromText(R"(
    <root main_tree_to_execute="MainTree"><BehaviorTree ID="MainTree">
      <RememberGoal goal="{goal}" path_goal="{remembered}"><ComputeProbe/></RememberGoal>
    </BehaviorTree></root>)", board);
  require(identity.tickRoot() == Status::RUNNING, "planner probe did not start");
  board->set("goal", newer);
  require(identity.tickRoot() == Status::FAILURE, "old in-flight replan relabelled as new goal");
  require(identity.tickRoot() == Status::RUNNING, "new goal did not start a fresh replan");
  require(identity.tickRoot() == Status::SUCCESS, "fresh replan did not finish");
  require(board->get<Pose>("remembered") == newer, "wrong goal provenance stored");
  std::cout << "Four edges, endpoint/frame/identity, in-flight replan and live resize: zero wrong dispatches\n";
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    require(argc > 1, "BT plugin library argument missing");
    check_planner();
    check_tree(argv[1]);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
