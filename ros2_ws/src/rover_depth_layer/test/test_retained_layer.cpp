#include <chrono>
#include <cstring>
#include <thread>
#include <vector>
#include <gtest/gtest.h>
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "pluginlib/class_loader.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

using namespace std::chrono_literals;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

TEST(RetainedLayer, repaints_only_snapshot_cells_after_slam_grid_changes)
{
  rclcpp::init(0, nullptr);
  struct Shutdown {~Shutdown() {rclcpp::shutdown();}} shutdown;
  auto node = std::make_shared<nav2_util::LifecycleNode>("test_map_depth_costmap", "");
  auto source = std::make_shared<rclcpp::Node>("test_grid_snapshot_source");
  using Cloud = sensor_msgs::msg::PointCloud2;
  auto pub = source->create_publisher<Cloud>("/depth/objects", rclcpp::QoS(1).transient_local());
  auto send = [&](bool occupied) {
      Cloud cloud;
      cloud.header.frame_id = "map";
      cloud.header.stamp = source->now();
      cloud.height = 1;
      sensor_msgs::PointCloud2Modifier builder(cloud);
      builder.setPointCloud2FieldsByString(1, "xyz");
      builder.resize(occupied ? 1 : 0);
      if (occupied) {
        const float x = 1.3125f, y = 1.4375f;
        std::memcpy(cloud.data.data(), &x, sizeof(x));
        std::memcpy(cloud.data.data() + sizeof(x), &y, sizeof(y));
      }
      pub->publish(cloud);
    };
  tf2_ros::Buffer tf(node->get_clock());
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader("nav2_costmap_2d", "nav2_costmap_2d::Layer");
  nav2_costmap_2d::LayeredCostmap map("map", false, true);
  map.resizeMap(32, 32, .125, 0., 0.);
  auto layer = loader.createSharedInstance("rover_depth_layer::RetainedObstacleLayer");
  layer->initialize(&map, "depth_objects", &tf, node, nullptr);
  map.addPlugin(layer);
  EXPECT_FALSE(layer->isClearable());
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(source);
  exec.add_node(node->get_node_base_interface());
  auto wait_for = [&](unsigned int x, unsigned int y, unsigned char expected) {
      auto until = std::chrono::steady_clock::now() + 3s;
      do {
        exec.spin_some();
        map.updateMap(0., 0., 0.);
        if (map.getCostmap()->getCost(x, y) == expected) {return true;}
        std::this_thread::sleep_for(10ms);
      } while (std::chrono::steady_clock::now() < until);
      return false;
    };

  send(true);
  ASSERT_TRUE(wait_for(10, 11, LETHAL_OBSTACLE));
  // A SLAM resize changes indices, not the world position of the snapshot.
  map.resizeMap(34, 36, .125, -.25, -.125, true);
  map.updateMap(0., 0., 0.);
  EXPECT_EQ(map.getCostmap()->getCost(12, 12), LETHAL_OBSTACLE);
  EXPECT_EQ(map.getCostmap()->getCost(13, 12), NO_INFORMATION);

  // Withdrawal belongs to the producer's replacement snapshot. A later grid
  // change must not resurrect its old mark or turn unknown space into free.
  send(false);
  ASSERT_TRUE(wait_for(12, 12, NO_INFORMATION));
  map.resizeMap(36, 36, .125, -.25, -.125, true);
  map.updateMap(0., 0., 0.);
  EXPECT_EQ(map.getCostmap()->getCost(12, 12), NO_INFORMATION);
  EXPECT_EQ(map.getCostmap()->getCost(13, 12), NO_INFORMATION);
}

TEST(RetainedLayer, durable_snapshots_withdraw_only_own_cost_and_preserve_unknown)
{
  rclcpp::init(0, nullptr);
  struct Shutdown {~Shutdown() {rclcpp::shutdown();}} shutdown;
  auto options = rclcpp::NodeOptions().parameter_overrides({
    rclcpp::Parameter("ess_objects.topic", "/depth/ess/obstacles"),
    rclcpp::Parameter("ess_objects.durable", false), rclcpp::Parameter("ess_objects.snapshot_ttl", 1.0),
    rclcpp::Parameter("terrain_caution.topic", "/depth/terrain_caution"),
    rclcpp::Parameter("terrain_caution.durable", false), rclcpp::Parameter("terrain_caution.snapshot_ttl", 1.0),
    rclcpp::Parameter("terrain_caution.cost", 120)});
  auto cost_node = std::make_shared<nav2_util::LifecycleNode>("test_retained_costmap", "", options);
  auto node = std::make_shared<rclcpp::Node>("test_retained_source");
  using Cloud = sensor_msgs::msg::PointCloud2;
  auto pub = node->create_publisher<Cloud>("/depth/objects", rclcpp::QoS(1).transient_local());
  auto supplemental = node->create_publisher<Cloud>("/depth/ess/obstacles", rclcpp::QoS(1).best_effort());
  auto caution = node->create_publisher<Cloud>("/depth/terrain_caution", rclcpp::QoS(1).best_effort());
  auto send = [&](const auto & publisher, std::vector<float> xs) {
      Cloud cloud;
      cloud.header.frame_id = "odom";
      cloud.header.stamp = node->now();
      cloud.height = 1;
      sensor_msgs::PointCloud2Modifier builder(cloud);
      builder.setPointCloud2FieldsByString(1, "xyz");
      builder.resize(xs.size());
      for (size_t i = 0; i < xs.size(); ++i) {
        const float y = 1.25f;
        std::memcpy(&cloud.data[i*cloud.point_step], &xs[i], 4);
        std::memcpy(&cloud.data[i*cloud.point_step+4], &y, 4);
      }
      publisher->publish(cloud);
    };
  send(pub,{1.25f,2.25f});
  tf2_ros::Buffer tf(cost_node->get_clock());
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader("nav2_costmap_2d", "nav2_costmap_2d::Layer");
  nav2_costmap_2d::LayeredCostmap map("odom", false, true);
  map.resizeMap(32,32,.125,0.,0.);
  auto layer = loader.createSharedInstance("rover_depth_layer::RetainedObstacleLayer");
  layer->initialize(&map, "depth_objects", &tf, cost_node, nullptr);
  map.addPlugin(layer);
  auto ess = loader.createSharedInstance("rover_depth_layer::RetainedObstacleLayer");
  ess->initialize(&map, "ess_objects", &tf, cost_node, nullptr);
  map.addPlugin(ess);
  auto terrain = loader.createSharedInstance("rover_depth_layer::RetainedObstacleLayer");
  terrain->initialize(&map, "terrain_caution", &tf, cost_node, nullptr);
  map.addPlugin(terrain);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.add_node(cost_node->get_node_base_interface());
  auto wait_for = [&](unsigned int x, unsigned char expected) {
      auto until = std::chrono::steady_clock::now() + 3s;
      do {
        exec.spin_some();
        map.updateMap(0.,0.,0.);
        if (map.getCostmap()->getCost(x,10) == expected) {return true;}
        std::this_thread::sleep_for(10ms);
      } while (std::chrono::steady_clock::now() < until);
      return false;
    };
  ASSERT_TRUE(wait_for(10,LETHAL_OBSTACLE));
  EXPECT_EQ(map.getCostmap()->getCost(18,10), LETHAL_OBSTACLE);
  // A graded terrain mark paints its own cost on measured ground and never
  // lowers an obstacle another layer marked in the same cell.
  for (int i=0; i<100 && !caution->get_subscription_count(); ++i) {
    std::this_thread::sleep_for(10ms);
  }
  send(caution,{0.5625f,2.25f});
  ASSERT_TRUE(wait_for(4,120));
  EXPECT_EQ(map.getCostmap()->getCost(18,10), LETHAL_OBSTACLE);
  map.getCostmap()->resetMap(0, 0, 32, 32);
  layer->reset();
  ASSERT_TRUE(wait_for(10,LETHAL_OBSTACLE));
  EXPECT_EQ(map.getCostmap()->getCost(18,10), LETHAL_OBSTACLE);
  send(pub,{2.25f});
  ASSERT_TRUE(wait_for(10,NO_INFORMATION));
  EXPECT_EQ(map.getCostmap()->getCost(18,10), LETHAL_OBSTACLE);
  for (int i=0; i<100 && !supplemental->get_subscription_count(); ++i) {
    std::this_thread::sleep_for(10ms);
  }
  send(supplemental,{2.25f,3.25f});
  ASSERT_TRUE(wait_for(26,LETHAL_OBSTACLE));
  send(pub,{});
  // Both layers marked x=18. A native withdrawal must preserve the still
  // live supplementary cost and both revert to unknown after ESS's timeout.
  for (int i=0; i<10; ++i) {exec.spin_some(); map.updateMap(0.,0.,0.); std::this_thread::sleep_for(10ms);}
  EXPECT_EQ(map.getCostmap()->getCost(18,10), LETHAL_OBSTACLE);
  ASSERT_TRUE(wait_for(26,NO_INFORMATION));
  EXPECT_EQ(map.getCostmap()->getCost(18,10), NO_INFORMATION);
}

TEST(RetainedLayer, executor_can_finish_selected_cloud_after_layer_cleanup)
{
  rclcpp::init(0, nullptr);
  struct Shutdown {~Shutdown() {rclcpp::shutdown();}} shutdown;
  auto node = std::make_shared<nav2_util::LifecycleNode>("test_retained_cleanup", "");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  tf2_ros::Buffer tf(node->get_clock());
  nav2_costmap_2d::LayeredCostmap map("odom", false, true);
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader("nav2_costmap_2d", "nav2_costmap_2d::Layer");
  auto layer = loader.createSharedInstance("rover_depth_layer::RetainedObstacleLayer");
  layer->initialize(&map, "depth_objects", &tf, node, group);
  // rclcpp::AnyExecutable holds the selected subscription even after the layer
  // releases it. Force that ordering without depending on thread timing.
  auto pending = group->find_subscription_ptrs_if([](const auto &) {return true;});
  ASSERT_TRUE(pending);
  std::weak_ptr<nav2_costmap_2d::Layer> destroyed = layer;
  layer.reset();
  ASSERT_TRUE(destroyed.expired());

  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  msg->header.frame_id = "odom";
  msg->header.stamp = node->now();
  msg->height = 1;
  sensor_msgs::PointCloud2Modifier builder(*msg);
  builder.setPointCloud2FieldsByString(1, "xyz");
  builder.resize(0);
  std::shared_ptr<void> payload = msg;
  EXPECT_NO_THROW(pending->handle_message(payload, rclcpp::MessageInfo(rmw_message_info_t{})));
}
