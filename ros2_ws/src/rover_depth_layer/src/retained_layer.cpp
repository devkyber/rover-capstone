#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/LinearMath/Transform.h"
#include "rover_depth_layer/snapshot_costs.hpp"

namespace rover_depth_layer
{
class RetainedObstacleLayer : public nav2_costmap_2d::Layer
{
  using Cloud = sensor_msgs::msg::PointCloud2;
  struct Snapshot {std::string frame; int64_t stamp; std::vector<Point> points;};
  // A Humble costmap destroys its layers before stopping the callback executor.
  // The executor may still own a subscription selected just before teardown.
  struct Inbox
  {
    explicit Inbox(rclcpp::Clock::SharedPtr source_clock) : clock(std::move(source_clock)) {}
    rclcpp::Clock::SharedPtr clock;
    std::mutex mutex;
    std::shared_ptr<const Snapshot> latest;
  };

  void onInitialize() override
  {
    auto node = node_.lock();
    if (!node) {throw std::runtime_error("costmap node unavailable");}
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("topic", rclcpp::ParameterValue(std::string("/depth/objects")));
    declareParameter("durable", rclcpp::ParameterValue(true));
    declareParameter("snapshot_ttl", rclcpp::ParameterValue(0.0));
    declareParameter("mark_radius", rclcpp::ParameterValue(0.0));
    declareParameter("preserve_unknown", rclcpp::ParameterValue(false));
    // Cost painted at each point. LETHAL (254) for obstacles; a lower value
    // marks measured terrain the rover can cross but should prefer to avoid.
    declareParameter("cost", rclcpp::ParameterValue(static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE)));
    std::string topic;
    bool durable;
    node->get_parameter(name_ + ".enabled", enabled_);
    node->get_parameter(name_ + ".topic", topic);
    node->get_parameter(name_ + ".durable", durable);
    node->get_parameter(name_ + ".snapshot_ttl", ttl_);
    node->get_parameter(name_ + ".mark_radius", radius_);
    node->get_parameter(name_ + ".preserve_unknown", preserve_unknown_);
    int cost = nav2_costmap_2d::LETHAL_OBSTACLE;
    node->get_parameter(name_ + ".cost", cost);
    if (cost < 1 || cost > nav2_costmap_2d::LETHAL_OBSTACLE) {throw std::invalid_argument("cost must be 1..254");}
    cost_ = static_cast<unsigned char>(cost);
    if (!(std::isfinite(ttl_) && ttl_ >= 0)) {throw std::invalid_argument("invalid snapshot_ttl");}
    if (!(std::isfinite(radius_) && radius_ >= 0)) {throw std::invalid_argument("invalid mark_radius");}
    rclcpp::QoS qos(1);
    if (durable) {qos.transient_local();} else {qos.best_effort();}
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    inbox_ = std::make_shared<Inbox>(clock_);
    subscription_ = node->create_subscription<Cloud>(
      topic, qos, [inbox = inbox_](Cloud::ConstSharedPtr cloud) {receive(*inbox, *cloud);}, options);
    current_ = true;
  }

  static void receive(Inbox & inbox, const Cloud & msg)
  {
    // All rover publishers use a packed XYZ float32 row. Reject malformed
    // snapshots as a whole so truncation cannot be mistaken for removals.
    if (msg.header.frame_id.empty() || msg.is_bigendian || msg.height != 1 ||
      msg.point_step < 12 || static_cast<uint64_t>(msg.width)*msg.point_step > msg.row_step ||
      msg.data.size() < msg.row_step) {return;}
    uint32_t offsets[3] = {};
    const char * fields[] = {"x", "y", "z"};
    for (unsigned n = 0; n < 3; ++n) {
      auto it = std::find_if(msg.fields.begin(), msg.fields.end(),
        [&](const auto & f) {return f.name == fields[n];});
      if (it == msg.fields.end() || it->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        it->count != 1 || it->offset > msg.point_step - sizeof(float)) {return;}
      offsets[n] = it->offset;
    }
    auto s = std::make_shared<Snapshot>();
    s->frame = msg.header.frame_id;
    s->stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    if (s->stamp > inbox.clock->now().nanoseconds() + 50000000LL) {return;}
    s->points.reserve(msg.width);
    for (unsigned i = 0; i < msg.width; ++i) {
      float v[3];
      for (unsigned n = 0; n < 3; ++n) {
        std::memcpy(&v[n], msg.data.data() + static_cast<size_t>(i)*msg.point_step + offsets[n], sizeof(float));
      }
      if (!(std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]))) {return;}
      s->points.push_back({v[0], v[1], v[2]});
    }
    std::lock_guard<std::mutex> lock(inbox.mutex);
    if (!inbox.latest || s->stamp >= inbox.latest->stamp) {inbox.latest = std::move(s);}
  }

public:
  bool isClearable() override {return false;}
  void reset() override {repaint_.store(true);}

  void updateBounds(double, double, double, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    if (!enabled_) {return;}
    std::shared_ptr<const Snapshot> latest;
    {
      std::lock_guard<std::mutex> lock(inbox_->mutex);
      latest = inbox_->latest;
    }
    const auto now = clock_->now().nanoseconds();
    auto expired = [&](int64_t stamp) {return ttl_ > 0 && (now-stamp)*1e-9 >= ttl_;};
    bool changed = false;
    if (latest && !expired(latest->stamp)) {
      const auto & global = layered_costmap_->getGlobalFrameID();
      if (latest->frame == global || latest->points.empty()) {
        if (applied_ != latest) {world_ = latest->points; applied_ = latest; changed = true;}
      } else {
        try {
          // Native snapshots live in odom and follow current map corrections.
          // A short-lived sensor-frame snapshot belongs to its capture-time pose.
          const auto t = ttl_ > 0 ? tf2::TimePoint(std::chrono::nanoseconds(latest->stamp)) : tf2::TimePointZero;
          auto tr = tf_->lookupTransform(global, latest->frame, t).transform;
          if (applied_ != latest || tr != last_transform_) {
            const auto & q = tr.rotation;
            const auto & v = tr.translation;
            tf2::Transform pose(tf2::Quaternion(q.x, q.y, q.z, q.w), tf2::Vector3(v.x, v.y, v.z));
            world_.clear();
            world_.reserve(latest->points.size());
            for (const auto & p : latest->points) {
              const auto v = pose * tf2::Vector3(p.x, p.y, p.z);
              world_.push_back({v.x(), v.y(), v.z()});
            }
            applied_ = latest;
            changed = true;
            last_transform_ = tr;
          }
        } catch (const tf2::TransformException &) {
          // Keep the last valid native placement. A failed new TF cannot
          // extend the independent expiry of already-applied ESS observations.
        }
      }
    }
    if (applied_ && expired(applied_->stamp)) {world_.clear(); applied_.reset(); changed = true;}
    const auto * m = layered_costmap_->getCostmap();
    const Grid g{m->getOriginX(), m->getOriginY(), m->getResolution(), m->getSizeInCellsX(), m->getSizeInCellsY()};
    const bool repaint = repaint_.exchange(false);
    if (!changed && !repaint && core_.sameGrid(g)) {return;}
    core_.replace(world_, g, [&](double x, double y) {
        *min_x = std::min(*min_x, x); *min_y = std::min(*min_y, y);
        *max_x = std::max(*max_x, x); *max_y = std::max(*max_y, y);
      }, repaint, radius_);
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & master, int x0, int y0, int x1, int y1) override
  {
    if (!enabled_) {return;}
    core_.paint(x0, y0, x1, y1, [&](int x, int y) {
        const auto previous = master.getCost(x, y);
        if (!preserve_unknown_ || previous != nav2_costmap_2d::NO_INFORMATION) {
          master.setCost(x, y, combined(previous, cost_));
        }
      });
  }

  // A graded mark never lowers a higher cost painted by another layer, and it
  // replaces NO_INFORMATION because the cell was measured.
  static unsigned char combined(unsigned char old, unsigned char cost)
  {
    if (cost >= nav2_costmap_2d::LETHAL_OBSTACLE || old == nav2_costmap_2d::NO_INFORMATION) {return cost;}
    return std::max(old, cost);
  }

private:
  unsigned char cost_{nav2_costmap_2d::LETHAL_OBSTACLE};
  bool preserve_unknown_{false};
  std::shared_ptr<Inbox> inbox_;
  rclcpp::Subscription<Cloud>::SharedPtr subscription_;
  std::shared_ptr<const Snapshot> applied_;
  geometry_msgs::msg::Transform last_transform_;
  std::vector<Point> world_;
  SnapshotCosts core_;
  double ttl_{0};
  double radius_{0};
  std::atomic_bool repaint_{true};
};
}  // namespace rover_depth_layer

PLUGINLIB_EXPORT_CLASS(rover_depth_layer::RetainedObstacleLayer, nav2_costmap_2d::Layer)
