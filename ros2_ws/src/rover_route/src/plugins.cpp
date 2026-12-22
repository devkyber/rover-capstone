#include "route.hpp"
#include <deque>
#include <map>
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <mutex>
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "pluginlib/class_loader.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace rover_route
{
namespace cm = nav2_costmap_2d;
using Pose = geometry_msgs::msg::PoseStamped;

class SmoothPlanner : public nav2_core::GlobalPlanner
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader_{"nav2_core", "nav2_core::GlobalPlanner"};
  nav2_core::GlobalPlanner::Ptr smac_;
  std::shared_ptr<cm::Costmap2DROS> map_;
  Path previous_;
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Map = nav_msgs::msg::OccupancyGrid;
  struct Inbox {std::mutex mutex; Cloud::ConstSharedPtr latest; Map::ConstSharedPtr local;};
  rclcpp::Subscription<Map>::SharedPtr local_sub_;
  rclcpp::Clock::SharedPtr clock_;

  Path nearby(Point start) const
  {
    Map::ConstSharedPtr g;
    {std::lock_guard<std::mutex> lock(inbox_->mutex); g = inbox_->local;}
    if (!g || g->header.frame_id != "odom" || g->info.origin.orientation.w != 1. ||
      !(g->info.resolution >= .01 && g->info.resolution <= .1) ||
      !g->info.width || !g->info.height ||
      size_t(g->info.width)*g->info.height != g->data.size()) {return {};}
    const auto stamp = rclcpp::Time(g->header.stamp).nanoseconds();
    const auto age = clock_->now().nanoseconds()-stamp;
    if (stamp <= 0 || age < 0 || age > 950000000) {return {};}
    Path out;
    try {
      auto t = tf_->lookupTransform(map_->getGlobalFrameID(), "odom", tf2::TimePointZero).transform;
      const auto & q = t.rotation;
      const double yaw = std::atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z));
      const double c = std::cos(yaw), s = std::sin(yaw);
      auto o = g->info.origin.position;
      for (size_t i=0; i<g->data.size(); ++i) {
        // 99 is the inscribed cost. Only actual occupied cells count.
        if (g->data[i] != 100) {continue;}
        const double x = o.x+(i%g->info.width+.5)*g->info.resolution;
        const double y = o.y+(i/g->info.width+.5)*g->info.resolution;
        Point p{t.translation.x+c*x-s*y, t.translation.y+s*x+c*y};
        if ((p-start).norm() < passage_horizon+max_bend+.5) {out.push_back(p);}
      }
    } catch (const tf2::TransformException &) {return {};}
    return out;
  }
  std::shared_ptr<Inbox> inbox_;
  rclcpp::Subscription<Cloud>::SharedPtr sub_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  double sweep_ = 0;

  Path lips(Point start) const
  {
    Cloud::ConstSharedPtr cloud;
    {std::lock_guard<std::mutex> lock(inbox_->mutex); cloud = inbox_->latest;}
    if (!cloud || !cloud->width || cloud->header.frame_id != "odom" ||
      cloud->height != 1 || cloud->point_step < 12 || cloud->is_bigendian ||
      cloud->data.size() < size_t(cloud->point_step)*cloud->width) {return {};}
    Path out;
    try {
      // Points are retained in odom. Use the current map alignment even
      // when the last change to the snapshot predates the TF cache.
      auto t = tf_->lookupTransform(map_->getGlobalFrameID(), "odom", tf2::TimePointZero).transform;
      auto q = t.rotation;
      double c = 1-2*(q.y*q.y+q.z*q.z), s = 2*(q.x*q.y+q.z*q.w);
      sensor_msgs::PointCloud2ConstIterator<float> x(*cloud,"x"), y(*cloud,"y");
      for (unsigned i = 0; i < cloud->width; ++i, ++x, ++y) {
        Point p{t.translation.x+c*(*x)-s*(*y), t.translation.y+s*(*x)+c*(*y)};
        if ((p-start).norm() <= passage_horizon+max_bend+sweep_+.1) {out.push_back(p);}
      }
    } catch (const tf2::TransformException &) {
      return {};
    } catch (const std::runtime_error &) {
      return {};
    }
    return out;
  }

  // Copy only the approach window. No scoring under the live costmap lock.
  Grid window(Point a, Point b, double half) const
  {
    auto m = map_->getCostmap();
    std::lock_guard<cm::Costmap2D::mutex_t> lock(*m->getMutex());
    double res = m->getResolution(), pad = max_bend+half+2*res;
    int x0, y0, x1, y1;
    m->worldToMapEnforceBounds(std::min(a.x,b.x)-pad, std::min(a.y,b.y)-pad, x0, y0);
    m->worldToMapEnforceBounds(std::max(a.x,b.x)+pad, std::max(a.y,b.y)+pad, x1, y1);
    x1 = std::min(x1, int(m->getSizeInCellsX())-1);
    y1 = std::min(y1, int(m->getSizeInCellsY())-1);
    if (x1 < x0 || y1 < y0 || res < .01) {return {};}
    Grid g{{m->getOriginX()+x0*res, m->getOriginY()+y0*res}, res, x1-x0+1, y1-y0+1, {}};
    g.costs.reserve(g.width*g.height);
    for (int y = y0; y <= y1; ++y) {
      auto row = m->getCharMap()+m->getIndex(x0,y);
      g.costs.insert(g.costs.end(), row, row+g.width);
    }
    return g;
  }

public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<cm::Costmap2DROS> map) override
  {
    map_ = map;
    tf_ = tf;
    auto node = parent.lock();
    const auto key = name+".drop_sweep";
    if (!node->has_parameter(key)) {node->declare_parameter(key, 0.);}
    sweep_ = node->get_parameter(key).as_double();
    inbox_ = std::make_shared<Inbox>();
    clock_ = node->get_clock();
    local_sub_ = node->create_subscription<Map>("/local_costmap/costmap", rclcpp::QoS(1),
      [box=inbox_](Map::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(box->mutex);
        box->local = msg;
      });
    sub_ = node->create_subscription<Cloud>("/depth/drop_lips", rclcpp::QoS(1).transient_local(),
      [box=inbox_](Cloud::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(box->mutex);
        box->latest = msg;
      });
    smac_ = loader_.createSharedInstance("nav2_smac_planner/SmacPlanner2D");
    smac_->configure(parent, name, tf, map);
  }
  void activate() override {smac_->activate();}
  void deactivate() override {previous_.clear(); smac_->deactivate();}
  void cleanup() override
  {
    local_sub_.reset(); clock_.reset(); sub_.reset(); inbox_.reset(); tf_.reset();
    smac_->cleanup(); smac_.reset(); map_.reset();
  }

  nav_msgs::msg::Path createPlan(const Pose & start, const Pose & goal) override
  {
    auto result = smac_->createPlan(start, goal);
    auto prior = std::move(previous_);
    previous_.clear();
    if (result.poses.size() < 3) {return result;}
    auto xy = [](const Pose & p) {return Point{p.pose.position.x, p.pose.position.y};};
    Point a = xy(start);
    double half = 0, radius = 0;
    for (auto p : map_->getRobotFootprint()) {
      half = std::max(half, std::abs(p.y));
      radius = std::max(radius, std::hypot(p.x, p.y));
    }
    Path raw{a};
    for (const auto & p : result.poses) {raw.push_back(xy(p));}
    const auto join = prefix_end(raw, passage_horizon);
    if (join < 2) {return result;}
    const auto grid = window(a, raw[join], radius + .65);
    size_t end_idx = 0;
    previous_ = refine(grid, raw, half, prior, lips(a), sweep_, nearby(a), radius, end_idx);
    if (previous_.empty()) {return result;}
    auto suffix = std::move(result.poses);
    result.poses.clear();
    for (size_t i = 0; i+1 < previous_.size(); ++i) {
      auto p = previous_[i], d = previous_[i+1]-p;
      Pose out;
      out.header = result.header;
      out.pose.position.x = p.x;
      out.pose.position.y = p.y;
      double angle = std::atan2(d.y,d.x);
      out.pose.orientation.z = std::sin(.5*angle);
      out.pose.orientation.w = std::cos(.5*angle);
      result.poses.push_back(out);
    }
    result.poses.insert(result.poses.end(), suffix.begin()+end_idx-1, suffix.end());
    return result;
  }
};

// Local laser observations only. Work on the layer's own buffer before
// merging with independent D455 and inflation layers. Never clear the master.
class ScanLayer : public cm::ObstacleLayer
{
  struct Scan {int64_t stamp; Point origin; Path hits;};
  std::deque<Scan> recent_;

public:
  void reset() override {recent_.clear(); cm::ObstacleLayer::reset();}
  void updateBounds(double x, double y, double yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    cm::ObstacleLayer::updateBounds(x, y, yaw, min_x, min_y, max_x, max_y);
    if (!enabled_) {recent_.clear(); return;}
    std::vector<cm::Observation> obs;
    if (!getMarkingObservations(obs) || obs.size() != 1) {recent_.clear(); return;}
    auto & cloud = *obs.front().cloud_;
    int64_t stamp = rclcpp::Time(cloud.header.stamp).nanoseconds();
    auto age = clock_->now().nanoseconds()-stamp;
    if (age < 0 || age > 350000000 || !cloud.width) {recent_.clear(); return;}
    if (!recent_.empty() && stamp == recent_.back().stamp) {return;}
    if (!recent_.empty() && stamp < recent_.back().stamp) {recent_.clear();}
    auto o = obs.front().origin_;
    Scan scan{stamp, {o.x,o.y}, {}};
    sensor_msgs::PointCloud2ConstIterator<float> px(cloud,"x"), py(cloud,"y");
    for (; px != px.end(); ++px, ++py) {scan.hits.push_back({*px,*py});}
    recent_.push_back(std::move(scan));
    while (recent_.size() > 3 || stamp-recent_.front().stamp > 750000000) {recent_.pop_front();}
    if (recent_.size() != 3 || stamp-recent_.front().stamp < 80000000) {return;}

    for (unsigned j = 0; j < size_y_; ++j) {
      for (unsigned i = 0; i < size_x_; ++i) {
        if (getCost(i,j) != cm::LETHAL_OBSTACLE) {continue;}
        Point p;
        mapToWorld(i,j,p.x,p.y);
        if (std::all_of(recent_.begin(), recent_.end(), [&](const Scan & s) {
          return observed_free(p, resolution_, s.origin, s.hits);
        })) {
          setCost(i,j,cm::FREE_SPACE);
          touch(p.x,p.y,min_x,min_y,max_x,max_y);
        }
      }
    }
  }
};
// Only the depth buffer is modified here. The laser, drop monitor and
// global layers retain their own observations, including at identical xy.
class DepthLayer : public cm::ObstacleLayer
{
  using Patch = nav_msgs::msg::OccupancyGrid;
  using Key = std::pair<long,long>;
  struct Inbox {std::mutex mutex; Patch::ConstSharedPtr patch;};
  std::shared_ptr<Inbox> inbox_ = std::make_shared<Inbox>();
  rclcpp::Subscription<Patch>::SharedPtr sub_;
  std::map<Key,DepthEvidence> marks_;
  int64_t last_ = 0;

public:
  void onInitialize() override
  {
    cm::ObstacleLayer::onInitialize();
    sub_ = node_.lock()->create_subscription<Patch>("/depth/floor_support", rclcpp::QoS(1),
      [box=inbox_](Patch::ConstSharedPtr p) {
        std::lock_guard<std::mutex> lock(box->mutex); box->patch=p;
      });
  }
  void reset() override
  {
    marks_.clear(); last_ = 0;
    cm::ObstacleLayer::reset();
  }
  void updateBounds(double x,double y,double yaw,double * xmin,double * ymin,
    double * xmax,double * ymax) override
  {
    cm::ObstacleLayer::updateBounds(x,y,yaw,xmin,ymin,xmax,ymax);
    if (!enabled_) {marks_.clear(); return;}
    std::vector<cm::Observation> obs;
    if (!getMarkingObservations(obs) || obs.size()!=1) {return;}
    auto & cloud=*obs.front().cloud_;
    int64_t stamp=rclcpp::Time(cloud.header.stamp).nanoseconds();
    auto age=clock_->now().nanoseconds()-stamp;
    if (age<0 || age>350000000 || stamp<=0) {return;}
    if (stamp<last_) {marks_.clear();}
    last_=stamp;
    if (cloud.width) {
      sensor_msgs::PointCloud2ConstIterator<float> px(cloud,"x"),py(cloud,"y");
      for (;px!=px.end();++px,++py) {
        unsigned i,j;
        if (!std::isfinite(*px) || !std::isfinite(*py) || !worldToMap(*px,*py,i,j)) {continue;}
        double u,v; mapToWorld(i,j,u,v);
        marks_[{std::lround(u/resolution_-.5),std::lround(v/resolution_-.5)}].observe(stamp);
      }
    }
    Patch::ConstSharedPtr p;
    {std::lock_guard<std::mutex> lock(inbox_->mutex); p=inbox_->patch;}
    // Use only a patch paired with this depth exposure. The TF is at
    // acquisition, never the current robot pose during a steering change.
    bool paired=p && p->header.frame_id=="base_link" &&
      rclcpp::Time(p->header.stamp).nanoseconds()==stamp && p->info.resolution>0 &&
      p->info.origin.orientation.w==1. && p->data.size()==size_t(p->info.width)*p->info.height;
    double tx=0,ty=0,c=0,s=0;
    if (paired) {
      try {
        auto tr=tf_->lookupTransform(p->header.frame_id,cloud.header.frame_id,rclcpp::Time(p->header.stamp)).transform;
        auto q=tr.rotation;
        c=1-2*(q.y*q.y+q.z*q.z); s=2*(q.w*q.z+q.x*q.y);
        tx=tr.translation.x-p->info.origin.position.x;
        ty=tr.translation.y-p->info.origin.position.y;
      } catch (const tf2::TransformException &) {paired=false;}
    }
    for (auto it=marks_.begin();it!=marks_.end();) {
      double u=(it->first.first+.5)*resolution_,v=(it->first.second+.5)*resolution_;
      unsigned i,j;
      if (!worldToMap(u,v,i,j) || getCost(i,j)!=cm::LETHAL_OBSTACLE) {
        it=marks_.erase(it); continue;
      }
      bool clear=paired;
      if (paired) {
        double half=.5*resolution_*(std::abs(c)+std::abs(s)),r=p->info.resolution;
        double a=c*u-s*v+tx,b=s*u+c*v+ty;
        int x0=std::floor((a-half)/r),x1=std::floor((a+half)/r);
        int y0=std::floor((b-half)/r),y1=std::floor((b+half)/r);
        clear=x0>=0 && y0>=0 && x1<int(p->info.width) && y1<int(p->info.height);
        for (int row=y0;clear && row<=y1;++row) {
          for (int col=x0;col<=x1;++col) {
            if (p->data[row*p->info.width+col]!=0) {clear=false; break;}
          }
        }
      }
      if (it->second.support(stamp,clear)) {
        setCost(i,j,cm::FREE_SPACE); touch(u,v,xmin,ymin,xmax,ymax);
        RCLCPP_DEBUG(node_.lock()->get_logger(),"depth reobserved floor %.3f %.3f age %.2f",
          u,v,(stamp-it->second.mark)*1e-9);
        it=marks_.erase(it);
      } else {++it;}
    }
  }
};
}  // namespace rover_route
PLUGINLIB_EXPORT_CLASS(rover_route::DepthLayer, nav2_costmap_2d::Layer)
PLUGINLIB_EXPORT_CLASS(rover_route::SmoothPlanner, nav2_core::GlobalPlanner)
PLUGINLIB_EXPORT_CLASS(rover_route::ScanLayer, nav2_costmap_2d::Layer)
