#pragma once

#include "depth_geometry.hpp"

#include <map>

namespace rover_autonomy::depth {

struct KeyedCloud {
  Locations points;
  std::vector<Key> keys;
};

struct GuardClouds {
  KeyedCloud braking, measured;
};

enum class FloorView {clear, range, upper_blocked, outside_image, occluded,
  missing_returns, raised_return, insufficient_floor, unobserved_plane, native_support, lidar_support, drop};

struct Scan {
  double stamp, angle_min, increment, min_range, max_range;
  const std::vector<float> & ranges;
  Pose pose;
  SelfOcclusion self;
  int64_t source_ns = 0;
};

// Bounded samples of actual state transitions, separate from the occupancy
// and guard products. A burst of new points cannot crowd out withdrawals.
struct MemoryTrace {
  enum Group { marks, reviews, withdrawals, lips, groups };
  struct Event {
    uint64_t sequence;
    const char * action;
    Key key;
    int64_t source_ns, prior_ns;
    XYZ low, high;  // For lips: measured point and horizontal bridge direction.
    bool floor_required;
  };
  static constexpr size_t capacity = 16;
  struct LipOrigin {
    uint64_t sequence;
    Key key;
    int64_t source_ns;
    bool projected;
    int u, v;
    double depth;
    XYZ measured, local, world, eye, plane;
    std::optional<XYZ> fitted;
  };
  std::array<LipOrigin,capacity> origins;
  size_t origin_count = 0;
  void record_origin(const Capture & frame, const Evidence & e, const Key & key,
    const XYZ & local, const XYZ & world, int stride);
  // First failed bridge check per reviewed lip. Keep these frequent
  // observations independent of the transition sequence and vote samples.
  struct Rejection {
    const char * reason;
    Key key;
    int64_t source_ns;
    XYZ lip;
    int bin;
    size_t support;
    double delta, limit;
  };
  std::array<Rejection,capacity> rejected;
  size_t rejection_count = 0;
  std::array<std::array<Event,capacity>,groups> samples;
  std::array<size_t,groups> counts{};
  uint64_t sequence = 0;

  void record(Group group, const char * action, const Key & k, int64_t source, int64_t prior,
    const XYZ & low, const XYZ & high, bool floor_required)
  {
    samples[group][counts[group]++ % capacity] =
      {++sequence,action,k,source,prior,low,high,floor_required};
  }
  void reset_window() {counts.fill(0); rejection_count = origin_count = 0;}
};

class RetainedObjects {
public:
  RetainedObjects(const Config & cfg, const XY & footprint);
  void update(const Capture & capture, const Evidence & evidence,
    const Points & witnesses, const Locations & marks, const Points & lips);
  void advance_without_camera(double stamp, const Pose & pose);
  void add_yaw(double stamp, const Eigen::Quaterniond & q, double omega_y, double omega_z);
  void expire(double stamp);
  void clear_scan(const Scan & scan);
  GuardClouds clouds(bool current, const Pose & pose) const;
  Locations snapshot() const;
  Locations drop_snapshot() const;
  std::vector<std::array<double,4>> inspect_floor(const Capture & frame, const Evidence & e) const;
  Keys transient_keys(double stamp) const;
  Keys candidates(const std::vector<Key> & keys, double stamp) const;
  Keys exclusions(double now, const Keys & candidates, const std::map<Key,double> & since) const;

  double pose_stamp() const { return pose_stamp_; }
  double last_stamp() const { return last_stamp_; }
  bool dirty = true, withdrawn = false;
  MemoryTrace trace;

private:
  static constexpr double horizon = 1.65;
  static constexpr double moving_timeout = .75;
  static constexpr double turn_hold_s = 15.;
  static constexpr double drop_hold_s = 60.;
  static constexpr double drop_hold_travel = 7.;

  using Yaw = std::pair<int, double>;
  using Profile = std::array<int64_t,4>;
  struct Anchor { double travel, turn, distance; std::optional<Yaw> yaw; };
  struct Cell {
    std::array<XYZ,2> witnesses;
    std::array<int64_t,2> profile{};
    double seen = -infinity, first = -infinity, last_vote = -infinity,
      upper_vacant = -infinity, support_stamp = -infinity;
    bool stable = false, passed_under_footprint = false, turn_supported = false,
      floor_required = false, registered = true;
    int votes = 0, owner = -1;
    std::optional<int> prior_view;
    std::optional<FloorView> last_review;
    Anchor anchor{};
  };
  struct Lip {
    XYZ point;
    std::optional<XY> direction;
    Anchor anchor;
  };
  struct Exposure { Capture capture; Pose eye; std::optional<XYZ> plane; };
  struct YawSample { double stamp; std::optional<double> rate; Yaw integral; };
  struct Visibility { bool past = false, foreground = false; };
  struct Track {
    XY center, anchor;
    double seen, moving_until = -infinity;
    int identity, frames = 1;
    bool vacated = false;
    Keys keys;
    std::map<Key,double> recent;
    std::map<Key,Profile> profiles;
    std::map<Profile,double> moving_profiles;
  };

  const Config & cfg_;
  XY footprint_;
  int tile_size_;
  double travel_ = 0., turn_ = 0., signed_turn_ = 0., pose_stamp_ = -infinity,
    last_stamp_ = -infinity, scan_stamp_ = -infinity, pose_yaw_ = 0., vacancy_radius_ = horizon;
  XY pose_xy_ = XY::Zero();
  std::deque<YawSample> yaw_;
  std::optional<Yaw> yaw_difference_;
  std::map<Key, Cell> cells_;
  std::map<Key, Lip> drops_;
  std::map<Key, Keys> tiles_;
  Keys current_, current_drops_, native_support_, lidar_, scan_votes_, floor_votes_;
  std::map<Key, double> recently_vacated_, expiring_, turn_holds_, drop_holds_;
  struct View { XY eye; double low, high, stamp; };
  std::map<Key, View> single_view_;
  std::deque<Exposure> history_;
  std::vector<Track> tracks_;
  Keys component_keys_;
  std::vector<Keys> components_;
  int next_identity_ = 0;
  int64_t last_frame_ns_ = 0, last_scan_ns_ = 0;

  void trace_cell(MemoryTrace::Group group, const char * action, const Key & key,
    const Cell & c, int64_t source, int64_t prior = 0)
  {
    trace.record(group,action,key,source,prior,c.witnesses[0],c.witnesses[1],c.floor_required);
  }
  void trace_lip(const char * action, const Key & key, const Lip & lip,
    int64_t source, int64_t prior = 0)
  {
    const XY direction = lip.direction.value_or(XY::Zero());
    trace.record(MemoryTrace::lips,action,key,source,prior,lip.point,
      XYZ(direction.x(),direction.y(),0.),false);
  }

  Key tile(const Key & k) const;
  Keys nearby(const XY & eye, double distance) const;
  void remove(const Key & k);
  void record_pose(double stamp, const Pose & pose);
  std::optional<Yaw> yaw_at(double stamp) const;
  Anchor anchor(double distance) const;
  std::array<double,3> registration(const Anchor & a) const;
  void expire_registration(double stamp);
  Keys observe(const Capture & frame, const Evidence & e,
    const Points & points, const Locations & marks);
  Visibility visibility(const XYZ & world, const Exposure & view, bool partial) const;
  FloorView floor_vacant(const Cell & marked, const Exposure & view, const XYZ & plane, bool upper_clear) const;
  void motion(double stamp, const Keys & seen, const Keys & vacated, const Keys & upper);
  Keys bridged_drops(const Capture & frame, const Evidence & e, const Keys & observed);
};

inline constexpr double reobserve_duration = .30;
class ReobservationLease {
public:
  void request(double stamp, const Keys & keys);
  Keys exclusions(double now, const RetainedObjects & memory, const Keys & candidates) const;

private:
  double stamp_ = -infinity;
  std::map<Key,double> since_;
};

}  // namespace rover_autonomy::depth
