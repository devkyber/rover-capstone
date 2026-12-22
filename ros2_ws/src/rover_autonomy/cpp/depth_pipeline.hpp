#pragma once

#include "depth_elevation.hpp"
#include "depth_memory.hpp"

#include <functional>

namespace rover_autonomy::depth {

struct Result {
  Evidence evidence;
  Points lips;
  Locations obstacles, drops, low_marks, floor, caution;
  Patch patch;
  GuardClouds guard;
  int unknown = 0, blocked = 0;
};

class Pipeline {
public:
  Pipeline(Config config, int obstacle_frames, const XY & footprint, bool detect_cuda = true);
  Pipeline(const Pipeline &) = delete;
  Pipeline & operator=(const Pipeline &) = delete;
  Result update(const Capture & frame, const std::function<std::optional<Pose>()> & laser_pose = {});
  void reset_confirmation();
  const Config & config() const { return cfg_; }
  const char * backend() const { return backend_.name(); }
  RetainedObjects & memory() { return memory_; }

private:
  const Config cfg_;
  int obstacle_frames_;
  Backend backend_;
  Elevation elevation_;
  RetainedObjects memory_;
  double surface_stamp_ = -infinity, lip_stamp_ = -infinity;
  using Voxel = std::array<int64_t,3>;
  struct Phase {
    std::vector<uint64_t> packed;
    std::vector<Voxel> wide;
  };
  using VoxelFrame = std::array<Phase,8>;
  std::deque<VoxelFrame> surface_history_;
  std::deque<std::pair<double,Points>> lip_history_;

  Points confirm_surfaces(double stamp, const Points & points, const Pose & base);
  Points confirm_lips(double stamp, const Points & points, const Pose & base);
  Locations low_marks(const Result & result, const Points & witnesses, const Capture & frame,
    const std::function<std::optional<Pose>()> & laser_pose) const;
};

}  // namespace rover_autonomy::depth
