#include "depth_pipeline.hpp"

namespace rover_autonomy::depth {
namespace {
Config validated(const Config & cfg, int frames)
{
  validate(cfg,frames);
  return cfg;
}

int64_t half(int64_t x) {return x/2-(x < 0 && x%2 != 0);}
}  // namespace

Pipeline::Pipeline(Config config, int obstacle_frames, const XY & footprint, bool detect_cuda)
: cfg_(validated(config,obstacle_frames)), obstacle_frames_(obstacle_frames), backend_(detect_cuda),
  elevation_(obstacle_frames), memory_(cfg_,footprint) {}

void Pipeline::reset_confirmation()
{
  surface_stamp_ = lip_stamp_ = -infinity;
  surface_history_.clear();
  lip_history_.clear();
}

Points Pipeline::confirm_surfaces(double stamp, const Points & points, const Pose & base)
{
  if (stamp <= surface_stamp_) {return {};}
  if (stamp-surface_stamp_ >= capture_max_age) {surface_history_.clear();}
  surface_stamp_ = stamp;
  std::vector<Voxel> cells;
  cells.reserve(points.size());
  for (const auto & p : points) {
    const XYZ xyz = 2*base.world(p)/cfg_.voxel;
    cells.push_back({floor_index(xyz.x()),floor_index(xyz.y()),floor_index(xyz.z())});
  }
  VoxelFrame current;
  std::vector<uint8_t> confirmed(points.size());
  const bool ready = surface_history_.size() == size_t(obstacle_frames_-1);
  constexpr int64_t bits = 21, limit = 1 << (bits-1), mask = 2*limit-1;
  for (int phase = 0; phase < 8; ++phase) {
    auto & bin = current[phase];
    bin.packed.reserve(points.size());
    for (size_t i = 0; i < cells.size(); ++i) {
      const auto & k = cells[i];
      const Voxel v{half(k[0]+(phase&1)),half(k[1]+((phase>>1)&1)),half(k[2]+(phase>>2))};
      if (v[0] >= -limit && v[0] < limit && v[1] >= -limit && v[1] < limit &&
          v[2] >= -limit && v[2] < limit) {
        const auto key = (uint64_t(v[0]&mask)<<(2*bits)) | (uint64_t(v[1]&mask)<<bits) | uint64_t(v[2]&mask);
        bin.packed.push_back(key);
        if (ready && !confirmed[i]) {
          confirmed[i] = std::all_of(surface_history_.begin(),surface_history_.end(),[&](const auto & old) {
            return std::binary_search(old[phase].packed.begin(),old[phase].packed.end(),key);
          });
        }
      } else {
        bin.wide.push_back(v);
        if (ready && !confirmed[i]) {
          confirmed[i] = std::all_of(surface_history_.begin(),surface_history_.end(),[&](const auto & old) {
            return std::binary_search(old[phase].wide.begin(),old[phase].wide.end(),v);
          });
        }
      }
    }
    const auto sort_unique = [](auto & keys) {
      std::sort(keys.begin(),keys.end());
      keys.erase(std::unique(keys.begin(),keys.end()),keys.end());
    };
    sort_unique(bin.packed);
    sort_unique(bin.wide);
  }
  if (ready) {surface_history_.pop_front();}
  surface_history_.push_back(std::move(current));
  Points witnesses;
  for (size_t i = 0; i < points.size(); ++i) {
    if (confirmed[i]) {witnesses.push_back(points[i]);}
  }
  return witnesses;
}

Points Pipeline::confirm_lips(double stamp, const Points & points, const Pose & base)
{
  if (stamp <= lip_stamp_) {return {};}
  if (stamp-lip_stamp_ >= capture_max_age) {lip_history_.clear();}
  lip_stamp_ = stamp;
  const double window = std::max(1.,(cfg_.drop_confirm_frames-1)*capture_max_age);
  while (!lip_history_.empty() && stamp-lip_history_.front().first > window) {
    lip_history_.pop_front();
  }
  if (points.empty()) {return {};}
  Points confirmed, world;
  const double tolerance = 1.5*cfg_.voxel;
  for (const auto & point : points) {
    const XYZ p = base.world(point);
    world.push_back(p);
    int votes = 1;
    for (const auto & sample : lip_history_) {
      votes += std::any_of(sample.second.begin(),sample.second.end(),[&](const auto & other) {
        return (p-other).squaredNorm() <= tolerance*tolerance;
      });
    }
    if (votes >= cfg_.drop_confirm_frames) {confirmed.push_back(point);}
  }
  lip_history_.emplace_back(stamp,std::move(world));
  if (lip_history_.size() > size_t(std::max(16,cfg_.drop_confirm_frames-1))) {
    lip_history_.pop_front();
  }
  return confirmed;
}

Locations Pipeline::low_marks(const Result & r, const Points & witnesses, const Capture & f,
  const std::function<std::optional<Pose>()> & laser_pose) const
{
  Locations result;
  if (!r.obstacles.empty() && laser_pose) {
    const auto laser = laser_pose();
    if (laser && std::abs(laser->rotation(2,2)) >= .9) {
      const XYZ normal = laser->rotation.col(2) * std::copysign(1.,laser->rotation(2,2));
      const double limit = laser->translation.dot(normal)-cfg_.low_mark_margin;
      const auto key = [&](const XYZ & p) {
        const Eigen::Vector2f bins = p.head<2>().cast<float>() / float(cfg_.voxel);
        return Key{floor_index(bins.x()),floor_index(bins.y())};
      };
      Keys tall, veto;
      for (const auto & p : r.evidence.points) {
        if (p.dot(normal) >= limit) {tall.insert(key(p));}
      }
      for (const auto & k : tall) {
        for (int dx = -1; dx <= 1; ++dx) {
          for (int dy = -1; dy <= 1; ++dy) {veto.insert({k[0]+dx,k[1]+dy});}
        }
      }
      const auto transient = memory_.transient_keys(f.stamp);
      if (!transient.empty()) {
        for (const auto & p : witnesses) {
          if (transient.count(cell(f.base.world(p).head<2>(),cfg_.voxel))) {veto.insert(key(p));}
        }
      }
      for (const auto & xy : r.obstacles) {
        if (!veto.count(cell(xy,cfg_.voxel))) {result.push_back(xy);}
      }
    }
  }
  result.insert(result.end(),r.drops.begin(),r.drops.end());
  return result;
}

Result Pipeline::update(const Capture & frame, const std::function<std::optional<Pose>()> & laser_pose)
{
  Result result{};
  auto & e = result.evidence;
  const XYZ origin = frame.camera.translation.cast<float>().cast<double>();
  backend_.project(frame,cfg_,e);
  e.reference = observe_floor(e.points,origin,cfg_,frame.base.rotation);
  const auto & plane = e.reference.plane;
  const auto & base = frame.base;
  Points world;
  world.reserve(e.points.size());
  for (const auto & p : e.points) {world.push_back(base.world(p));}
  const XYZ eye = base.world(origin);
  XYZ reference(0.,0.,base.translation.z()-cfg_.base_height);
  const double grade_limit = radians(cfg_.grade_limit_deg);
  if (e.reference.observed) {
    const XYZ normal = base.rotation*XYZ(-plane.x(),-plane.y(),1.);
    if (normal.z() >= std::cos(grade_limit)) {
      reference.head<2>() = -normal.head<2>()/normal.z();
      reference.z() = eye.z()+(plane.z()-origin.z())/normal.z();
    }
  }
  const double axle = reference.z()+reference.head<2>().dot(base.translation.head<2>()-eye.head<2>());
  elevation_.observe(world,base.translation,frame.stamp,cfg_,reference.head<2>(),axle);
  auto terrain = elevation_.query(world,cfg_);
  const double limit = std::tan(grade_limit), band = cfg_.climbable_height+cfg_.floor_band;
  const auto grade = fit_floor(world,eye,cfg_,reference,cfg_.grade_limit_deg,cfg_.floor_clear_range*limit,false);
  if (grade && grade->head<2>().norm() <= limit) {
    std::vector<size_t> on_grade;
    int toe = 0;
    for (size_t i = 0; i < world.size(); ++i) {
      if (std::abs(residual(world[i],eye,*grade)) <= cfg_.floor_band) {
        on_grade.push_back(i);
        toe += std::abs(residual(world[i],eye,reference)) <= band;
      }
    }
    if (std::abs(grade->z()-reference.z()) <= band || toe >= 12) {
      for (size_t i : on_grade) {terrain[i] = traversable;}
    }
  }
  backend_.classify(e,origin,cfg_,terrain);
  drop_geometry(e,origin,cfg_,cfg_.decimation/frame.intrinsics.fy);
  e.clear = clear_rays(e,origin,cfg_);
  const auto witnesses = confirm_surfaces(frame.stamp,e.obstacles,base);
  result.obstacles = thin(witnesses,cfg_.voxel);
  result.lips = confirm_lips(frame.stamp,e.lips,base);
  std::map<std::pair<double,double>,double> lip_heights;
  for (const auto & p : e.lips) {lip_heights[{p.x(),p.y()}] = p.z();}
  for (auto & p : result.lips) {
    p.z() = lip_heights.at({p.x(),p.y()});
    result.drops.push_back(p.head<2>());
  }
  memory_.update(frame,e,witnesses,result.obstacles,result.lips);
  result.guard = memory_.clouds(!result.obstacles.empty() || !result.drops.empty(),base);
  result.low_marks = low_marks(result,witnesses,frame,laser_pose);
  result.caution = elevation_.caution(cfg_);
  result.floor = thin(e.floor,cfg_.voxel);
  result.patch = floor_patch(e,origin,cfg_,result.obstacles,result.drops);
  const auto & p = result.patch;
  const int first = std::floor((-cfg_.corridor_half_width-p.y)/patch_resolution);
  const int last = std::ceil((cfg_.corridor_half_width-p.y)/patch_resolution);
  for (int y = first; y < last; ++y) {
    if (y < 0 || y >= p.height) {result.unknown += p.width; continue;}
    for (int x = 0; x < p.width; ++x) {
      const auto value = p.values[y*p.width+x];
      result.unknown += value != 0 && value != 100;
      result.blocked += value == 100;
    }
  }
  return result;
}

}  // namespace rover_autonomy::depth
