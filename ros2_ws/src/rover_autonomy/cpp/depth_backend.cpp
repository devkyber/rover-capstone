#include "depth_geometry.hpp"

#include <map>
#include <tuple>
#include <unordered_map>

namespace rover_autonomy::depth {

#ifdef ROVER_DEPTH_CUDA
Device * create_device();
void destroy_device(Device * device);
bool cuda_project(Device *, const Ray *, const float *, size_t, bool, const Projection &, Sample *);
#endif

void DeviceDeleter::operator()(Device * p) const
{
#ifdef ROVER_DEPTH_CUDA
  destroy_device(p);
#else
  (void)p;
#endif
}

Backend::Backend(bool detect_cuda)
{
#ifdef ROVER_DEPTH_CUDA
  if (detect_cuda) {
    device_.reset(create_device());
  }
#else
  (void)detect_cuda;
#endif
}

void Backend::project(const Capture & frame, const Config & cfg, Evidence & evidence)
{
  const auto & image = frame.image;
  const auto & k = frame.intrinsics;
  const int stride = cfg.decimation;
  const int cols = 1 + (image.width - 1) / stride, rows = 1 + (image.height - 1) / stride;
  const auto count = static_cast<size_t>(cols) * rows;
  const std::array<double, 7> profile{double(image.width), double(image.height), k.fx, k.fy,
    k.cx, k.cy, double(stride)};
  const bool new_profile = profile_ != profile;
  if (new_profile) {
    rays_.resize(count);
    for (int v = 0; v < rows; ++v) {
      const float y = (v * stride - k.cy) / k.fy;
      for (int u = 0; u < cols; ++u) {
        const float x = (u * stride - k.cx) / k.fx;
        rays_[v * cols + u] = {x, y, (x*x + y*y) + 1.f};
      }
    }
    profile_ = profile;
  }
  Projection params{};
  params.self = frame.self;
  for (int axis = 0; axis < 3; ++axis) {
    params.origin[axis] = frame.camera.translation[axis];
    for (int j = 0; j < 3; ++j) {
      params.rotation[3 * axis + j] = frame.camera.rotation(axis, j);
    }
  }
  params.min_z = cfg.min_range;
  params.max_z = cfg.max_range;
  params.max_range2 = cfg.max_range * cfg.max_range;
  params.scale = image.scale;
  projected_.resize(count);
  bool on_gpu = false;
#ifdef ROVER_DEPTH_CUDA
  if (device_) {
    depth_.resize(count);
    for (int v = 0; v < rows; ++v) {
      for (int u = 0; u < cols; ++u) {
        depth_[v * cols + u] = image.raw(u * stride, v * stride);
      }
    }
    on_gpu = cuda_project(device_.get(), rays_.data(), depth_.data(), count, new_profile,
      params, projected_.data());
    if (!on_gpu) {
      device_.reset();
    }
  }
#endif
  if (!on_gpu) {
    #pragma omp parallel for if(count >= 32768) num_threads(2) schedule(static)
    for (int v = 0; v < rows; ++v) {
      for (int u = 0; u < cols; ++u) {
        const auto i = static_cast<size_t>(v) * cols + u;
        projected_[i] = project_pixel(rays_[i], image.raw(u * stride, v * stride), params);
      }
    }
  }
  // Keep native scan order for the deterministic consensus samples.
  evidence.pixels.clear();
  evidence.pixels.reserve(count);
  size_t valid = 0;
  for (size_t i = 0; i < count; ++i) {
    if (!std::isfinite(projected_[i].z)) {continue;}
    projected_[valid++] = projected_[i];
    evidence.pixels.push_back(i);
  }
  projected_.resize(valid);
  evidence.sampled = count;
  evidence.points.reserve(projected_.size());
  for (const auto & p : projected_) {
    evidence.points.emplace_back(p.x, p.y, p.z);
  }
}

namespace {
struct Column {
  int count = 0;
  float low = INFINITY, high = -INFINITY;
  void add(float z)
  {
    count++;
    low = std::min(low, z);
    high = std::max(high, z);
  }
};

struct ColumnHash {
  size_t operator()(const Key & key) const
  {
    // The field of view bounds both coordinates. Unsigned mixing also
    // handles the negative lateral and inverted capture bins.
    return (uint64_t(key[0])*0x9e3779b97f4a7c15ull) ^ uint64_t(key[1]);
  }
};

Key native_cell(const Sample & p, double width)
{
  const float size = width;
  return {floor_index(p.x / size), floor_index(p.y / size)};
}

// The zero-step profile qualifies small discontinuities from two adjacent
// height intervals or from a locally measured vertical face.
void qualify(Evidence & e, const Classification & p, const Config & cfg, const XYZ & origin)
{
  const double upper = 2 * (cfg.plane_height_tolerance + 3 * cfg.floor_band);
  using Heights = std::vector<double>;
  struct Cell {
    Heights reference, raised;
    double low = NAN, high = NAN, plateau = NAN, spread = NAN;
    int risers = 0;
    bool compact = false, accepted = false;
  };
  std::map<Key, Cell> cells;
  auto marginal = [&](const XYZ & point, double height) {
    return height <= upper && (point.head<2>() - origin.head<2>()).norm() <= cfg.floor_clear_range;
  };
  auto measured_height = [&](const XYZ & point) {
    return height_residual({float(point.x()), float(point.y()), float(point.z())}, p);
  };
  Keys targets;
  for (const auto & point : e.elevated) {
    const double height = measured_height(point);
    if (marginal(point, height)) {
      const auto key = cell(point.head<2>(), cfg.voxel);
      targets.insert(key);
      cells[key].raised.push_back(height);
    }
  }
  if (targets.empty()) {
    e.obstacles = e.elevated;
    return;
  }
  // Retain the bounding box used by the reference's dense local grid.
  Key low{INT64_MAX, INT64_MAX}, high{INT64_MIN, INT64_MIN};
  for (const auto & key : targets) {
    for (int axis = 0; axis < 2; ++axis) {
      low[axis] = std::min(low[axis], key[axis]-2);
      high[axis] = std::max(high[axis], key[axis]+2);
    }
  }
  struct Riser { double lo, hi; Key coarse; };
  std::map<Key, Riser> risers;
  for (const auto & point : e.points) {
    const double height = measured_height(point);
    const auto xy = point.head<2>();
    const auto key = cell(xy, cfg.voxel);
    if (height >= -2*cfg.floor_band && height <= upper &&
        key[0] >= low[0] && key[0] <= high[0] && key[1] >= low[1] && key[1] <= high[1]) {
      cells[key].reference.push_back(height);
      auto [it, added] = risers.try_emplace(cell(xy, cfg.floor_band), Riser{height,height,key});
      if (!added && height < it->second.lo) {
        it->second.lo = height;
        it->second.coarse = key;
      }
      it->second.hi = std::max(it->second.hi, height);
    }
  }
  const double tolerance = std::sqrt(2.) * cfg.floor_band;
  for (const auto & item : risers) {
    const auto & r = item.second;
    if (r.lo <= cfg.floor_band && r.hi > tolerance && r.hi-r.lo > tolerance) {
      cells[r.coarse].risers++;
    }
  }
  auto interval = [](Heights & h) -> std::pair<double, double> {
    if (h.size() < 2) {
      return {NAN, NAN};
    }
    std::sort(h.begin(), h.end());
    const auto span = h.size() - 1;
    return {h[span/4], h[(3*span+3)/4]};
  };
  for (auto & [key, bin] : cells) {
    std::tie(bin.low, bin.high) = interval(bin.reference);
    const auto [plateau, top] = interval(bin.raised);
    bin.plateau = plateau;
    const double radius = (centre(key, cfg.voxel)-origin.head<2>()).norm();
    bin.spread = std::min(cfg.floor_band, std::sqrt(2.)*cfg.noise_k*cfg.noise_coeff *
      radius*std::abs(cfg.base_height+origin.z()-plateau));
    bin.compact = top-plateau <= bin.spread;
  }
  const Cell unseen;
  const auto lookup = [&](const Key & key) -> const Cell & {
    const auto it = cells.find(key);
    return it == cells.end() ? unseen : it->second;
  };
  for (const auto & key : targets) {
    auto & bin = cells.at(key);
    const double surface = bin.compact ? bin.plateau : bin.low;
    bool supported = bin.raised.size() >= 3, relief = bin.risers >= 3;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const auto & neighbor = lookup({key[0]+dx, key[1]+dy});
        const double farther = lookup({key[0]+2*dx, key[1]+2*dy}).low;
        const double opposite = lookup({key[0]-dx, key[1]-dy}).high;
        supported |= bin.compact && neighbor.compact && neighbor.raised.size() >= 3 &&
          std::abs(bin.plateau-neighbor.plateau) <= bin.spread;
        relief |= (std::isfinite(farther) &&
          surface-std::max(neighbor.high, 2*neighbor.high-farther) > tolerance) ||
          (std::abs(opposite-surface) <= cfg.floor_band &&
          surface-neighbor.high-std::max(0., opposite-surface) > tolerance);
      }
    }
    bin.accepted = supported && relief;
  }
  for (const auto & point : e.elevated) {
    if (!marginal(point, measured_height(point)) || cells.at(cell(point.head<2>(), cfg.voxel)).accepted) {
      e.obstacles.push_back(point);
    }
  }
}
}  // namespace

void Backend::classify(Evidence & e, const XYZ & eye, const Config & cfg,
  const std::vector<uint8_t> & terrain)
{
  Classification params{
    {float(eye.x()), float(eye.y()), float(eye.z())}, float(cfg.base_height),
    float(cfg.floor_clear_range), {e.reference.plane.x(), e.reference.plane.y(), e.reference.plane.z()},
    cfg.climbable_height, cfg.obstacle_max, cfg.floor_band, cfg.floor_support_band(),
    cfg.noise_k * cfg.noise_coeff, e.reference.observed};
  mask_ = terrain;
  const auto count = projected_.size();
  // Only raised points can qualify with a native face. Build column spans
  // once, including the lower rays that establish real vertical relief.
  flags_.resize(count);
  std::unordered_map<Key, Column, ColumnHash> columns;
  columns.reserve(count/2);
  for (const auto & point : projected_) {
    if (point.z+params.base_height >= -cfg.floor_band) {
      const Key key = native_cell(point,2*cfg.floor_band);
      columns[key].add(point.z);
    }
  }
  for (size_t i = 0; i < count; ++i) {
    const auto & point = projected_[i];
    if (point.z + params.base_height >= -cfg.floor_band) {
      const auto & bin = columns.at(native_cell(point, 2*cfg.floor_band));
      if (bin.count >= 3 && bin.high - bin.low > cfg.climbable_height + cfg.floor_band) {
        mask_[i] |= physical_face;
      }
    }
  }
  // Floor fitting and the terrain mask are already on the host. Classify
  // here to share the tested marking path and avoid a second CUDA round trip.
  #pragma omp parallel for if(count >= 32768) num_threads(2) schedule(static)
  for (int64_t i = 0; i < static_cast<int64_t>(count); ++i) {
    flags_[i] = classify_pixel(projected_[i], mask_[i], params);
  }
  for (size_t i = 0; i < count; ++i) {
    const auto flags = flags_[i];
    const auto & point = e.points[i];
    if (flags & obstacle) {
      e.elevated.push_back(point);
      if (mask_[i] & physical_face) {
        e.faces.push_back(point);
      }
    }
    if (flags & below) {
      const auto & sample = projected_[i];
      const double h = params.origin[2] - params.plane[2];
      const double res = height_residual(sample, params);
      const XY delta(sample.x - params.origin[0], sample.y - params.origin[1]);
      const XY crossing = eye.head<2>() + delta * (h / (h - res));
      if (crossing.allFinite()) {
        e.crossings.push_back(crossing);
        e.lower_samples.push_back(i);
        e.lower.push_back(point.head<2>());
        e.depressions.push_back(-res);
      }
    }
    if (flags & floor) {
      e.floor.push_back(point);
      e.floor_samples.push_back(i);
    }
  }
  if (cfg.climbable_height == 0.) {
    qualify(e, params, cfg, eye);
  } else {
    e.obstacles = e.elevated;
  }
}

}  // namespace rover_autonomy::depth
