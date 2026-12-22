#pragma once

#include "depth_defaults.hpp"
#include "depth_kernels.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <vector>

namespace rover_autonomy::depth {

using XY = Eigen::Vector2d;
using XYZ = Eigen::Vector3d;
using Matrix = Eigen::Matrix3d;
using Points = std::vector<XYZ>;
using Locations = std::vector<XY>;
using Key = std::array<int64_t, 2>;
using Keys = std::set<Key>;

inline constexpr double pi = 3.14159265358979323846;
inline constexpr double infinity = std::numeric_limits<double>::infinity();
inline constexpr double lip_range_bin = .08;
inline constexpr double patch_resolution = .10;
inline constexpr double radians(double angle) { return angle * (pi / 180.); }
inline double first_floor_range(const Config & cfg) { return cfg.min_range + .05; }
inline int64_t floor_index(double x) { return static_cast<int64_t>(std::floor(x)); }

inline Key cell(const XY & xy, double voxel)
{
  return {floor_index(xy.x() / voxel), floor_index(xy.y() / voxel)};
}

inline XY centre(const Key & k, double voxel)
{
  return XY(k[0] + .5, k[1] + .5) * voxel;
}

inline Locations thin(const Points & points, double voxel)
{
  Keys keys;
  for (const auto & p : points) {
    const auto xy = (p.head<2>().cast<float>() / static_cast<float>(voxel)).eval();
    keys.insert({floor_index(xy.x()), floor_index(xy.y())});
  }
  Locations result;
  result.reserve(keys.size());
  for (const auto & key : keys) {
    result.push_back(centre(key, voxel));
  }
  return result;
}

struct Pose {
  Matrix rotation = Matrix::Identity();
  XYZ translation = XYZ::Zero();

  XYZ world(const XYZ & point) const { return rotation * point + translation; }
  XYZ local(const XYZ & point) const { return rotation.transpose() * (point - translation); }
};

struct Intrinsics {
  double fx, fy, cx, cy;
  bool valid() const
  {
    return fx > 0 && fy > 0 &&
           std::isfinite(fx) && std::isfinite(fy) && std::isfinite(cx) && std::isfinite(cy);
  }
};

// The ROS image (or the replay's buffer) supplies ownership. Retaining an
// exposure for vacancy checks shares that storage, including padded rows.
struct Image {
  std::shared_ptr<const uint8_t> data;
  int width = 0, height = 0;
  size_t step = 0;
  bool floating = false, big_endian = false;
  double scale = 1.;
  size_t pixel_size() const { return floating ? 4 : 2; }

  bool valid(size_t size) const
  {
    return data && width > 0 && height > 0 &&
           step >= static_cast<size_t>(width) * pixel_size() &&
           static_cast<size_t>(height) <= size / step;
  }

  float raw(int u, int v) const
  {
    const auto * bytes = data.get() + v * step + u * pixel_size();
    if (floating) {
      uint32_t word = 0;
      for (size_t i = 0; i < 4; ++i) {
        word |= uint32_t(bytes[i]) << (8 * (big_endian ? 3 - i : i));
      }
      float value;
      std::memcpy(&value, &word, sizeof(value));
      return value;
    }
    return big_endian ? (uint16_t(bytes[0]) << 8) | bytes[1] :
           (uint16_t(bytes[1]) << 8) | bytes[0];
  }
};

struct Capture {
  double stamp;
  Image image;
  Intrinsics intrinsics;
  Pose camera, base;  // optical -> base, base -> odom at the exposure
  SelfOcclusion self;
  int64_t source_ns = 0;  // Original header for diagnostics, never reconstructed from stamp.

  bool occluded(int u, int v, double range) const
  {
    return self_occluded({float((u-intrinsics.cx)/intrinsics.fx),
      float((v-intrinsics.cy)/intrinsics.fy),1.f},float(range),self);
  }

  Pose eye() const
  {
    return {base.rotation * camera.rotation, base.world(camera.translation)};
  }
};

struct Floor {
  XYZ plane;
  std::optional<XYZ> fitted, gravity_fit;
  bool observed = false;
};

struct Evidence {
  Points points, obstacles, elevated, floor, faces, lips;
  Locations crossings, crests, clear;
  std::vector<double> depressions;
  Locations lower;
  Floor reference;
  size_t sampled = 0;
  // Diagnostics only. Preserve the native ray through invalid-pixel
  // compaction and the independent floor and below-plane selections.
  struct LipSource {size_t point; bool projected;};
  std::vector<size_t> pixels, floor_samples, lower_samples;
  std::map<std::pair<double,double>,LipSource> lip_sources;
};

inline double residual(const XYZ & p, const XYZ & origin, const XYZ & plane)
{
  return p.z() - ((p.x() - origin.x()) * plane.x() +
         (p.y() - origin.y()) * plane.y() + plane.z());
}

struct Patch {
  int width, height;
  double x, y;
  std::vector<int8_t> values;
  std::optional<size_t> index(const XY & p, bool native = false) const
  {
    const auto coordinate = [native](double point, double origin) {
      return native ? floor_index((float(point)-float(origin))/float(patch_resolution)) :
        floor_index((point-origin)/patch_resolution);
    };
    const auto col = coordinate(p.x(),x);
    const auto row = coordinate(p.y(),y);
    if (col < 0 || col >= width || row < 0 || row >= height) {
      return {};
    }
    return row * width + col;
  }
};

void validate(const Config & cfg, int obstacle_frames);
Floor observe_floor(const Points & points, const XYZ & eye, const Config & cfg, const Matrix & attitude);
std::optional<XYZ> fit_floor(const Points & points, const XYZ & origin, const Config & cfg,
  const XYZ & prior, double slope_deg, double intercept_limit, bool float_input);
void drop_geometry(Evidence & evidence, const XYZ & origin, const Config & cfg, double row_angle);
Patch floor_patch(const Evidence & evidence, const XYZ & origin, const Config & cfg,
  const Locations & obstacles, const Locations & drops);
Locations clear_rays(const Evidence & evidence, const XYZ & origin, const Config & cfg);

struct Device;
struct DeviceDeleter { void operator()(Device * p) const; };

class Backend {
public:
  explicit Backend(bool detect_cuda = true);
  const char * name() const { return device_ ? "cuda" : "cpu"; }
  void project(const Capture & frame, const Config & cfg, Evidence & evidence);
  void classify(Evidence & evidence, const XYZ & eye, const Config & cfg,
    const std::vector<uint8_t> & terrain);

private:
  std::unique_ptr<Device, DeviceDeleter> device_;
  std::vector<Ray> rays_;
  std::vector<float> depth_;
  std::vector<Sample> projected_;
  std::vector<uint8_t> mask_, flags_;
  std::array<double, 7> profile_{};
};

}  // namespace rover_autonomy::depth
