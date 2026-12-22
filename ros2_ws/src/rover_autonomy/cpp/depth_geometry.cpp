#include "depth_geometry.hpp"

#include <Eigen/QR>

namespace rover_autonomy::depth {

void validate(const Config & c, int obstacle_frames)
{
  const bool geometry = c.decimation >= 1 && c.min_range > 0 && c.min_range < c.max_range &&
    c.climbable_height >= 0 && c.climbable_height < c.obstacle_max &&
    c.floor_band > 0 && c.floor_band < c.drop_min && c.voxel > 0 &&
    std::isfinite(c.low_mark_margin) && c.low_mark_margin > 0 &&
    c.drop_confirm_frames >= 2 && obstacle_frames >= 2 &&
    c.corridor_half_width > 0 && c.floor_check_length > 0 && c.clear_bin_deg > 0 &&
    c.floor_clear_range > c.min_range && c.plane_max_tilt_deg > 0 &&
    c.plane_max_tilt_deg < 45 && c.plane_height_tolerance > 0 &&
    c.grade_limit_deg > 0 && c.grade_limit_deg < 45 &&
    std::min({c.caution_step_height, c.caution_grade_deg, c.caution_roughness}) >= 0;
  const std::array<double, 5> drift{c.registration_error_m, c.odom_position_drift,
    c.odom_heading_drift, c.odom_turn_position_drift, c.odom_turn_heading_drift};
  if (!geometry || std::any_of(drift.begin(), drift.end(),
      [](double value) {return !std::isfinite(value) || value <= 0.;})) {
    throw std::invalid_argument("invalid depth geometry or limits");
  }
}

std::optional<XYZ> fit_floor(const Points & points, const XYZ & origin, const Config & cfg,
  const XYZ & prior, double slope_deg, double intercept_limit, bool float_input)
{
  const double max_slope = std::tan(radians(slope_deg));
  Points candidates;
  candidates.reserve(points.size() / 2);
  for (const auto & point : points) {
    const XY xy = float_input ?
      XY((point.head<2>().cast<float>()-origin.head<2>().cast<float>()).cast<double>()) :
      XY(point.head<2>() - origin.head<2>());
    const double z = point.z() - (prior.x()*xy.x() + prior.y()*xy.y() + prior.z());
    const double radius = xy.norm();
    if (radius <= 1.6 && std::abs(z) <= intercept_limit + max_slope * radius) {
      candidates.emplace_back(xy.x(), xy.y(), z);
    }
  }
  if (candidates.size() < 24) {
    return {};
  }
  const int n = std::min<size_t>(384, candidates.size());
  std::array<XYZ, 384> sample;
  const double step = double(candidates.size()-1) / (n-1);
  for (int i = 0; i < n-1; ++i) {
    sample[i] = candidates[static_cast<size_t>(i * step)];
  }
  sample[n-1] = candidates.back();
  std::optional<XYZ> best;
  int best_count = 0;
  const auto & indices = floor_triplets[n-24];
  for (int i = 0; i < 144; i += 3) {
    const auto & first = sample[indices[i]];
    const XYZ normal = (sample[indices[i+1]]-first).cross(sample[indices[i+2]]-first);
    if (std::abs(normal.z()) <= .006) {
      continue;
    }
    const XY slope = -normal.head<2>() / normal.z();
    const double c = first.z() - slope.dot(first.head<2>());
    if (slope.norm() > max_slope || std::abs(c) > intercept_limit) {
      continue;
    }
    int inliers = 0;
    for (int j = 0; j < n; ++j) {
      const auto & p = sample[j];
      inliers += std::abs((p.x()*slope.x()+p.y()*slope.y()+c) - p.z()) <= cfg.floor_band;
    }
    if (inliers > best_count) {
      best_count = inliers;
      best = XYZ(slope.x(), slope.y(), c);
    }
  }
  if (!best || best_count < std::max(18., .20*n)) {
    return {};
  }
  Eigen::MatrixXd design(best_count, 3);
  Eigen::VectorXd heights(best_count);
  int row = 0;
  for (int j = 0; j < n; ++j) {
    const auto & p = sample[j];
    if (std::abs((p.x()*best->x()+p.y()*best->y()+best->z())-p.z()) <= cfg.floor_band) {
      design.row(row) << p.x(), p.y(), 1.;
      heights[row++] = p.z();
    }
  }
  if ((design.col(0).maxCoeff()-design.col(0).minCoeff()) < .23 ||
      (design.col(1).maxCoeff()-design.col(1).minCoeff()) < .23) {
    return {};
  }
  const auto qr = design.colPivHouseholderQr();
  const XYZ plane = qr.solve(heights);
  if (qr.rank() < 3 || plane.head<2>().norm() > max_slope || std::abs(plane.z()) > intercept_limit) {
    return {};
  }
  return plane + prior;
}

Floor observe_floor(const Points & points, const XYZ & eye, const Config & cfg, const Matrix & attitude)
{
  const XYZ axle(0., 0., -cfg.base_height);
  XYZ gravity = axle;
  const auto n = attitude.row(2);
  if (n.allFinite() && n.z() > .25) {
    gravity.head<2>() = -n.head<2>().transpose() / n.z();
    gravity.z() = gravity.head<2>().dot(eye.head<2>()) - cfg.base_height / n.z();
  }
  const auto fit = [&](const XYZ & prior) {
    return fit_floor(points, eye, cfg, prior, cfg.plane_max_tilt_deg, cfg.plane_height_tolerance, true);
  };
  const bool disagree = gravity.head<2>().norm() > std::tan(radians(cfg.plane_max_tilt_deg));
  auto axle_fit = disagree ? fit(axle) : std::optional<XYZ>{};
  const auto gravity_fit = axle_fit ? std::optional<XYZ>{} : fit(gravity);
  if (!gravity_fit && !disagree && gravity.head<2>().squaredNorm() > 0.) {
    axle_fit = fit(axle);
  }
  if (axle_fit || gravity_fit) {
    const auto fitted = axle_fit ? axle_fit : gravity_fit;
    return {*fitted, fitted, gravity_fit, true};
  }
  int near = 0;
  for (const auto & point : points) {
    const Eigen::Vector2f ray = point.head<2>().cast<float>() - eye.head<2>().cast<float>();
    if (std::abs(residual(point, eye, axle)) <= cfg.floor_support_band() &&
        ray.squaredNorm() <= static_cast<float>(cfg.floor_clear_range * cfg.floor_clear_range) &&
        ++near >= 3) {
      return {axle, {}, {}, true};
    }
  }
  return {gravity, {}, {}, false};
}

Patch floor_patch(const Evidence & e, const XYZ & origin, const Config & cfg,
  const Locations & obstacles, const Locations & drops)
{
  const int width = std::max(2, static_cast<int>(std::ceil(cfg.floor_check_length / patch_resolution)));
  const int half_rows = std::ceil((cfg.corridor_half_width+.45) / patch_resolution);
  const double x0 = float(origin.x())+float(first_floor_range(cfg));
  Patch patch{width, 2*half_rows, x0, -half_rows*patch_resolution,
    std::vector<int8_t>(width*2*half_rows, -1)};
  std::vector<int> hits(patch.values.size()), crossed(hits.size());
  for (const auto & point : e.floor) {
    if (auto i = patch.index(point.head<2>(),true)) {++hits[*i];}
  }
  for (const auto & xy : e.crossings) {
    if (auto i = patch.index(xy)) {++crossed[*i];}
  }
  for (size_t i = 0; i < hits.size(); ++i) {
    if (hits[i] >= 3 && (crossed[i] < 3 || crossed[i] <= hits[i])) {
      patch.values[i] = 0;
    }
  }
  for (const auto & point : e.elevated) {
    if (auto i = patch.index(point.head<2>(),true)) {patch.values[*i] = -1;}
  }
  for (const auto * marks : {&obstacles, &drops}) {
    for (const auto & xy : *marks) {
      if (auto i = patch.index(xy)) {patch.values[*i] = 100;}
    }
  }
  for (const auto & xy : e.crests) {
    if (auto i = patch.index(xy)) {patch.values[*i] = std::max<int>(50, patch.values[*i]);}
  }
  return patch;
}

Locations clear_rays(const Evidence & e, const XYZ & origin, const Config & cfg)
{
  const int bins = std::ceil(360 / cfg.clear_bin_deg);
  const double width = 2*pi / bins;
  const double start = first_floor_range(cfg), dr = patch_resolution;
  const int nr = std::floor((cfg.floor_clear_range - start) / dr);
  if (e.floor.empty() || nr < 1) {
    return {};
  }
  std::vector<int> counts(bins*nr);
  const auto polar = [&](const XY & xy) {
    const XY d = xy - origin.head<2>();
    return std::pair{static_cast<int>(std::floor((std::atan2(d.y(),d.x())+pi)/width)) % bins,
      d.norm()};
  };
  for (const auto & point : e.floor) {
    const auto [az, r] = polar(point.head<2>());
    const int radial = std::floor((r-start)/dr);
    if (radial >= 0 && radial < nr) {++counts[az*nr+radial];}
  }
  std::vector<double> reach(bins);
  for (int az = 0; az < bins; ++az) {
    int supported = 0;
    while (supported < nr && counts[az*nr+supported] >= 2) {++supported;}
    reach[az] = start + (supported-1)*dr;
  }
  const auto veto = [&](const XY & xy) {
    const auto [az, r] = polar(xy);
    for (int shift : {-1, 0, 1}) {
      auto & end = reach[(az+shift+bins)%bins];
      end = std::min(end, r-cfg.voxel);
    }
  };
  for (const auto & point : e.elevated) {veto(point.head<2>());}
  for (const auto & xy : e.crossings) {veto(xy);}
  Locations result;
  for (int az = 0; az < bins; ++az) {
    if (reach[az] >= start) {
      const double angle = (az+.5)*width-pi;
      result.push_back(origin.head<2>() + XY(std::cos(angle), std::sin(angle))*reach[az]);
    }
  }
  return result;
}

}  // namespace rover_autonomy::depth
