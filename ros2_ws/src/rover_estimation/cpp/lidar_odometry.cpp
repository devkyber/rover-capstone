#include "estimator.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>

namespace rover_estimation
{
namespace
{
using Points = std::vector<Vec2>;
using Result = std::pair<std::optional<ScanMotion>, const char *>;

Points points(const Scan & scan, const LidarOdomConfig & cfg)
{
  const double min_range = std::max(scan.range_min, cfg.min_range);
  const double max_range = std::min(scan.range_max, cfg.max_range);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  Points out;
  out.reserve(scan.ranges->size());
  for (std::size_t i = 0; i < scan.ranges->size(); ++i) {
    const double r = (*scan.ranges)[i];
    if (!std::isfinite(r) || !(r >= min_range && r <= max_range)) {
      out.emplace_back(nan, nan);
      continue;
    }
    const double a = scan.angle_min + scan.mount_yaw + i * scan.angle_increment;
    out.push_back(r * Vec2(std::cos(a), std::sin(a)) + scan.mount_xy);
  }
  return out;
}

Points normals(const Points & points, bool circular, double max_gap)
{
  const auto count = points.size();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  Points out(count, Vec2(nan, nan));
  const std::size_t edge = circular ? 0 : 1;
  for (std::size_t i = edge; i < count - edge; ++i) {
    const Vec2 before = points[i] - points[(i + count - 1) % count];
    const Vec2 after = points[(i + 1) % count] - points[i];
    const Vec2 tangent = before + after;
    const double length = std::hypot(tangent.x(), tangent.y());
    if (length > 1e-4 && before.norm() < max_gap && after.norm() < max_gap) {
      out[i] = Vec2(-tangent.y(), tangent.x()) / length;
    }
  }
  return out;
}

struct Fit
{
  Mat3 normal = Mat3::Zero();
  Vec3 rhs = Vec3::Zero();
  double rms2 = 0.;
  int count = 0;
};

Fit correspondences(const Points & source, const Points & target, const Points & normals,
  const Scan & old, bool circular, const Vec3 & delta, const LidarOdomConfig & cfg, bool inliers)
{
  Fit fit;
  const Eigen::Rotation2Dd rotate(delta.z());
  const int count = static_cast<int>(target.size());
  const double centre = (count - 1) * old.angle_increment / 2;
  const double limit = inliers ? cfg.inlier_m : cfg.correspondence_m;
  for (const auto & p : source) {
    const Vec2 lever = rotate * p, moved = lever + delta.head<2>();
    const Vec2 relative = moved - old.mount_xy;
    const double raw = std::atan2(relative.y(), relative.x()) - old.mount_yaw - old.angle_min;
    double wrapped = std::fmod(raw - centre + pi, tau);
    if (wrapped < 0.) {
      wrapped += tau;
    }
    const double bin = std::nearbyint((wrapped - pi + centre) / old.angle_increment);
    if (!std::isfinite(bin) || bin < -cfg.beam_search || bin > count + cfg.beam_search) {
      continue;
    }
    const int middle = static_cast<int>(bin);
    int best = -1;
    double best_distance = limit * limit;
    for (int offset = -cfg.beam_search; offset <= cfg.beam_search; ++offset) {
      int i = middle + offset;
      if (circular) {
        i = (i % count + count) % count;
      }
      if (i < 0 || i >= count || !std::isfinite(normals[i].x())) {
        continue;
      }
      const double distance = (moved - target[i]).squaredNorm();
      if (distance < best_distance) {
        best = i;
        best_distance = distance;
      }
    }
    if (best < 0) {
      continue;
    }
    const Vec2 & n = normals[best];
    const double residual = (moved - target[best]).dot(n);
    if (inliers && std::abs(residual) >= cfg.inlier_m) {
      continue;
    }
    const Vec3 j(n.x(), n.y(), (lever.x() * n.y() - lever.y() * n.x()) / cfg.yaw_scale_m);
    const double weight = inliers ? 1. : cfg.huber_m / std::max(cfg.huber_m, std::abs(residual));
    const Vec3 weighted = j * weight;
    fit.normal += weighted * j.transpose();
    fit.rhs += weighted * residual;
    fit.rms2 += residual * residual;
    ++fit.count;
  }
  return fit;
}

Vec3 twist(const Vec3 & delta, double dt)
{
  const double half = delta.z() / 2;
  const double scale = std::abs(half) > 1e-6 ? half / std::sin(half) : 1.;
  const Vec2 velocity = scale * (Eigen::Rotation2Dd(-half) * delta.head<2>());
  return Vec3(velocity.x(), velocity.y(), delta.z()) / dt;
}
}  // namespace

Result match_scans(const Scan & old, const Scan & scan, const LidarOdomConfig & cfg,
  const Vec3 & guess)
{
  const double dt = scan.midpoint() - old.midpoint();
  if (!(cfg.interval_s <= dt && dt <= cfg.max_interval_s)) {
    return {std::nullopt, "scan gap"};
  }
  for (const Scan * input : {&old, &scan}) {
    if (input->ranges->size() < static_cast<std::size_t>(cfg.min_points) ||
      input->angle_increment <= 0. || !std::isfinite(input->angle_increment) ||
      !std::isfinite(input->angle_min) || !std::isfinite(input->mount_yaw) ||
      !input->mount_xy.allFinite())
    {
      return {std::nullopt, "invalid scan"};
    }
  }
  const Points target = points(old, cfg);
  const double span = target.size() * old.angle_increment;
  const bool circular = std::abs(span - tau) <=
    std::max(1e-9 * std::max(std::abs(span), tau), 0.01 * old.angle_increment);
  const Points target_normals = normals(target, circular, cfg.max_surface_gap);
  const Points new_points = points(scan, cfg);
  const std::size_t stride = (new_points.size() + cfg.max_points - 1) / cfg.max_points;
  Points source;
  source.reserve(cfg.max_points);
  for (std::size_t i = 0; i < new_points.size(); i += stride) {
    if (std::isfinite(new_points[i].x())) {
      source.push_back(new_points[i]);
    }
  }
  const auto normal_count = std::count_if(target_normals.begin(), target_normals.end(),
    [](const Vec2 & n) {return std::isfinite(n.x());});
  if (source.size() < static_cast<std::size_t>(cfg.min_points) || normal_count < cfg.min_points) {
    return {std::nullopt, "few points"};
  }
  const Vec3 bound = (0.5 * dt) * Vec3(cfg.max_speed, cfg.max_speed, cfg.max_yaw_rate);
  Vec3 delta = (guess * dt).cwiseMax(-bound).cwiseMin(bound);
  const Vec3 scale(1., 1., 1. / cfg.yaw_scale_m);
  for (int i = 0; i < cfg.iterations; ++i) {
    const Fit fit = correspondences(source, target, target_normals, old, circular, delta, cfg, false);
    if (fit.count < cfg.min_points) {
      return {std::nullopt, "few correspondences"};
    }
    const Eigen::SelfAdjointEigenSolver<Mat3> solver(fit.normal);
    const Vec3 eigen = solver.eigenvalues();
    if (eigen.x() <= cfg.singular_eigen_ratio * eigen.z()) {
      return {std::nullopt, "singular geometry"};
    }
    Vec3 residual = solver.eigenvectors().transpose() * fit.rhs;
    for (Eigen::Index j = 0; j < 3; ++j) {
      residual[j] = eigen[j] >= cfg.weak_eigen_ratio * eigen.z() ? -residual[j] / eigen[j] : 0.;
    }
    const Vec3 step = scale.cwiseProduct(solver.eigenvectors() * residual);
    delta += step;
    if (step.cwiseAbs().maxCoeff() < cfg.convergence) {
      break;
    }
  }
  const Fit inliers = correspondences(source, target, target_normals, old, circular, delta, cfg, true);
  if (inliers.count < std::max<double>(cfg.min_points, cfg.min_inlier_fraction * source.size())) {
    return {std::nullopt, "few inliers"};
  }
  const double rms2 = inliers.rms2 / inliers.count;
  if (rms2 > cfg.max_rms_m * cfg.max_rms_m) {
    return {std::nullopt, "large residual"};
  }
  const Eigen::SelfAdjointEigenSolver<Mat3> solver(inliers.normal);
  const Vec3 eigen = solver.eigenvalues();
  if (eigen.x() / eigen.z() <= cfg.singular_eigen_ratio) {
    return {std::nullopt, "singular geometry"};
  }
  if (std::abs(delta.z()) > cfg.max_yaw_rate * dt) {
    return {std::nullopt, "yaw rate limit"};
  }
  const Vec3 velocity = twist(delta, dt);
  if (std::hypot(velocity.x(), velocity.y()) > cfg.max_speed) {
    return {std::nullopt, "speed limit"};
  }
  Vec3 variance = Vec3::Constant(std::max(rms2, 0.005 * 0.005)).cwiseQuotient(eigen);
  for (Eigen::Index i = 0; i < 3; ++i) {
    if (eigen[i] < cfg.weak_eigen_ratio * eigen.z()) {
      variance[i] += (cfg.max_speed * dt) * (cfg.max_speed * dt);
    }
  }
  const Mat3 axes = scale.asDiagonal() * solver.eigenvectors();
  const Mat3 pose_cov = axes * variance.asDiagonal() * axes.transpose();
  Mat3 jac;
  for (Eigen::Index i = 0; i < 3; ++i) {
    const Vec3 d = 1e-5 * Vec3::Unit(i);
    jac.col(i) = (twist(delta + d, dt) - twist(delta - d, dt)) / 2e-5;
  }
  Mat3 cov = jac * pose_cov * jac.transpose();
  cov.diagonal() += Vec3(cfg.linear_sigma, cfg.linear_sigma, cfg.yaw_sigma).array().square().matrix();
  return {ScanMotion{velocity, cov}, "ok"};
}
}  // namespace rover_estimation
