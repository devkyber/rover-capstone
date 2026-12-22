#include "estimator.hpp"

#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rover_estimation
{
namespace
{
constexpr double unbounded = std::numeric_limits<double>::infinity();

Quat flip_rotation(const std::string & axis)
{
  if (axis == "roll") {
    return {0., 1., 0., 0.};
  }
  if (axis == "pitch") {
    return {0., 0., 1., 0.};
  }
  throw std::invalid_argument("unknown flip axis " + axis);
}

bool is_settled(Face face)
{
  return face == Face::upright || face == Face::inverted;
}

struct Odom {Vec3 chassis; double residual;};
std::optional<Odom> wheel_odometry(const std::vector<WheelMeasurement> & samples,
  const std::map<std::string, Wheel> & wheels, double radius, bool inverted)
{
  // Same two rows per wheel as rover_core.swerve.body_twist.
  struct Row {Vec3 a; double b, weight;};
  std::vector<Row> rows;
  rows.reserve(2 * samples.size());
  Mat3 normal = Mat3::Zero();
  Vec3 rhs = Vec3::Zero();
  for (const auto & sample : samples) {
    if (sample.weight <= 0.) {
      continue;
    }
    const Wheel & wheel = wheels.at(sample.name);
    const double c = std::cos(sample.steer), s = std::sin(sample.steer);
    const Vec2 tangent(c, s), lateral(-s, c);
    const Vec2 offset = wheel.offset * lateral;
    const Vec2 contact = Vec2(wheel.x, wheel.y) + offset;
    const Vec2 jp(-contact.y(), contact.x()), jo(-offset.y(), offset.x());
    const double speed = (inverted ? -1. : 1.) * sample.rate * radius;
    rows.push_back({Vec3(c, s, tangent.dot(jp)),
      speed - sample.steer_rate * tangent.dot(jo), sample.weight});
    rows.push_back({Vec3(-s, c, lateral.dot(jp)),
      -sample.steer_rate * lateral.dot(jo), sample.weight});
  }
  if (rows.size() < 4) {
    return std::nullopt;
  }
  for (const auto & row : rows) {
    normal += row.weight * row.a * row.a.transpose();
    rhs += (row.weight * row.b) * row.a;
  }
  const double determinant = normal.determinant();
  if (std::abs(determinant) < 1e-12) {
    return std::nullopt;
  }
  Vec3 twist;
  for (Eigen::Index i = 0; i < 3; ++i) {
    Mat3 numerator = normal;
    numerator.col(i) = rhs;
    twist[i] = numerator.determinant() / determinant;
  }
  double squared = 0., weight = 0.;
  for (const auto & row : rows) {
    const double error = row.a.dot(twist) - row.b;
    squared += row.weight * error * error;
    weight += row.weight;
  }
  return Odom{twist, std::sqrt(squared / weight)};
}
}  // namespace

const char * face_name(Face face)
{
  switch (face) {
    case Face::upright: return "UPRIGHT";
    case Face::inverted: return "INVERTED";
    case Face::on_side: return "ON_SIDE";
    case Face::transition: return "TRANSITION";
  }
  throw std::logic_error("invalid face");
}

Estimator::Estimator(const EstimatorConfig & config, std::map<std::string, Wheel> wheels,
  double radius, const std::string & axis, const Vec3 & imu_rpy, const Vec3 & imu_position,
  std::optional<MagCalibration> mag, std::optional<D455Calibration> d455)
: cfg(config), kf(cfg), wheels_(std::move(wheels)), radius_(radius), flip_q_(flip_rotation(axis)),
  mount_((Eigen::AngleAxisd(imu_rpy.z(), Vec3::UnitZ()) *
    Eigen::AngleAxisd(imu_rpy.y(), Vec3::UnitY()) *
    Eigen::AngleAxisd(imu_rpy.x(), Vec3::UnitX())).toRotationMatrix()),
  imu_position_(imu_position), mag_calibration_(std::move(mag)), d455_calibration_(std::move(d455))
{
  if (d455_calibration_) {
    d455_mount_ = mount_ * d455_calibration_->rotation;
    d455_sigma_ = d455_calibration_->sigma.maxCoeff();
  }
  reset();
}

void Estimator::reset()
{
  aligned = false;
  t.reset();
  high_accel_at_.reset();
  window_.clear();
  still = false;
  samples_ = 0;
  gyro_.setZero();
  wheel_t_.reset();
  wheel_still_ = false;
  mag_ref_.reset();
  mag_time_.reset();
  d455_time_.reset();
  d455_residual_.reset();
  reset_d455_check(d455_calibration_ ? "unseen" : "uncalibrated");
  rejects_ = 0;
  counts = {};
  slip_rms.reset();
  wheel_skip.clear();
  // The selected face and previous covariance survive until re-alignment.
  reset_lidar();
}

void Estimator::add_imu(double stamp, const Vec3 & gyro, const Vec3 & accel,
  const std::string & frame_id, std::optional<double> face_time)
{
  const double event_time = face_time.value_or(stamp);
  const Vec3 g = mount_ * gyro, a = mount_ * accel;
  ++counts.imu;
  double dt = t ? stamp - *t : 0.;
  if (t && dt == 0.) {
    return;
  }
  if (t && dt < 0.) {
    reset();  // ROS clock epoch changed; retained face evidence survives.
    dt = 0.;
  }
  t = stamp;
  if (dt > cfg.imu_gap_s) {
    ++counts.gaps;
    high_accel_at_.reset();
    window_.clear();
    still = false;
    if (aligned) {
      kf.inflate(0.05, 0.3);
    }
    if (d455_calibration_) {
      reset_d455_check("stale");
      d455_time_.reset();
    }
    reset_lidar();
    return;
  }
  gyro_ = g;
  push_window(stamp, g, a);
  if (!aligned) {
    flip_update(a, g.norm(), event_time);
    if (checked_ && still && stamp - window_.front().t >= cfg.align_s) {
      const auto [gm, am] = window_mean();
      kf.align(am, gm);
      aligned = true;
      flip_inverted_ = kf.up().z() < 0.;
      flip_candidate_since_.reset();
      flip->inverted = flip_inverted_;
      flip->confirmed_at = event_time;
      flip_update(kf.up(), g.norm(), event_time);
    }
    return;
  }
  if (dt > 0.) {
    if (d455_calibration_ && frame_id == d455_calibration_->mpu_frame_id) {
      const auto [gyro, weight] = checked_gyro(stamp, g, dt);
      kf.predict(gyro, a, dt, 1. - weight);
    } else {
      if (d455_calibration_) {
        reset_d455_check("mpu_frame_mismatch");
      }
      kf.predict(g, a, dt);
    }
  }
  flip_update(kf.up(), (g - kf.bg).norm(), event_time);
  if (checked_ && still && wheels_allow_still(stamp)) {
    const auto [gm, am] = window_mean();
    kf.zupt(cfg.zupt_sigma);
    kf.zaru(gm, cfg.zaru_sigma);
    kf.gravity(am, cfg.gravity_sigma);
    ++counts.zupt;
  } else if (checked_ && !wheels_present()) {
    kf.zupt(cfg.no_wheel_vel_sigma);
    ++counts.hold;
  } else if (checked_ && tipping()) {
    kf.zupt(cfg.flip_vel_sigma);
    ++counts.hold;
  }
}

void Estimator::add_wheels(double stamp, const std::vector<WheelMeasurement> & measurements)
{
  wheel_t_ = stamp;
  wheel_still_ = std::all_of(measurements.begin(), measurements.end(),
    [this](const auto & sample) {return std::abs(sample.rate) < cfg.still_wheel_rate;});
  if (!aligned) {
    if (!wheel_still_) {
      high_accel_at_.reset();
      window_.clear();
      still = false;
    }
    return;
  }
  if (tipping()) {
    if (scan_ref_) {
      reset_lidar();
    }
    return skip_wheel("tipping");
  }
  const auto odo = wheel_odometry(measurements, wheels_, radius_, inverted());
  if (wheel_history_.empty() || stamp > wheel_history_.back().t) {
    std::optional<Vec3> twist;
    if (odo && odo->residual <= cfg.slip_rms_hard) {
      // Planar yaw is an axial rate about z and flips sign on either axis.
      twist = chassis_quat_in_base() * odo->chassis;
    }
    wheel_history_.push_back({stamp, twist});
    const double horizon = cfg.lidar.max_interval_s + cfg.lidar.max_age_s + cfg.lidar_wheel_gap_s;
    while (wheel_history_.size() > 1 && stamp - wheel_history_[1].t > horizon) {
      wheel_history_.pop_front();
    }
  }
  if (!odo) {
    return skip_wheel("fewer than two wheels");
  }
  slip_rms = odo->residual;
  if (odo->residual > cfg.slip_rms_hard) {
    return skip_wheel("slip residual");
  }
  const Vec3 c = odo->chassis, w = gyro_ - kf.bg;
  double sigma = cfg.wheel_sigma + cfg.wheel_sigma_per_mps * std::hypot(c.x(), c.y());
  if (odo->residual > cfg.slip_rms_soft || std::abs(c.z() - w.z()) > cfg.yaw_rate_gate) {
    sigma *= cfg.inflate_factor;
  }
  const Vec3 at_imu = Vec3(c.x(), c.y(), 0.) + w.cross(imu_position_);
  double gate = cfg.wheel_nis_gate;
  if (rejects_ >= cfg.wheel_reject_limit) {
    kf.inflate(0., cfg.landing_vel_sigma);
    gate = unbounded;
  }
  if (!kf.body_velocity(at_imu, {sigma, sigma, cfg.wheel_sigma_z}, gate)) {
    ++rejects_;
    return skip_wheel("NIS gate");
  }
  rejects_ = 0;
  ++counts.wheel;
  wheel_skip.clear();
}

void Estimator::skip_wheel(const char * reason)
{
  ++counts.wheel_skipped;
  wheel_skip = reason;
}

void Estimator::reset_lidar()
{
  lidar_after_ = t;
  scan_ref_.reset();
  wheel_history_.clear();
  slip_count_ = 0;
  slip_until_ = -unbounded;
  lidar_result = "waiting for scan";
}

std::optional<Vec3> Estimator::interval_wheels(double start, double end) const
{
  std::optional<Vec3> twist;
  double stamp = -unbounded, cursor = start;
  Vec3 integral = Vec3::Zero();
  for (const auto & sample : wheel_history_) {
    if (sample.t >= end) {
      break;
    }
    if (sample.t > start) {
      if (!twist || sample.t - stamp > cfg.lidar_wheel_gap_s) {
        return std::nullopt;
      }
      integral += (sample.t - cursor) * *twist;
      cursor = sample.t;
    }
    stamp = sample.t;
    twist = sample.twist;
  }
  if (!twist || end - stamp > cfg.lidar_wheel_gap_s) {
    return std::nullopt;
  }
  return (integral + (end - cursor) * *twist) / (end - start);
}

void Estimator::add_scan(Scan scan)
{
  if (!aligned || tipping() || scan.sweep_s < 0. ||
    !(0. <= *t - scan.midpoint() && *t - scan.midpoint() <= *t - scan.t &&
    *t - scan.t <= cfg.lidar.max_age_s) || (lidar_after_ && scan.t <= *lidar_after_))
  {
    return;
  }
  if (scan_ref_ && (scan.t <= scan_ref_->t ||
    scan.midpoint() - scan_ref_->midpoint() < cfg.lidar.interval_s))
  {
    return;
  }
  auto old = std::exchange(scan_ref_, std::optional<Scan>(std::move(scan)));
  if (!old) {
    return;
  }
  lidar_result = scan_ref_->midpoint() - old->midpoint() > cfg.lidar.max_interval_s ?
    "scan gap" : fuse_pair(*old, *scan_ref_);
  if (lidar_result == "ok") {
    ++counts.lidar;
  } else {
    ++counts.lidar_skipped;
    slip_count_ = 0;
    slip_until_ = -unbounded;
  }
}

const char * Estimator::fuse_pair(const Scan & old, const Scan & scan)
{
  const double start = old.midpoint(), end = scan.midpoint();
  const auto wheels = interval_wheels(start, end);
  const auto latest = std::find_if(wheel_history_.rbegin(), wheel_history_.rend(),
    [this](const auto & w) {return w.t <= *t;});
  if (!wheels || latest == wheel_history_.rend() || !latest->twist ||
    *t - latest->t > cfg.lidar_wheel_gap_s)
  {
    return "no capture wheels";
  }
  const double speed = std::hypot(wheels->x(), wheels->y());
  if (speed < cfg.lidar_idle_speed) {
    return "idle translation";
  }
  if ((latest->twist->head<2>() - wheels->head<2>()).norm() > cfg.lidar_max_wheel_change) {
    return "changing wheel velocity";
  }
  double gyro_sum = 0.;
  int n = 0;
  for (const auto & sample : window_) {
    if (sample.t > start && sample.t <= end) {
      gyro_sum += sample.g.z();
      ++n;
    }
  }
  if (n == 0 || window_.front().t > start) {
    return "no capture gyro";
  }
  const Mat3 face = chassis_quat_in_base().toRotationMatrix();
  const double yaw_rate = face(2, 2) * (gyro_sum / n - kf.bg.z());
  const auto [motion, reason] = match_scans(old, scan, cfg.lidar,
    {wheels->x(), wheels->y(), yaw_rate});
  if (!motion) {
    return reason;
  }
  if (std::abs(motion->twist.z() - yaw_rate) > cfg.lidar_yaw_gate) {
    return "gyro disagreement";
  }
  const Vec2 direction = wheels->head<2>() / speed;
  const double residual = direction.dot(motion->twist.head<2>() - wheels->head<2>());
  const double variance = direction.dot(motion->covariance.topLeftCorner<2, 2>() * direction);
  if (!kf.scan_speed(residual, variance, face.topRows<2>().transpose() * direction,
    imu_position_, cfg.lidar_nis_gate))
  {
    return "ESKF gate";
  }
  compare_lidar_wheels(end, residual, variance);
  return "ok";
}

void Estimator::compare_lidar_wheels(double stamp, double error, double variance)
{
  const double sigma = cfg.lidar_slip_linear_sigma;
  if (error * error > cfg.lidar_slip_gate * (variance + sigma * sigma)) {
    slip_count_ = std::max(0, slip_count_) + 1;
    if (slip_count_ >= cfg.lidar_slip_pairs) {
      if (!lidar_slip(*t)) {
        ++counts.lidar_slip_events;
      }
      slip_until_ = stamp + cfg.lidar_slip_hold_s;
    }
  } else {
    slip_count_ = std::min(0, slip_count_) - 1;
    if (slip_count_ <= -cfg.lidar_slip_pairs) {
      slip_until_ = -unbounded;
    }
  }
}

void Estimator::add_d455_gyro(double stamp, const Vec3 & gyro, const std::string & frame_id)
{
  if (!d455_calibration_ || !t) {
    return;
  }
  if (frame_id != d455_calibration_->frame_id || !std::isfinite(stamp) || stamp <= 0. ||
    std::abs(stamp - *t) > cfg.d455_max_age_s || !gyro.allFinite())
  {
    reset_d455_check("invalid_sample");
    ++counts.d455_rejected;
    return;
  }
  if (d455_time_ && stamp <= *d455_time_) {
    return;
  }
  d455_time_ = stamp;
  if (d455_pending_.size() == 8) {
    d455_pending_.pop_front();
  }
  d455_pending_.push_back({stamp, d455_mount_ * (gyro - d455_calibration_->bias)});
}

void Estimator::reset_d455_check(const char * state)
{
  d455_pending_.clear();
  d455_agreement_ = 0;
  d455_match_time_.reset();
  d455_state_ = state;
}

std::pair<Vec3, double> Estimator::checked_gyro(double stamp, const Vec3 & mpu, double dt)
{
  std::optional<GyroSample> sample;
  while (!d455_pending_.empty() && d455_pending_.front().t <= stamp) {
    sample = d455_pending_.front();
    d455_pending_.pop_front();
  }
  if (d455_match_time_ && stamp - *d455_match_time_ > cfg.d455_max_age_s) {
    d455_agreement_ = 0;
    d455_state_ = "stale";
  }
  if (!sample || stamp - sample->t > cfg.d455_max_age_s) {
    if (d455_time_ && stamp - *d455_time_ > cfg.d455_max_age_s) {
      d455_agreement_ = 0;
      d455_state_ = "stale";
    }
    return {mpu, 0.};
  }
  d455_match_time_ = sample->t;
  d455_residual_ = (sample->g - (mpu - kf.bg)).norm();
  if (*d455_residual_ > cfg.d455_max_disagreement) {
    d455_agreement_ = 0;
    d455_state_ = "disagrees_with_mpu";
    ++counts.d455_rejected;
    return {mpu, 0.};
  }
  d455_agreement_ = std::min(d455_agreement_ + 1, cfg.d455_recovery_samples);
  if (d455_agreement_ < cfg.d455_recovery_samples) {
    d455_state_ = "checking_agreement";
    return {mpu, 0.};
  }
  d455_state_ = "fused";
  ++counts.d455_fused;
  const double mpu_variance = cfg.gyro_noise * cfg.gyro_noise / dt;
  const double weight = std::min(0.5, mpu_variance / (mpu_variance + d455_sigma_ * d455_sigma_));
  return {(1. - weight) * mpu + weight * sample->g, weight};
}

void Estimator::add_mag(double stamp, const Vec3 & mag, const std::string & frame_id)
{
  if (!aligned || !mag_calibration_ || frame_id != mag_calibration_->frame_id ||
    !std::isfinite(stamp) || std::abs(stamp - *t) > cfg.mag_max_age_s ||
    (mag_time_ && stamp <= *mag_time_))
  {
    return;
  }
  mag_time_ = stamp;
  if (tipping() || !mag.allFinite()) {
    return;
  }
  const auto & calibration = *mag_calibration_;
  const Vec3 mounted = mount_ * (calibration.correction * (mag - calibration.offset));
  const double norm = mounted.norm();
  if (std::abs(norm - calibration.field) > cfg.mag_norm_tolerance * calibration.field) {
    return;
  }
  const Vec3 world = kf.rotation() * mounted;
  if (world.head<2>().norm() < 0.15 * norm) {
    return;
  }
  const double dip = world.z() / norm;
  if (!mag_ref_) {
    if (still && wheels_allow_still(stamp)) {
      mag_ref_ = std::make_pair(std::atan2(world.y(), world.x()), dip);
    }
    return;
  }
  if (std::abs(dip - mag_ref_->second) > cfg.mag_dip_tolerance) {
    return;
  }
  if (kf.heading(mounted, mag_ref_->first, cfg.mag_sigma)) {
    ++counts.mag;
  }
}

void Estimator::push_window(double stamp, const Vec3 & g, const Vec3 & a)
{
  window_.push_back({stamp, g, a});
  const double horizon = aligned ? cfg.still_window_s : std::max(cfg.align_s, cfg.still_window_s);
  while (window_.size() > 1 && stamp - window_[1].t >= horizon) {
    window_.pop_front();
  }
  checked_ = (++samples_ % cfg.still_check_every == 0);
  if (!checked_) {
    return;
  }
  const auto [gm, am] = window_mean();
  Vec3 gs = Vec3::Zero(), as = Vec3::Zero();
  double fastest = 0.;
  for (const auto & sample : window_) {
    gs.array() += (sample.g - gm).array().square();
    as.array() += (sample.a - am).array().square();
    fastest = std::max(fastest, (sample.g - kf.bg).norm());
  }
  const double n = static_cast<double>(window_.size());
  const bool gyro_quiet = aligned ? fastest < cfg.still_gyro :
    std::sqrt(gs.maxCoeff() / n) < cfg.still_gyro_std && gm.norm() < cfg.still_gyro_max_mean;
  const double spread = std::sqrt(as.maxCoeff() / n);
  const double span = stamp - window_.front().t;
  const bool stable = gyro_quiet && std::abs(am.norm() - gravity_mps2) < 0.5;
  if (aligned) {
    still = span >= cfg.still_window_s && stable && spread < cfg.still_accel_std;
    return;
  }
  if (!stable || !wheels_allow_still(stamp) || !(spread < 2. * cfg.still_accel_std)) {
    high_accel_at_.reset();
    window_.clear();
    window_.push_back({stamp, g, a});
    still = false;
    return;
  }
  // A noisy prefix cannot become quiet just by dilution in a longer window.
  if (spread >= cfg.still_accel_std) {
    high_accel_at_ = stamp;
  } else if (high_accel_at_ && *high_accel_at_ < window_.front().t) {
    high_accel_at_.reset();
  }
  still = span >= cfg.still_window_s &&
    (!high_accel_at_ || (span >= cfg.align_s && alignment_vibration(am)));
}

bool Estimator::alignment_vibration(const Vec3 & am) const
{
  // Fit only the measured vibration frequency. The alignment itself still
  // uses unfiltered means and runtime standstill detection uses raw samples.
  if (window_.size() < 100) {
    return false;
  }
  const double n = static_cast<double>(window_.size());
  const double omega = 2. * std::acos(-1.) * cfg.align_vibration_hz;
  const double start = window_.front().t;
  Vec2 mean = Vec2::Zero();
  std::vector<Vec2> basis;
  basis.reserve(window_.size());
  double previous = start;
  for (const auto & sample : window_) {
    if (sample.t - previous > .01) {
      return false;
    }
    previous = sample.t;
    const double phase = omega * (sample.t - start);
    basis.emplace_back(std::sin(phase), std::cos(phase));
    mean += basis.back();
  }
  mean /= n;
  Eigen::Matrix2d gram = Eigen::Matrix2d::Zero();
  Eigen::Matrix<double, 2, 3> rhs = Eigen::Matrix<double, 2, 3>::Zero();
  for (std::size_t i = 0; i < basis.size(); ++i) {
    basis[i] -= mean;
    gram += basis[i] * basis[i].transpose();
    rhs += basis[i] * (window_[i].a - am).transpose();
  }
  if (!(gram.determinant() > 1e-12)) {
    return false;
  }
  const Eigen::Matrix<double, 2, 3> fit = gram.inverse() * rhs;
  Vec3 squared = Vec3::Zero();
  for (std::size_t i = 0; i < basis.size(); ++i) {
    const Vec3 error = window_[i].a - am - fit.transpose() * basis[i];
    if (!error.allFinite() || error.cwiseAbs().maxCoeff() >= cfg.still_accel_std) {
      return false;
    }
    squared.array() += error.array().square();
  }
  return std::sqrt(squared.maxCoeff() / n) < .5 * cfg.still_accel_std;
}

std::pair<Vec3, Vec3> Estimator::window_mean() const
{
  Vec3 g = Vec3::Zero(), a = Vec3::Zero();
  for (const auto & sample : window_) {
    g += sample.g;
    a += sample.a;
  }
  const double n = static_cast<double>(window_.size());
  return {g / n, a / n};
}

bool Estimator::wheels_present() const
{
  return wheel_t_ && t && *t - *wheel_t_ <= cfg.wheel_timeout_s;
}

bool Estimator::wheels_allow_still(double stamp) const
{
  return !wheel_t_ || stamp - *wheel_t_ > cfg.wheel_timeout_s || wheel_still_;
}

bool Estimator::tipping() const
{
  const Vec3 w = gyro_ - kf.bg;
  return (flip && !is_settled(flip->face)) || std::hypot(w.x(), w.y()) > cfg.tip_rate_skip;
}

void Estimator::flip_update(const Vec3 & up, double gyro_norm, double stamp)
{
  const double norm = up.norm();
  const double z = up.z() / (norm == 0. ? 1. : norm);
  Face face = Face::transition;
  if (gyro_norm > cfg.flip.tumble_rate) {
    flip_candidate_since_.reset();
  } else if (!(std::abs(z) > cfg.flip.enter_face)) {
    flip_candidate_since_.reset();
    if (std::abs(z) < cfg.flip.side_band) {
      face = Face::on_side;
    }
  } else {
    const bool candidate = z < 0.;
    if (candidate != flip_inverted_) {
      if (!flip_candidate_since_) {
        flip_candidate_since_ = stamp;
      }
      if (stamp - *flip_candidate_since_ >= cfg.flip.settle_s) {
        flip_inverted_ = candidate;
      }
    }
    if (candidate == flip_inverted_) {
      flip_candidate_since_.reset();
      face = candidate ? Face::inverted : Face::upright;
    }
  }
  if (aligned && flip && !is_settled(flip->face) && is_settled(face)) {
    kf.inflate(cfg.landing_pos_sigma, cfg.landing_vel_sigma);
  }
  const bool changed = !flip || flip->face != face;
  const auto confirmed_at = is_settled(face) ? std::optional<double>{stamp} :
    (flip && flip->inverted == flip_inverted_ ? flip->confirmed_at : std::nullopt);
  flip = FlipStatus{face, flip_inverted_, z, confirmed_at};
  if (changed || (scan_ref_ && tipping())) {
    reset_lidar();
  }
}

Quat Estimator::chassis_quat_in_base() const
{
  return inverted() ? flip_q_ : Quat::Identity();
}

std::pair<Vec3, Vec3> Estimator::base_twist() const
{
  return {base_quat().conjugate() * kf.v, chassis_quat_in_base() * (gyro_ - kf.bg)};
}

Vec3 Estimator::base_rpy() const
{
  const Mat3 R = base_quat().toRotationMatrix();
  return {std::atan2(R(2, 1), R(2, 2)), std::asin(std::clamp(-R(2, 0), -1., 1.)),
    std::atan2(R(1, 0), R(0, 0))};
}

double Estimator::align_progress() const
{
  if (aligned) {
    return 1.;
  }
  return still && !window_.empty() ?
    std::min(1., (window_.back().t - window_.front().t) / cfg.align_s) : 0.;
}
}  // namespace rover_estimation
