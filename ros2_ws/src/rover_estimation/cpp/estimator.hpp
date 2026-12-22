#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "estimator_defaults.hpp"

namespace rover_estimation
{
using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;
using Covariance = Eigen::Matrix<double, 15, 15>;
inline constexpr double pi = 3.14159265358979323846;
inline constexpr double tau = 2.0 * pi;

struct Scan
{
  double t;
  std::shared_ptr<const std::vector<float>> ranges;
  double angle_min, angle_increment, range_min, range_max;
  Vec2 mount_xy;
  double mount_yaw, sweep_s;
  double midpoint() const {return t + sweep_s / 2;}
};

struct ScanMotion
{
  Vec3 twist;
  Mat3 covariance;
};

std::pair<std::optional<ScanMotion>, const char *> match_scans(
  const Scan & old, const Scan & scan, const LidarOdomConfig & config, const Vec3 & guess);

class Eskf
{
public:
  explicit Eskf(const EstimatorConfig & config);
  Mat3 rotation() const {return q.toRotationMatrix();}
  Vec3 up() const {return rotation().row(2).transpose();}
  void align(const Vec3 & accel, const Vec3 & gyro);
  void predict(const Vec3 & gyro, const Vec3 & accel, double dt, double gyro_bias_scale = 1.);
  void inflate(double pos_sigma, double vel_sigma);
  bool body_velocity(const Vec3 & velocity, const Vec3 & sigma, double gate);
  bool scan_speed(double residual, double variance, const Vec3 & direction,
    const Vec3 & imu_position, double gate);
  void zupt(double sigma);
  void zaru(const Vec3 & gyro, double sigma);
  void gravity(const Vec3 & accel, double sigma);
  bool heading(const Vec3 & mag, double reference, double sigma);

  Vec3 p = Vec3::Zero(), v = Vec3::Zero(), bg = Vec3::Zero(), ba = Vec3::Zero();
  Quat q = Quat::Identity();
  Covariance P = Covariance::Identity() * 1e-6;
  std::map<std::string, double> nis;

private:
  template<int N>
  bool update(const char * name, const Eigen::Matrix<double, N, 1> & residual,
    const Eigen::Matrix<double, N, 15> & H, const Eigen::Matrix<double, N, N> & noise,
    double gate);
  double sg_, sa_, sbg_, sba_, sba_initial_;
};

enum class Face {upright, inverted, on_side, transition};
const char * face_name(Face face);

struct FlipStatus {Face face; bool inverted; double up_z; std::optional<double> confirmed_at;};
struct Wheel {double x, y, offset;};
struct WheelMeasurement {std::string name; double steer, steer_rate, rate, weight;};

struct MagCalibration
{
  std::string frame_id;
  Vec3 offset;
  Mat3 correction;
  double field;
};

struct D455Calibration
{
  std::string frame_id, mpu_frame_id;
  Vec3 bias, sigma;
  Mat3 rotation;
};

struct Counts
{
  int imu = 0, wheel = 0, wheel_skipped = 0, zupt = 0, hold = 0, mag = 0, gaps = 0;
  int lidar = 0, lidar_skipped = 0, lidar_slip_events = 0;
  int d455_fused = 0, d455_rejected = 0;
};

class Estimator
{
public:
  Estimator(const EstimatorConfig & config, std::map<std::string, Wheel> wheels,
    double radius, const std::string & axis, const Vec3 & imu_rpy, const Vec3 & imu_position,
    std::optional<MagCalibration> mag = {}, std::optional<D455Calibration> d455 = {});
  void reset();
  void add_imu(double stamp, const Vec3 & gyro, const Vec3 & accel, const std::string & frame_id,
    std::optional<double> face_time = {});
  void add_wheels(double stamp, const std::vector<WheelMeasurement> & measurements);
  void add_scan(Scan scan);
  void add_mag(double stamp, const Vec3 & mag, const std::string & frame_id);
  void add_d455_gyro(double stamp, const Vec3 & gyro, const std::string & frame_id);

  bool wheels_present() const;
  bool lidar_slip(double stamp) const {return stamp < slip_until_;}
  bool inverted() const {return flip && flip->inverted;}
  Quat chassis_quat_in_base() const;
  Quat base_quat() const {return kf.q * chassis_quat_in_base();}
  Vec3 base_position() const {return kf.p - kf.rotation() * imu_position_;}
  std::pair<Vec3, Vec3> base_twist() const;
  Vec3 base_rpy() const;
  double align_progress() const;
  bool has_mag_reference() const {return mag_ref_.has_value();}
  const char * d455_state() const {return d455_state_;}
  std::optional<double> d455_residual() const {return d455_residual_;}

  const EstimatorConfig cfg;
  Eskf kf;
  bool aligned = false, still = false;
  std::optional<double> t, slip_rms;
  std::optional<FlipStatus> flip;
  Counts counts;
  std::string wheel_skip, lidar_result;

private:
  struct ImuSample {double t; Vec3 g, a;};
  struct GyroSample {double t; Vec3 g;};
  struct WheelSample {double t; std::optional<Vec3> twist;};
  void flip_update(const Vec3 & up, double gyro_norm, double stamp);
  bool tipping() const;
  bool wheels_allow_still(double stamp) const;
  bool alignment_vibration(const Vec3 & am) const;
  void reset_d455_check(const char * state);
  std::pair<Vec3, double> checked_gyro(double stamp, const Vec3 & mpu, double dt);
  void push_window(double stamp, const Vec3 & gyro, const Vec3 & accel);
  std::pair<Vec3, Vec3> window_mean() const;
  void skip_wheel(const char * reason);
  void reset_lidar();
  std::optional<Vec3> interval_wheels(double start, double end) const;
  const char * fuse_pair(const Scan & old, const Scan & scan);
  void compare_lidar_wheels(double stamp, double error, double variance);

  std::map<std::string, Wheel> wheels_;
  double radius_;
  Quat flip_q_;
  Mat3 mount_;
  Vec3 imu_position_, gyro_ = Vec3::Zero();
  const std::optional<MagCalibration> mag_calibration_;
  const std::optional<D455Calibration> d455_calibration_;
  Mat3 d455_mount_ = Mat3::Identity();
  double d455_sigma_ = 0.;
  const char * d455_state_ = "uncalibrated";
  int d455_agreement_ = 0;
  std::optional<double> mag_time_, d455_time_, d455_match_time_, d455_residual_;
  std::deque<GyroSample> d455_pending_;
  std::deque<ImuSample> window_;
  std::optional<double> high_accel_at_;
  std::deque<WheelSample> wheel_history_;
  std::optional<double> wheel_t_, lidar_after_, flip_candidate_since_;
  std::optional<std::pair<double, double>> mag_ref_;
  std::optional<Scan> scan_ref_;
  bool wheel_still_ = false, flip_inverted_ = false, checked_ = false;
  int samples_ = 0, rejects_ = 0, slip_count_ = 0;
  double slip_until_ = -std::numeric_limits<double>::infinity();
};
}  // namespace rover_estimation
