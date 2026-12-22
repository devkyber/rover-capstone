#include "estimator.hpp"

#include <Eigen/LU>
#include <cmath>

namespace rover_estimation
{
namespace
{
constexpr double unbounded = std::numeric_limits<double>::infinity();
const Vec3 up_force{0., 0., gravity_mps2};

Mat3 skew(const Vec3 & w)
{
  Mat3 m;
  m << 0., -w.z(), w.y(), w.z(), 0., -w.x(), -w.y(), w.x(), 0.;
  return m;
}

Quat exp_quat(const Vec3 & theta)
{
  const double a = theta.norm();
  if (a < 1e-9) {
    return Quat(1., 0.5 * theta.x(), 0.5 * theta.y(), 0.5 * theta.z()).normalized();
  }
  const Vec3 v = (std::sin(a / 2) / a) * theta;
  return {std::cos(a / 2), v.x(), v.y(), v.z()};
}
}  // namespace

Eskf::Eskf(const EstimatorConfig & config)
: sg_(config.gyro_noise), sa_(config.accel_noise), sbg_(config.gyro_bias_rw),
  sba_(config.accel_bias_rw), sba_initial_(config.accel_bias_prior_sigma)
{
}

void Eskf::align(const Vec3 & accel, const Vec3 & gyro)
{
  p.setZero();
  v.setZero();
  nis.clear();
  const Vec3 up = accel.normalized();
  q = up.z() < -0.999999 ? Quat(0., 1., 0., 0.) :
    Quat(1. + up.z(), up.y(), -up.x(), 0.).normalized();
  bg = gyro;
  // Attribute the magnitude residual to bias along the measured up axis.
  ba = (accel.norm() - gravity_mps2) * this->up();
  const double tilt = 2 * pi / 180, gyro_sigma = 0.5 * pi / 180;
  const double var_ba = sba_initial_ * sba_initial_;
  P.setZero();
  P.diagonal() << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4,
    tilt * tilt, tilt * tilt, gyro_sigma * gyro_sigma,
    gyro_sigma * gyro_sigma, gyro_sigma * gyro_sigma, gyro_sigma * gyro_sigma,
    var_ba, var_ba, var_ba;
}

void Eskf::predict(const Vec3 & gyro, const Vec3 & accel, double dt, double gyro_bias_scale)
{
  const Vec3 w = gyro - gyro_bias_scale * bg, a = accel - ba;
  const Mat3 R = rotation(), I = Mat3::Identity();
  const Vec3 world_accel = R * a - up_force;
  p += v * dt + (0.5 * dt * dt) * world_accel;
  v += world_accel * dt;
  q = (q * exp_quat(w * dt)).normalized();

  Covariance F = Covariance::Identity();
  F.block<3, 3>(0, 3) = I * dt;
  F.block<3, 3>(3, 6) = -R * skew(a) * dt;
  F.block<3, 3>(3, 12) = -R * dt;
  F.block<3, 3>(6, 6) = I - skew(w) * dt;
  F.block<3, 3>(6, 9) = -I * (dt * gyro_bias_scale);
  P = (F * P * F.transpose()).eval();
  P.diagonal().segment<3>(3).array() += sa_ * sa_ * dt;
  P.diagonal().segment<3>(6).array() += sg_ * sg_ * dt;
  P.diagonal().segment<3>(9).array() += sbg_ * sbg_ * dt;
  P.diagonal().segment<3>(12).array() += sba_ * sba_ * dt;
}

template<int N>
bool Eskf::update(const char * name, const Eigen::Matrix<double, N, 1> & residual,
  const Eigen::Matrix<double, N, 15> & H, const Eigen::Matrix<double, N, N> & noise,
  double gate)
{
  const Eigen::Matrix<double, N, N> S = H * P * H.transpose() + noise;
  const Eigen::Matrix<double, N, N> inverse = S.inverse();
  const double innovation = residual.dot(inverse * residual);
  nis[name] = innovation;
  if (innovation > gate) {
    return false;
  }
  const Eigen::Matrix<double, 15, N> K = P * H.transpose() * inverse;
  const Eigen::Matrix<double, 15, 1> dx = K * residual;
  const Covariance A = Covariance::Identity() - K * H;
  P = (A * P * A.transpose() + K * noise * K.transpose()).eval();
  P = (0.5 * (P + P.transpose())).eval();
  p += dx.template segment<3>(0);
  v += dx.template segment<3>(3);
  q = (q * exp_quat(dx.template segment<3>(6))).normalized();
  bg += dx.template segment<3>(9);
  ba += dx.template segment<3>(12);
  return true;
}

bool Eskf::body_velocity(const Vec3 & velocity, const Vec3 & sigma, double gate)
{
  const Mat3 Rt = rotation().transpose();
  const Vec3 body_v = Rt * v;
  Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
  H.block<3, 3>(0, 3) = Rt;
  H.block<3, 3>(0, 6) = skew(body_v);
  return update<3>("wheel", velocity - body_v,
    H, sigma.array().square().matrix().asDiagonal(), gate);
}

bool Eskf::scan_speed(double residual, double variance, const Vec3 & direction,
  const Vec3 & imu_position, double gate)
{
  const Mat3 Rt = rotation().transpose();
  Eigen::Matrix<double, 1, 15> H = Eigen::Matrix<double, 1, 15>::Zero();
  H.segment<3>(3) = direction.transpose() * Rt;
  H.segment<3>(6) = direction.transpose() * skew(Rt * v);
  H.segment<3>(9) = -direction.transpose() * skew(imu_position);
  return update<1>("lidar", Eigen::Matrix<double, 1, 1>::Constant(residual), H,
    Eigen::Matrix<double, 1, 1>::Constant(variance), gate);
}

void Eskf::zupt(double sigma)
{
  Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
  H.block<3, 3>(0, 3).setIdentity();
  update<3>("zupt", -v, H, Mat3::Identity() * (sigma * sigma), unbounded);
}

void Eskf::zaru(const Vec3 & gyro, double sigma)
{
  Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
  H.block<3, 3>(0, 9).setIdentity();
  update<3>("zaru", gyro - bg, H, Mat3::Identity() * (sigma * sigma), unbounded);
}

void Eskf::gravity(const Vec3 & accel, double sigma)
{
  const Vec3 force = rotation().transpose() * up_force;
  Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
  H.block<3, 3>(0, 6) = skew(force);
  H.block<3, 3>(0, 12).setIdentity();
  update<3>("gravity", accel - (force + ba), H, Mat3::Identity() * (sigma * sigma), 30.);
}

bool Eskf::heading(const Vec3 & mag, double reference, double sigma)
{
  const Mat3 R = rotation();
  const Vec3 m = R * mag;
  const double horizontal = m.head<2>().squaredNorm();
  if (horizontal < 1e-12) {
    return false;
  }
  const Vec3 J = Vec3(-m.y(), m.x(), 0.) / horizontal;
  Eigen::Matrix<double, 1, 15> H = Eigen::Matrix<double, 1, 15>::Zero();
  H.segment<3>(6) = J.transpose() * (-R * skew(mag));
  const double delta = reference - std::atan2(m.y(), m.x());
  return update<1>("mag", Eigen::Matrix<double, 1, 1>::Constant(
      std::atan2(std::sin(delta), std::cos(delta))), H,
    Eigen::Matrix<double, 1, 1>::Constant(sigma * sigma), 9.);
}

void Eskf::inflate(double pos_sigma, double vel_sigma)
{
  P.diagonal().head<3>().array() += pos_sigma * pos_sigma;
  P.diagonal().segment<3>(3).array() += vel_sigma * vel_sigma;
}
}  // namespace rover_estimation
