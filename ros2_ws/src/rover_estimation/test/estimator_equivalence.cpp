#include "estimator.hpp"

#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace
{
using namespace rover_estimation;

Vec3 vector(std::istream & input)
{
  double x, y, z;
  if (!(input >> x >> y >> z)) {
    throw std::runtime_error("incomplete vector");
  }
  return {x, y, z};
}

template<typename Derived>
void write_vector(const Eigen::MatrixBase<Derived> & value)
{
  for (Eigen::Index i = 0; i < value.size(); ++i) {
    std::cout << ' ' << value[i];
  }
}

void snapshot(const Estimator & est)
{
  const auto & c = est.counts;
  const auto & kf = est.kf;
  std::cout << std::quoted(est.flip ? face_name(est.flip->face) : "") << ' '
            << std::quoted(est.wheel_skip) << ' ' << std::quoted(est.lidar_result) << ' '
            << std::quoted(est.d455_state());
  std::cout << ' ' << est.aligned << ' ' << est.still << ' ' << est.inverted()
            << ' ' << est.wheels_present() << ' ' << (est.t && est.lidar_slip(*est.t))
            << ' ' << est.has_mag_reference()
            << ' ' << c.imu << ' ' << c.wheel << ' ' << c.wheel_skipped << ' ' << c.zupt
            << ' ' << c.hold << ' ' << c.mag << ' ' << c.gaps << ' ' << c.lidar
            << ' ' << c.lidar_skipped << ' ' << c.lidar_slip_events
            << ' ' << c.d455_fused << ' ' << c.d455_rejected
            << ' ' << (est.flip ? est.flip->up_z : 0.) << ' ' << est.align_progress()
            << ' ' << est.slip_rms.value_or(-1.);
  const auto [v, w] = est.base_twist();
  write_vector(est.base_position());
  write_vector(est.base_quat().coeffs());
  write_vector(v);
  write_vector(w);
  write_vector(kf.bg);
  write_vector(kf.ba);
  // Write row-major to match NumPy's default flatten order.
  for (Eigen::Index i = 0; i < kf.P.rows(); ++i) {
    write_vector(kf.P.row(i));
  }
  for (const char * name : {"wheel", "lidar", "zupt", "zaru", "gravity", "mag"}) {
    const auto it = kf.nis.find(name);
    std::cout << ' ' << (it == kf.nis.end() ? -1. : it->second);
  }
  std::cout << ' ' << est.d455_residual().value_or(-1.)
            << ' ' << (est.flip ? est.flip->confirmed_at.value_or(-1.) : -1.) << std::endl;
}

Mat3 matrix(std::istream & input)
{
  Mat3 value;
  for (Eigen::Index i = 0; i < 3; ++i) {
    value.row(i) = vector(input).transpose();
  }
  return value;
}
}  // namespace

int main()
try {
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);
  std::cout << std::setprecision(17);
  std::string axis;
  double radius;
  int wheel_count;
  EstimatorConfig cfg;
  bool has_mag, has_d455;
  if (!(std::cin >> axis >> radius >> has_mag >> has_d455 >> wheel_count)) {
    throw std::runtime_error("missing configuration");
  }
  const Vec3 imu_rpy = vector(std::cin);
  const Vec3 imu_position = vector(std::cin);
  std::optional<MagCalibration> mag;
  std::optional<D455Calibration> d455;
  if (has_mag) {
    mag.emplace();
    std::cin >> std::quoted(mag->frame_id) >> mag->field;
    mag->offset = vector(std::cin);
    mag->correction = matrix(std::cin);
  }
  if (has_d455) {
    d455.emplace();
    std::cin >> std::quoted(d455->frame_id) >> std::quoted(d455->mpu_frame_id);
    d455->bias = vector(std::cin);
    d455->sigma = vector(std::cin);
    d455->rotation = matrix(std::cin);
  }
  std::map<std::string, Wheel> wheels;
  for (int i = 0; i < wheel_count; ++i) {
    std::string name;
    Wheel w{};
    std::cin >> name >> w.x >> w.y >> w.offset;
    wheels.emplace(name, w);
  }
  Estimator est(cfg, std::move(wheels), radius, axis, imu_rpy, imu_position, mag, d455);
  char type;
  while (std::cin >> type) {
    switch (type) {
      case 'i':
      case 'j': {
        double stamp;
        std::string frame;
        std::cin >> stamp >> std::quoted(frame);
        const Vec3 gyro = vector(std::cin);
        const Vec3 accel = vector(std::cin);
        std::optional<double> source;
        if (type == 'j') {
          double value;
          std::cin >> value;
          source = value;
        }
        est.add_imu(stamp, gyro, accel, frame, source);
        break;
      }
      case 'm': {
        double stamp;
        std::string frame;
        std::cin >> stamp >> std::quoted(frame);
        est.add_mag(stamp, vector(std::cin), frame);
        break;
      }
      case 'd': {
        double stamp;
        std::string frame;
        std::cin >> stamp >> std::quoted(frame);
        est.add_d455_gyro(stamp, vector(std::cin), frame);
        break;
      }
      case 'w': {
        double stamp;
        std::size_t count;
        std::cin >> stamp >> count;
        std::vector<WheelMeasurement> measurements(count);
        for (auto & m : measurements) {
          std::cin >> m.name >> m.steer >> m.steer_rate >> m.rate >> m.weight;
        }
        est.add_wheels(stamp, measurements);
        break;
      }
      case 's': {
        Scan scan{};
        std::size_t count;
        std::cin >> scan.t >> scan.sweep_s >> scan.angle_min >> scan.angle_increment
                 >> scan.range_min >> scan.range_max >> scan.mount_xy.x() >> scan.mount_xy.y()
                 >> scan.mount_yaw >> count;
        auto ranges = std::make_shared<std::vector<float>>();
        ranges->reserve(count);
        for (std::size_t i = 0; i < count; ++i) {
          std::string range;
          std::cin >> range;
          ranges->push_back(static_cast<float>(std::stod(range)));
        }
        scan.ranges = std::move(ranges);
        est.add_scan(std::move(scan));
        break;
      }
      case 'r':
        est.reset();
        break;
      default:
        throw std::runtime_error("unknown event");
    }
    if (!std::cin) {
      throw std::runtime_error("incomplete event");
    }
    snapshot(est);
  }
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 1;
}
