#include "imu_calibration.hpp"

#include <Eigen/Eigenvalues>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>

namespace rover_estimation
{
namespace
{
std::filesystem::path calibration_path(const char * filename)
{
  const std::filesystem::path directory(calibration_dir);
  const char * home = std::getenv("HOME");
  if (!home || !*home) {
    home = std::getenv("USERPROFILE");
  }
  if (!home || !*home) {
    throw std::runtime_error("home directory unavailable");
  }
  return std::filesystem::path(home) / directory.lexically_relative("~") / filename;
}

std::string frame_id(const YAML::Node & data, const char * key)
{
  const auto node = data[key];
  if (!node.IsScalar() || node.Scalar().find_first_not_of(" \t\r\n") == std::string::npos) {
    throw std::invalid_argument(std::string("missing ") + key);
  }
  // yaml-cpp exposes plain and quoted scalars as strings. A plain boolean
  // or number is not a frame ID in the Python schema.
  double number;
  bool boolean;
  if (node.Tag() == "?" &&
    (YAML::convert<double>::decode(node, number) || YAML::convert<bool>::decode(node, boolean)))
  {
    throw std::invalid_argument(std::string("invalid ") + key);
  }
  return node.Scalar();
}

Vec3 vector(const YAML::Node & node, const char * key)
{
  if (!node.IsSequence() || node.size() != 3) {
    throw std::invalid_argument(std::string("invalid ") + key);
  }
  const Vec3 value(node[0].as<double>(), node[1].as<double>(), node[2].as<double>());
  if (!value.allFinite()) {
    throw std::invalid_argument(std::string("invalid ") + key);
  }
  return value;
}

Mat3 matrix(const YAML::Node & node, const char * key)
{
  if (!node.IsSequence() || node.size() != 3) {
    throw std::invalid_argument(std::string("invalid ") + key);
  }
  Mat3 value;
  for (std::size_t i = 0; i < 3; ++i) {
    value.row(i) = vector(node[i], key).transpose();
  }
  return value;
}

// Match NumPy's element-wise allclose, including its absolute tolerance at zero.
bool close(const Mat3 & a, const Mat3 & b, double atol)
{
  return ((a - b).array().abs() <= atol + 1e-5 * b.array().abs()).all();
}

template<typename Calibration, typename Parse>
CalibrationLoad<Calibration> load(const char * filename, Parse parse)
{
  try {
    const auto path = calibration_path(filename);
    if (!std::filesystem::exists(path)) {
      return {std::nullopt, "missing"};
    }
    const auto data = YAML::LoadFile(path.string());
    const std::string sensor = std::filesystem::path(filename).stem().string();
    if (!data.IsMap() || data["version"].as<double>(0.) != 1. ||
      data["sensor"].as<std::string>("") != sensor)
    {
      throw std::invalid_argument("expected version 1 " + sensor + " calibration");
    }
    return {parse(data, frame_id(data, "frame_id")), "loaded"};
  } catch (const std::exception & error) {
    return {std::nullopt, std::string("invalid: ") + error.what()};
  }
}
}  // namespace

CalibrationLoad<MagCalibration> load_mag_calibration()
{
  return load<MagCalibration>(mag_file, [](const YAML::Node & data, const std::string & frame) {
    const Mat3 correction = matrix(data["soft_iron"], "soft_iron");
    if (!close(correction, correction.transpose(), 1e-8)) {
      throw std::invalid_argument("soft_iron must be symmetric");
    }
    const Eigen::SelfAdjointEigenSolver<Mat3> spectrum(correction, Eigen::EigenvaluesOnly);
    const auto field = data["field_uT"].as<double>();
    if (spectrum.info() != Eigen::Success || spectrum.eigenvalues()[0] < 0.1 ||
      spectrum.eigenvalues()[2] > 10. || !(10. <= field && field <= 100.))
    {
      throw std::invalid_argument("implausible magnetic calibration");
    }
    return MagCalibration{frame, vector(data["offset_uT"], "offset_uT"), correction, field};
  });
}

CalibrationLoad<D455Calibration> load_d455_calibration()
{
  return load<D455Calibration>(d455_file, [](const YAML::Node & data, const std::string & frame) {
    const Vec3 bias = vector(data["bias_rad_s"], "bias_rad_s");
    const Vec3 sigma = vector(data["sample_sigma_rad_s"], "sample_sigma_rad_s");
    const Mat3 rotation = matrix(data["mpu_from_d455"], "mpu_from_d455");
    if (sigma.minCoeff() <= 0. || sigma.maxCoeff() > 0.05 || bias.norm() > 0.2) {
      throw std::invalid_argument("implausible gyro bias or noise");
    }
    if (!close(rotation * rotation.transpose(), Mat3::Identity(), 1e-5) ||
      rotation.determinant() < 0.)
    {
      throw std::invalid_argument("mpu_from_d455 must be a proper rotation");
    }
    return D455Calibration{frame, frame_id(data, "mpu_frame_id"), bias, sigma, rotation};
  });
}
}  // namespace rover_estimation
