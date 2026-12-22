#pragma once

#include "estimator.hpp"

namespace rover_estimation
{
template<typename Calibration>
struct CalibrationLoad
{
  std::optional<Calibration> value;
  std::string status;
};

CalibrationLoad<MagCalibration> load_mag_calibration();
CalibrationLoad<D455Calibration> load_d455_calibration();
}  // namespace rover_estimation
