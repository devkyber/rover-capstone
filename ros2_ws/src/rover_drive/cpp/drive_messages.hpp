#pragma once

#include "drive.hpp"

#include <nlohmann/json.hpp>

#include <charconv>
#include <string_view>

namespace rover_drive
{
inline std::pair<std::optional<double>, bool> cell_voltage(const std::string & data)
{
  using Json = nlohmann::json;
  constexpr double max_age_ms = 500.0;
  try {
    const auto message = Json::parse(data);
    if (!message.is_object() || message.value("status", Json{}) != "ok") {
      return {std::nullopt, false};
    }
    const auto age = message.value("age_ms", Json{});
    const bool fresh = !(age.is_number() && age.get<double>() > max_age_ms);
    const auto & voltage = message.at("battery").at("cell_v");
    if (voltage.is_number()) {
      return {voltage.get<double>(), fresh};
    }
    if (voltage.is_string()) {
      const auto & text = voltage.get_ref<const std::string &>();
      constexpr std::string_view whitespace = " \t\r\n\v\f";
      const auto first = text.find_first_not_of(whitespace);
      if (first != std::string::npos) {
        const auto * begin = text.data() + first + (text[first] == '+');
        const auto * end = text.data() + text.find_last_not_of(whitespace) + 1;
        double value{};
        const auto parsed = std::from_chars(begin, end, value);
        if (parsed.ec == std::errc{} && parsed.ptr == end) {
          return {value, fresh};
        }
      }
    }
  } catch (const Json::exception &) {
    // A broken Pico report resets only the pending debounce window.
  }
  return {std::nullopt, false};
}

inline nlohmann::json status_message(const DriveStatus & status)
{
  using Json = nlohmann::json;
  Json models = Json::object();
  for (const auto & [id, model] : status.models) {
    models[std::to_string(id)] = model;
  }
  Json limits = Json::object();
  for (size_t i = 0; i < wheel_names.size(); ++i) {
    const auto range = status.steer_limits_deg[i];
    limits[wheel_names[i]] = {range.low, range.high};
  }
  Json write = nullptr;
  if (status.wheel_write) {
    const auto & report = *status.wheel_write;
    write = {{"stamp_ns", report.stamp_ns}, {"source", source_name(report.source)},
      {"request_moving", report.request_moving}, {"moving", report.moving},
      {"steering_blocked", report.steering_blocked}};
  }
  Json result = {
    {"ready", status.ready}, {"error", status.error}, {"estop", status.estop},
    {"battery_critical", status.battery_critical}, {"source", source_name(status.source)},
    {"last_bus_error", status.last_bus_error}, {"wheel_write", std::move(write)},
    {"bus_failures", status.bus_failures}, {"cmd_age", status.cmd_age ? Json(*status.cmd_age) : Json(nullptr)},
    {"inverted", status.inverted}, {"flip_source", status.flip_source}, {"flip_state", status.flip_state},
    {"max_speed", status.max_speed}, {"wheel_radius", status.wheel_radius},
    {"steer_outward_only", status.steer_outward_only}, {"steer_limits_deg", std::move(limits)},
    {"steering_aligning", status.steering_aligning}, {"steering_blocked", status.steering_blocked},
    {"steering_limit", status.steering_limit}, {"track_m", status.track_m},
    {"wheelbase_m", status.wheelbase_m}, {"models", std::move(models)}};
  if (status.drive_encoders) {
    const auto & sample = *status.drive_encoders;
    auto & encoders = result["drive_encoders"];
    encoders = {{"start_ns", sample.start_ns}, {"end_ns", sample.end_ns},
      {"input_generation", sample.input_generation}};
    for (size_t i = 0; i < wheel_names.size(); ++i) {
      const auto & wheel = sample.wheels[i];
      encoders["wheels"][wheel_names[i]] = {{"id", wheel.id}, {"sign", wheel.sign}, {"raw", wheel.raw}};
    }
  }
  if (status.steer_deg) {
    auto & angles = result["steer_deg"];
    for (size_t i = 0; i < wheel_names.size(); ++i) {
      angles[wheel_names[i]] = (*status.steer_deg)[i];
    }
  }
  if (status.steer_command_deg) {
    auto & angles = result["steer_command_deg"];
    for (size_t i = 0; i < wheel_names.size(); ++i) {
      angles[wheel_names[i]] = (*status.steer_command_deg)[i];
    }
  }
  return result;
}
}  // namespace rover_drive
