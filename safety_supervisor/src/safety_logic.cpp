// Copyright 2026 Elijah Potter
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "safety_supervisor/safety_logic.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace safety_supervisor
{

// Constructor, initializes SafetyLogic object with the provided config
SafetyLogic::SafetyLogic(SafetyConfig config)
: config_(config)
{
}

// Setter for the safety configuration
void SafetyLogic::set_config(const SafetyConfig & config)
{
  config_ = config;
}

// Getter for the safety configuration
const SafetyConfig & SafetyLogic::config() const
{
  return config_;
}

// Analyze a laser scan and find closest valid object within fov
ScanResult SafetyLogic::analyze_scan(const sensor_msgs::msg::LaserScan & scan) const
{
  ScanResult result;
  const double half_field_of_view = config_.field_of_view / 2.0;

  // Iterate through all laser measurements
  for (std::size_t index = 0; index < scan.ranges.size(); ++index) {
    // Determine angle
    const double angle = scan.angle_min + static_cast<double>(index) * scan.angle_increment;
    // If the angle is outside the field of view, skip this measurement
    if (std::abs(angle) > half_field_of_view) {
      continue;
    }

    // Check if the range is valid and within the sensor's range limits
    const double range = scan.ranges[index];
    if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
      continue;
    }

    // Update the result with the minimum distance found
    result.valid = true;
    result.minimum_distance = std::min(result.minimum_distance, range);
  }

  return result;
}

// Convert distance into a safety state
SafetyState SafetyLogic::classify(const ScanResult & scan_result) const
{
  // If the scan result is invalid, return SENSOR_INVALID
  if (!scan_result.valid) {
    return SafetyState::SENSOR_INVALID;
  }
  // If an object is within the stop distance, return STOPPED
  if (scan_result.minimum_distance <= config_.stop_distance) {
    return SafetyState::STOPPED;
  }
  // If an object is within the warning distance, return WARNING
  if (scan_result.minimum_distance <= config_.warning_distance) {
    return SafetyState::WARNING;
  }
  // Otherwise, return CLEAR
  return SafetyState::CLEAR;
}

// Determines if a requested velocity is safe
geometry_msgs::msg::Twist SafetyLogic::filter_command(
  const geometry_msgs::msg::Twist & requested,
  SafetyState state) const
{
  // If state is invalid, timedout, or disabled, return a zeroed Twist message
  if (state == SafetyState::SENSOR_INVALID || state == SafetyState::SENSOR_TIMEOUT ||
    state == SafetyState::DISABLED)
  {
    return geometry_msgs::msg::Twist{};
  }

  // A front obstacle blocks forward motion but still permits the robot to back away.
  if (state == SafetyState::STOPPED && requested.linear.x > 0.0) {
    return geometry_msgs::msg::Twist{};
  }

  // return the requested command if it is safe to do so
  // Note: "warning" does not slow down the robot
  return requested;
}

// Convert a SafetyState enum to a string representation
std::string SafetyLogic::state_to_string(SafetyState state)
{
  switch (state) {
    case SafetyState::CLEAR:
      return "CLEAR";
    case SafetyState::WARNING:
      return "WARNING";
    case SafetyState::STOPPED:
      return "STOPPED";
    case SafetyState::SENSOR_INVALID:
      return "SENSOR_INVALID";
    case SafetyState::SENSOR_TIMEOUT:
      return "SENSOR_TIMEOUT";
    case SafetyState::DISABLED:
      return "DISABLED";
  }
  return "UNKNOWN";
}

}  // namespace safety_supervisor
