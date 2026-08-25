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
//
// Sits between a robot's command velocity topic and the
// robot's actual command velocity topic, filtering out
// unsafe commands based on laser scan data.

#include "safety_supervisor/safety_supervisor.hpp"

#include <functional>
#include <stdexcept>
#include <string>
#include <utility>

namespace safety_supervisor
{

using namespace std::chrono_literals;
using std::placeholders::_1;
using std::placeholders::_2;

// Constructor, initializes SafetySupervisor node with parameters and subscriptions
SafetySupervisor::SafetySupervisor(const rclcpp::NodeOptions & options)
: Node("safety_supervisor", options),
  last_scan_time_(0, 0, get_clock()->get_clock_type())
{
  // Declare and get parameters
  SafetyConfig config;
  config.stop_distance = declare_parameter<double>("stop_distance", 0.5);
  config.warning_distance = declare_parameter<double>("warning_distance", 1.0);
  config.field_of_view = declare_parameter<double>("field_of_view", 1.0472);
  scan_timeout_ = declare_parameter<double>("scan_timeout", 0.5);
  enabled_ = declare_parameter<bool>("enabled", true);

  // Validate parameters
  if (config.stop_distance <= 0.0 || config.warning_distance <= config.stop_distance ||
    config.field_of_view <= 0.0 || config.field_of_view > 6.283185307179586 ||
    scan_timeout_ <= 0.0)
  {
    throw std::invalid_argument("Invalid safety supervisor parameter values");
  }
  safety_logic_.set_config(config);

  // Set up subscriptions, publishers, and services
  const auto sensor_qos = rclcpp::SensorDataQoS();
  scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "scan", sensor_qos, std::bind(&SafetySupervisor::scan_callback, this, _1));
  command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel_requested", 10, std::bind(&SafetySupervisor::command_callback, this, _1));
  safe_command_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_safe", 10);
  status_publisher_ = create_publisher<std_msgs::msg::String>(
    "safety_status", rclcpp::QoS(1).transient_local());
  enable_service_ = create_service<std_srvs::srv::SetBool>(
    "set_enabled", std::bind(&SafetySupervisor::enable_callback, this, _1, _2));
  watchdog_timer_ = create_wall_timer(50ms, std::bind(&SafetySupervisor::watchdog_callback, this));
  parameter_callback_handle_ = add_on_set_parameters_callback(
    std::bind(&SafetySupervisor::parameters_callback, this, _1));

  publish_status(enabled_ ? SafetyState::SENSOR_TIMEOUT : SafetyState::DISABLED);
  RCLCPP_INFO(get_logger(), "Safety supervisor started");
}

// Runs whenever a laser scan arrives
void SafetySupervisor::scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr message)
{
  // Lock mutex to ensure thread safety
  std::lock_guard<std::mutex> lock(mutex_);
  // Pass the scan to the safety logic for analysis and update the latest scan and timestamp
  latest_scan_ = safety_logic_.analyze_scan(*message);
  last_scan_time_ = now();
  scan_received_ = true;
  timeout_stop_published_ = false;
  // Publish the current safety status based on the latest scan
  publish_status(enabled_ ? safety_logic_.classify(latest_scan_) : SafetyState::DISABLED);
}

// Runs whenever a command velocity message arrives
void SafetySupervisor::command_callback(const geometry_msgs::msg::Twist::SharedPtr message)
{
  // Lock mutex to ensure thread safety
  std::lock_guard<std::mutex> lock(mutex_);
  // Determine the current safety state based on whether the supervisor is
  // enabled and if the scan is fresh.
  SafetyState state = SafetyState::DISABLED;
  if (enabled_) {
    state = scan_is_fresh(now()) ? safety_logic_.classify(latest_scan_) :
      SafetyState::SENSOR_TIMEOUT;
  }

  // Filter the requested command based on the current safety state and publish it
  safe_command_publisher_->publish(safety_logic_.filter_command(*message, state));
  publish_status(state);
}

// Runs periodically to check if the latest scan is still fresh
void SafetySupervisor::watchdog_callback()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (enabled_ && !scan_is_fresh(now()) && !timeout_stop_published_) {
    publish_stop(SafetyState::SENSOR_TIMEOUT);
    timeout_stop_published_ = true;
  }
}

// Service callback to enable or disable the safety supervisor
void SafetySupervisor::enable_callback(
  const std_srvs::srv::SetBool::Request::SharedPtr request,
  std_srvs::srv::SetBool::Response::SharedPtr response)
{
  const auto result = set_parameter(rclcpp::Parameter("enabled", request->data));
  response->success = result.successful;
  response->message = result.successful ?
    (request->data ? "Safety supervisor enabled" : "Safety supervisor disabled") :
    result.reason;
}

// Callback for parameter changes, validates and applies new parameters
rcl_interfaces::msg::SetParametersResult SafetySupervisor::parameters_callback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::mutex> lock(mutex_);
  SafetyConfig candidate = safety_logic_.config();
  double candidate_timeout = scan_timeout_;
  bool candidate_enabled = enabled_;

  for (const auto & parameter : parameters) {
    if (parameter.get_name() == "stop_distance") {
      candidate.stop_distance = parameter.as_double();
    } else if (parameter.get_name() == "warning_distance") {
      candidate.warning_distance = parameter.as_double();
    } else if (parameter.get_name() == "field_of_view") {
      candidate.field_of_view = parameter.as_double();
    } else if (parameter.get_name() == "scan_timeout") {
      candidate_timeout = parameter.as_double();
    } else if (parameter.get_name() == "enabled") {
      candidate_enabled = parameter.as_bool();
    }
  }

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = candidate.stop_distance > 0.0 &&
    candidate.warning_distance > candidate.stop_distance &&
    candidate.field_of_view > 0.0 && candidate.field_of_view <= 6.283185307179586 &&
    candidate_timeout > 0.0;
  if (!result.successful) {
    result.reason = "Require 0 < stop_distance < warning_distance, 0 < field_of_view <= 2*pi, "
      "and scan_timeout > 0";
    return result;
  }

  safety_logic_.set_config(candidate);
  scan_timeout_ = candidate_timeout;
  const bool enabled_changed = enabled_ != candidate_enabled;
  enabled_ = candidate_enabled;
  if (enabled_changed) {
    timeout_stop_published_ = false;
    if (!enabled_) {
      publish_stop(SafetyState::DISABLED);
    } else {
      publish_status(scan_is_fresh(now()) ? safety_logic_.classify(latest_scan_) :
        SafetyState::SENSOR_TIMEOUT);
    }
  }
  result.reason = "Parameters updated";
  return result;
}

// Publishes a stop command and updates the safety status
void SafetySupervisor::publish_stop(SafetyState state)
{
  safe_command_publisher_->publish(geometry_msgs::msg::Twist{});
  publish_status(state);
}

// Publishes the current safety state if it has changed since the last publication
void SafetySupervisor::publish_status(SafetyState state)
{
  if (last_published_state_.has_value() && state == last_published_state_.value()) {
    return;
  }
  std_msgs::msg::String message;
  message.data = SafetyLogic::state_to_string(state);
  status_publisher_->publish(message);
  last_published_state_ = state;
  RCLCPP_INFO(get_logger(), "Safety state: %s", message.data.c_str());
}

// Checks if the latest scan is still fresh based on the current time and the scan timeout
bool SafetySupervisor::scan_is_fresh(const rclcpp::Time & current_time) const
{
  return scan_received_ && (current_time - last_scan_time_).seconds() <= scan_timeout_;
}

}  // namespace safety_supervisor
