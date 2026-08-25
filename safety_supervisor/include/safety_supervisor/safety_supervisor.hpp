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

#ifndef SAFETY_SUPERVISOR__SAFETY_SUPERVISOR_HPP_
#define SAFETY_SUPERVISOR__SAFETY_SUPERVISOR_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"

#include "safety_supervisor/safety_logic.hpp"

namespace safety_supervisor
{

class SafetySupervisor : public rclcpp::Node
{
public:
  explicit SafetySupervisor(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr message);
  void command_callback(const geometry_msgs::msg::Twist::SharedPtr message);
  void watchdog_callback();
  void enable_callback(
    const std_srvs::srv::SetBool::Request::SharedPtr request,
    std_srvs::srv::SetBool::Response::SharedPtr response);
  rcl_interfaces::msg::SetParametersResult parameters_callback(
    const std::vector<rclcpp::Parameter> & parameters);

  void publish_stop(SafetyState state);
  void publish_status(SafetyState state);
  bool scan_is_fresh(const rclcpp::Time & now) const;

  mutable std::mutex mutex_;
  SafetyLogic safety_logic_;
  ScanResult latest_scan_;
  rclcpp::Time last_scan_time_;
  double scan_timeout_;
  bool enabled_;
  bool scan_received_{false};
  bool timeout_stop_published_{false};
  std::optional<SafetyState> last_published_state_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr safe_command_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
};

}  // namespace safety_supervisor

#endif  // SAFETY_SUPERVISOR__SAFETY_SUPERVISOR_HPP_
