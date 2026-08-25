// Copyright 2026 Elijah Potter
// Licensed under the Apache License, Version 2.0

#ifndef SAFETY_SUPERVISOR__SAFETY_LOGIC_HPP_
#define SAFETY_SUPERVISOR__SAFETY_LOGIC_HPP_

#include <limits>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace safety_supervisor
{

enum class SafetyState
{
  CLEAR,
  WARNING,
  STOPPED,
  SENSOR_INVALID,
  SENSOR_TIMEOUT,
  DISABLED
};

struct SafetyConfig
{
  double stop_distance{0.5};
  double warning_distance{1.0};
  double field_of_view{1.0472};
};

struct ScanResult
{
  bool valid{false};
  double minimum_distance{std::numeric_limits<double>::infinity()};
};

class SafetyLogic
{
public:
  explicit SafetyLogic(SafetyConfig config = {});

  void set_config(const SafetyConfig & config);
  const SafetyConfig & config() const;

  ScanResult analyze_scan(const sensor_msgs::msg::LaserScan & scan) const;
  SafetyState classify(const ScanResult & scan_result) const;
  geometry_msgs::msg::Twist filter_command(
    const geometry_msgs::msg::Twist & requested,
    SafetyState state) const;

  static std::string state_to_string(SafetyState state);

private:
  SafetyConfig config_;
};

}  // namespace safety_supervisor

#endif  // SAFETY_SUPERVISOR__SAFETY_LOGIC_HPP_
