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

#include <cmath>
#include <limits>

#include "gtest/gtest.h"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "safety_supervisor/safety_logic.hpp"

namespace
{

sensor_msgs::msg::LaserScan make_scan(float distance)
{
  sensor_msgs::msg::LaserScan scan;
  scan.angle_min = -1.0F;
  scan.angle_max = 1.0F;
  scan.angle_increment = 0.5F;
  scan.range_min = 0.1F;
  scan.range_max = 10.0F;
  scan.ranges = {5.0F, 5.0F, distance, 5.0F, 5.0F};
  return scan;
}

TEST(SafetyLogic, ClassifiesClearWarningAndStoppedScans)
{
  safety_supervisor::SafetyLogic logic;

  EXPECT_EQ(
    logic.classify(logic.analyze_scan(make_scan(2.0F))),
    safety_supervisor::SafetyState::CLEAR);
  EXPECT_EQ(
    logic.classify(logic.analyze_scan(make_scan(0.75F))),
    safety_supervisor::SafetyState::WARNING);
  EXPECT_EQ(
    logic.classify(logic.analyze_scan(make_scan(0.5F))),
    safety_supervisor::SafetyState::STOPPED);
}

TEST(SafetyLogic, IgnoresInvalidAndOutOfFieldOfViewReadings)
{
  safety_supervisor::SafetyLogic logic;
  auto scan = make_scan(2.0F);
  scan.ranges = {
    0.2F,
    std::numeric_limits<float>::quiet_NaN(),
    2.0F,
    std::numeric_limits<float>::infinity(),
    0.2F};

  const auto result = logic.analyze_scan(scan);
  EXPECT_TRUE(result.valid);
  EXPECT_NEAR(result.minimum_distance, 2.0, 1e-6);
}

TEST(SafetyLogic, RejectsScanWithoutValidForwardMeasurements)
{
  safety_supervisor::SafetyLogic logic;
  auto scan = make_scan(std::numeric_limits<float>::quiet_NaN());
  scan.ranges.assign(scan.ranges.size(), std::numeric_limits<float>::infinity());

  EXPECT_EQ(
    logic.classify(logic.analyze_scan(scan)),
    safety_supervisor::SafetyState::SENSOR_INVALID);
}

TEST(SafetyLogic, BlocksForwardMotionButAllowsRetreat)
{
  safety_supervisor::SafetyLogic logic;
  geometry_msgs::msg::Twist forward;
  forward.linear.x = 1.0;
  forward.angular.z = 0.2;
  geometry_msgs::msg::Twist reverse;
  reverse.linear.x = -0.5;

  const auto blocked = logic.filter_command(forward, safety_supervisor::SafetyState::STOPPED);
  const auto retreat = logic.filter_command(reverse, safety_supervisor::SafetyState::STOPPED);

  EXPECT_DOUBLE_EQ(blocked.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(blocked.angular.z, 0.0);
  EXPECT_DOUBLE_EQ(retreat.linear.x, -0.5);
}

TEST(SafetyLogic, FailsSafeForSensorProblems)
{
  safety_supervisor::SafetyLogic logic;
  geometry_msgs::msg::Twist requested;
  requested.linear.x = 1.0;

  EXPECT_DOUBLE_EQ(
    logic.filter_command(requested, safety_supervisor::SafetyState::SENSOR_INVALID).linear.x,
    0.0);
  EXPECT_DOUBLE_EQ(
    logic.filter_command(requested, safety_supervisor::SafetyState::SENSOR_TIMEOUT).linear.x,
    0.0);
}

}  // namespace
