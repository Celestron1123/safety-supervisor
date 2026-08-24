# ROS 2 Safety Supervisor

A fail-safe ROS 2 velocity filter for a mobile robot. The node uses a forward-facing
`sensor_msgs/LaserScan` sector to prevent forward motion when an obstacle is too close.
It also stops on missing or invalid sensor data.

This project is intentionally small, but demonstrates ROS 2 publishers, subscribers,
QoS selection, parameters, a service, launch files, YAML configuration, C++ unit tests,
and continuous integration.

## Architecture

```text
                         +-----------------------+
scan ------------------->|                       |----> cmd_vel_safe
cmd_vel_requested ------>|   safety_supervisor   |
set_enabled service ---->|                       |----> safety_status
                         +-----------------------+
```

The safety behavior is fail-safe:

| Condition | Status | Output behavior |
|---|---|---|
| Obstacle farther than warning distance | `CLEAR` | Pass command through |
| Obstacle inside warning distance | `WARNING` | Pass command through |
| Obstacle at or inside stop distance | `STOPPED` | Block forward motion; permit retreat |
| No valid measurement in the forward sector | `SENSOR_INVALID` | Publish zero velocity |
| Laser scan is missing or stale | `SENSOR_TIMEOUT` | Publish zero velocity |
| Supervisor is disabled | `DISABLED` | Publish zero velocity |

> This is an educational project, not a certified functional-safety system.

## ROS interface

### Topics

| Direction | Topic | Type | Purpose |
|---|---|---|---|
| Subscribe | `scan` | `sensor_msgs/msg/LaserScan` | Range measurements |
| Subscribe | `cmd_vel_requested` | `geometry_msgs/msg/Twist` | Requested robot velocity |
| Publish | `cmd_vel_safe` | `geometry_msgs/msg/Twist` | Filtered velocity command |
| Publish | `safety_status` | `std_msgs/msg/String` | Current safety state |

All topic names are relative, so they can be namespaced or remapped at launch time.
The scan subscription uses the ROS sensor-data QoS profile.

### Service

`set_enabled` uses `std_srvs/srv/SetBool`. Disabling the node commands a stop; it does
not bypass safety filtering.

### Parameters

| Name | Default | Meaning |
|---|---:|---|
| `stop_distance` | `0.5` m | Forward distance that blocks motion |
| `warning_distance` | `1.0` m | Forward distance that raises a warning |
| `field_of_view` | `1.0472` rad | Width of the scan sector centered at zero |
| `scan_timeout` | `0.5` s | Maximum acceptable scan age |
| `enabled` | `true` | Whether the supervisor accepts commands |

Parameters can be changed at runtime and are rejected unless
`0 < stop_distance < warning_distance`, `0 < field_of_view <= 2*pi`, and
`scan_timeout > 0`.

## Prerequisites

- Ubuntu 24.04 (native or WSL 2)
- ROS 2 Jazzy Desktop
- `ros-dev-tools`

## Build

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths . --ignore-src --rosdistro jazzy -y
colcon build --symlink-install
source install/setup.bash
```

If you open a new terminal, source both ROS 2 and this workspace again before running
the package.

## Run

Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch safety_supervisor safety_supervisor.launch.py
```

Terminal 2, from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
python3 demo/scan_scenario_publisher.py
```

Terminal 3:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /safety_status
```

The demo cycles through clear, warning, and stopped obstacle distances every four
seconds. Inspect the filtered velocity with:

```bash
ros2 topic echo /cmd_vel_safe
```

Disable or re-enable the supervisor with:

```bash
ros2 service call /set_enabled std_srvs/srv/SetBool "{data: false}"
ros2 service call /set_enabled std_srvs/srv/SetBool "{data: true}"
```

Change a distance at runtime with:

```bash
ros2 param set /safety_supervisor stop_distance 0.6
```

## Test

```bash
source /opt/ros/jazzy/setup.bash
colcon test --packages-select safety_supervisor --event-handlers console_direct+
colcon test-result --verbose
```

The unit tests exercise state boundaries, invalid laser readings, the configured field
of view, forward-command blocking, retreat behavior, and fail-safe sensor handling.
GitHub Actions repeats the build and test process on ROS 2 Jazzy.

## Repository layout

```text
.
├── .github/workflows/build-and-test.yml
├── demo/scan_scenario_publisher.py
└── safety_supervisor/
    ├── config/safety.yaml
    ├── include/safety_supervisor/
    ├── launch/safety_supervisor.launch.py
    ├── src/
    ├── test/test_safety_logic.cpp
    ├── CMakeLists.txt
    └── package.xml
```

## Design notes and limitations

- Decision logic is separated from the ROS node so it can be unit-tested without an
  executor or live topics.
- Invalid, infinite, and out-of-range measurements are excluded. If none remain in the
  forward sector, the node stops rather than assuming the path is clear.
- A front obstacle blocks the complete requested command when forward velocity is
  positive. Reverse commands remain available so the robot can retreat.
- This first version considers only a front laser sector and does not account for the
  robot footprint, braking distance, acceleration, or rear obstacles.

Potential extensions include speed-dependent stopping distance, footprint-aware scan
filtering, diagnostics messages, rosbag regression tests, and a Gazebo demonstration.
