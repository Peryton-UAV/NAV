# Peryton Nav

GPS-denied autonomy layer for PX4 drones, by Peryton Technologies.

PX4 keeps doing what it does best: stabilisation, control and failsafes. Peryton Nav runs on the
companion computer (ROS 2 Jazzy). It turns SLAM/VIO into a position PX4 can fly on, watches
localization health, and (in later phases) adds map-based navigation and a Peryton build of
QGroundControl.

```
 Cameras / IMU / LiDAR ─► SLAM / VIO ─► /vio/odometry (nav_msgs/Odometry, ENU/FLU)
                                            │
            ┌───────────────────────────────┼──────────────────────────┐
            ▼                               ▼                          ▼
      vio_bridge                     health_monitor              (Phase 3: planner,
  ENU/FLU → NED/FRD, covariance    GOOD / DEGRADED / LOST         missions, maps)
            │                               │
            ▼                               ▼
 /fmu/in/vehicle_visual_odometry     safety_supervisor ─► land / hold in autonomous flight
            │                                             (never overrides a pilot)
            ▼
   PX4 EKF2 (uXRCE-DDS)  ◄── origin_setter: fake GPS origin so QGC shows the drone on the map
```

## Status

| Phase | Scope | State |
|---|---|---|
| 1 | VIO bridge, origin, health monitor, safety supervisor, fake VIO, SITL test, CI | **in progress** |
| 2 | Peryton GCS (custom QGC build): health indicator, safe actions, live map layer | planned |
| 3 | Click-to-go with obstacle avoidance, map-frame missions, no-go zones | planned |
| 4 | Saved maps + relocalize, return via explored path, hardware tuning | planned |

## Layout

```
ros2_ws/src/peryton_nav/        nodes (Python, rclpy) + ROS-free core in peryton_nav/core
ros2_ws/src/peryton_nav_msgs/   LocalizationHealth.msg
sim/                            Gazebo model, PX4 GPS-denied params, SITL scripts, automated flight test
nav.repos                       external sources (px4_msgs: must match your PX4 firmware)
docs/                           setup and architecture notes
```

## Quick start (simulation)

See [docs/setup.md](docs/setup.md), then:

```bash
vcs import ros2_ws/src < nav.repos
cd ros2_ws && colcon build && cd ..
sim/scripts/run_sitl.sh            # PX4 SITL + Gazebo (headless) + nav stack with fake VIO
python3 sim/scripts/fly_test.py    # in another terminal: arm, fly a 4 m square, land
```

## Using it with a real SLAM/VIO

Point `vio_bridge.odom_topic` and `health_monitor.odom_topic` in `config/nav.yaml` at your
VIO's `nav_msgs/Odometry` output (OpenVINS, Isaac ROS cuVSLAM, VINS-Fusion, FAST-LIO, ...).
If it publishes a tracked-feature count, remap it to `/vio/tracked_features` (`std_msgs/Int32`).
Load `sim/px4_gps_denied.params` on the flight controller and set `EKF2_EV_DELAY` and the
camera position (`EKF2_EV_POS_X/Y/Z`) for your airframe.

## Safety

The safety supervisor only acts when the vehicle is armed **and** in an autonomous mode.
In Manual / Stabilized / Altitude / Position / Acro it only warns: keep an RC transmitter bound
and a pilot ready for every flight.
