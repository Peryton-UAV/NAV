# Peryton Nav

GPS-denied autonomy for PX4 drones, by Peryton Technologies. Two parts:

- **Peryton Nav** (`ros2_ws/`): runs on the drone's companion computer. Feeds SLAM/VIO into PX4,
  monitors localization health, plans and flies paths on the SLAM map.
- **Peryton GCS** (`gcs/`): QGroundControl, unchanged, plus a **SLAM** view in QGC's view menu
  (next to Fly / Plan / Analyze) and a SLAM health indicator in the toolbar.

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
| 1 | VIO bridge, origin, health monitor, safety supervisor, fake VIO, SITL test, CI | written, core tested |
| 2 | Peryton GCS: SLAM view in QGC, toolbar indicator, link to drone | written, link tested |
| 3 | Go-to with obstacle avoidance (A*), map-frame missions, no-go zones | written, planner tested |
| 4 | Saved sites + relocalize, return via explored path | written; relocalize needs SLAM backend adapter |
| 5 | Real SLAM backend integration + hardware tuning | needs hardware choice |

## Peryton GCS: the SLAM view

Open QGC's view menu (the Q logo) → **SLAM**. Everything else is stock QGC.

- **Map**: live SLAM occupancy map, drone position and heading, explored trail, planned path.
- **Tool strip** (left, same as the Fly view): Go To, Waypoint, No-Go, Reloc, Center, Fit.
- **Go To**: click the map, set altitude, Fly There. The drone plans around obstacles and no-go zones.
- **Mission**: add waypoints on the map, edit altitude / hold time, Send to Drone, Start Mission.
- **No-Go**: draw polygons (all heights or an altitude band), send to drone. The planner never enters them.
- **Maps**: save the current site (map + zones + mission), load it later, relocalize.
- **Safe actions** (bottom): Pause/Resume, Hold, Return via Explored Path, RTL, Land. Hold/RTL/Land go
  over MAVLink, so they work even if the SLAM link drops.
- **Link**: drone address and port (default 14600).
- **Toolbar**: SLAM indicator (Good / Weak / Lost / Off) visible in every view.

Build: `gcs/build.sh deps` once, then `gcs/build.sh`. CI builds a Linux AppImage on every push.
Protocol: [docs/protocol.md](docs/protocol.md).

## Layout

```
gcs/custom/                     QGC custom plugin: SLAM view (QML), SlamLink (C++), view-menu override
gcs/tests/                      C++ SlamLink tests, cross-checked against the drone's protocol code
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
