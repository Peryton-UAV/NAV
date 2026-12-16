# Development setup

Target: Ubuntu 24.04, ROS 2 Jazzy, PX4 v1.15 (match `nav.repos`), Gazebo Harmonic.
Works on a laptop, a cloud VM, or a GitHub Actions runner. Camera simulation for real VIO needs a GPU;
the fake VIO does not.

## 1. ROS 2 Jazzy

Follow https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html, then:

```bash
sudo apt install ros-jazzy-ros-base ros-jazzy-ros-gz-bridge python3-colcon-common-extensions python3-vcstool
```

## 2. PX4 SITL

```bash
git clone --recursive -b release/1.15 https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot
bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh        # installs Gazebo Harmonic and toolchain
cd ~/PX4-Autopilot && make px4_sitl                # build once
```

## 3. Micro XRCE-DDS Agent

```bash
git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent && mkdir build && cd build && cmake .. && make && sudo make install && sudo ldconfig
```

## 4. This workspace

```bash
cd nav
vcs import ros2_ws/src < nav.repos
cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build
```

## 5. Run

```bash
sim/scripts/run_sitl.sh          # add --gui to watch in Gazebo
python3 sim/scripts/fly_test.py  # separate terminal, after sourcing ros2_ws/install/setup.bash
```

Connect QGroundControl to UDP 14550 to watch the vehicle; it shows on the map at the origin
set in `config/nav.yaml`.

Logs for each run go to `sim/logs/<timestamp>/`.
