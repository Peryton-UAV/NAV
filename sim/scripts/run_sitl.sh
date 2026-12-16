#!/usr/bin/env bash
# Runs PX4 SITL (Gazebo, headless) + uXRCE-DDS agent + ground-truth bridge + Peryton nav with fake VIO.
#
# Prereqs (see docs/setup.md): PX4-Autopilot built once with `make px4_sitl`, ROS 2 Jazzy,
# ros-jazzy-ros-gz-bridge, MicroXRCEAgent, and this workspace built with colcon.
#
# Usage: sim/scripts/run_sitl.sh [--gui]
set -euo pipefail

REPO="$(cd "$(dirname "$0")/../.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
HEADLESS=1; [[ "${1:-}" == "--gui" ]] && HEADLESS=""
LOG_DIR="${LOG_DIR:-$REPO/sim/logs/$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$LOG_DIR"

source /opt/ros/jazzy/setup.bash
source "$REPO/ros2_ws/install/setup.bash"
export GZ_SIM_RESOURCE_PATH="$REPO/sim/models:$PX4_DIR/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"

pids=()
cleanup() { echo "Stopping..."; for p in "${pids[@]}"; do kill "$p" 2>/dev/null || true; done; pkill -f px4_sitl_default/bin/px4 || true; }
trap cleanup EXIT INT TERM

echo "[1/5] MicroXRCEAgent"
MicroXRCEAgent udp4 -p 8888 >"$LOG_DIR/xrce.log" 2>&1 & pids+=($!)

echo "[2/5] PX4 SITL (x500_peryton, airframe 4001)"
( cd "$PX4_DIR" && HEADLESS=$HEADLESS PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500_peryton \
    ./build/px4_sitl_default/bin/px4 >"$LOG_DIR/px4.log" 2>&1 ) & pids+=($!)

echo "      waiting for PX4..."
for _ in $(seq 60); do grep -q "Startup script returned successfully" "$LOG_DIR/px4.log" 2>/dev/null && break; sleep 1; done

echo "[3/5] GPS-denied parameters"
while read -r name value; do
  [[ -z "$name" || "$name" == \#* ]] && continue
  "$PX4_DIR/build/px4_sitl_default/bin/px4-param" set "$name" "$value" >/dev/null 2>&1 || echo "      (skipped $name)"
done < "$REPO/sim/px4_gps_denied.params"

echo "[4/5] Ground-truth bridge (gz -> ROS 2)"
ros2 run ros_gz_bridge parameter_bridge \
  /model/x500_peryton_0/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry >"$LOG_DIR/bridge.log" 2>&1 & pids+=($!)

echo "[5/5] Peryton nav (sim:=true)"
ros2 launch peryton_nav nav.launch.py sim:=true truth_topic:=/model/x500_peryton_0/odometry 2>&1 | tee "$LOG_DIR/nav.log"
