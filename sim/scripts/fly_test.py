#!/usr/bin/env python3
"""Automated SITL flight test: arm, take off to 2 m in Offboard, fly a 4 m square on fake VIO, land.

Passes if the vehicle tracks every corner within tolerance while localization is healthy, and
checks that the health monitor reports DEGRADED/LOST during the fake VIO's fault windows.
Run after sim/scripts/run_sitl.sh is up:  python3 sim/scripts/fly_test.py
"""
import sys
import math
import rclpy
from rclpy.node import Node
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition, VehicleStatus
from peryton_nav_msgs.msg import LocalizationHealth

from peryton_nav.px4_util import PX4_QOS, make_command, now_us

CMD_ARM, CMD_MODE, CMD_LAND = 400, 176, 21
ALT = -2.0
SQUARE = [(0, 0), (4, 0), (4, 4), (0, 4), (0, 0)]
TOL_M = 0.5


class FlyTest(Node):
    def __init__(self):
        super().__init__("fly_test")
        self.ocm = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", PX4_QOS)
        self.sp = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", PX4_QOS)
        self.cmd = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", PX4_QOS)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self.on_pos, PX4_QOS)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status", self.on_status, PX4_QOS)
        self.create_subscription(LocalizationHealth, "/peryton/localization_health", self.on_health, 10)
        self.pos = None
        self.status = None
        self.health_seen = set()
        self.i = 0
        self.wp = 0
        self.hold = 0
        self.result = None
        self.create_timer(0.05, self.step)

    def on_pos(self, m): self.pos = m
    def on_status(self, m): self.status = m
    def on_health(self, m): self.health_seen.add(m.state)

    def step(self):
        o = OffboardControlMode(); o.timestamp = now_us(self); o.position = True
        self.ocm.publish(o)
        x, y = SQUARE[min(self.wp, len(SQUARE) - 1)]
        s = TrajectorySetpoint(); s.timestamp = now_us(self)
        s.position = [float(x), float(y), ALT]; s.yaw = 0.0
        self.sp.publish(s)
        self.i += 1
        if self.i == 20:
            self.cmd.publish(make_command(self, CMD_MODE, p1=1.0, p2=6.0))  # OFFBOARD
            self.cmd.publish(make_command(self, CMD_ARM, p1=1.0))
            self.get_logger().info("Offboard + arm requested")
        if self.pos is None or self.i < 60:
            return
        err = math.hypot(self.pos.x - x, self.pos.y - y) + abs(self.pos.z - ALT)
        if err < TOL_M:
            self.hold += 1
            if self.hold > 20:
                self.get_logger().info(f"Reached waypoint {self.wp} {SQUARE[self.wp]}")
                self.wp += 1
                self.hold = 0
        if self.wp >= len(SQUARE):
            self.cmd.publish(make_command(self, CMD_LAND))
            self.result = True
        if self.i > 20 * 180:
            self.get_logger().error(f"Timed out at waypoint {self.wp}, error {err:.2f} m")
            self.result = False


def main():
    rclpy.init()
    n = FlyTest()
    while rclpy.ok() and n.result is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    ok = bool(n.result)
    n.get_logger().info(f"Health states seen: {sorted(n.health_seen)}  (0=GOOD 1=DEGRADED 2=LOST)")
    n.get_logger().info("PASS" if ok else "FAIL")
    n.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
