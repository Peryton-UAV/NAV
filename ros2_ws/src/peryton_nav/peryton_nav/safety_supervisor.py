"""Reacts to lost localization during autonomous flight.

Never overrides a pilot: if PX4 is in a manual/position mode, it only warns.
In autonomous modes, LOST for longer than `grace_s` triggers `lost_action`:
  - "hold": switch to AUTO.LOITER (PX4 falls back to optical flow / baro if available)
  - "land": land in place
  - "none": log only
"""
import rclpy
from rclpy.node import Node
from px4_msgs.msg import VehicleCommand, VehicleStatus
from peryton_nav_msgs.msg import LocalizationHealth

from peryton_nav.px4_util import (PX4_QOS, CMD_NAV_LAND, CMD_DO_SET_MODE, PX4_MAIN_AUTO,
                                  PX4_SUB_AUTO_LOITER, PILOT_NAV_STATES, make_command)


class SafetySupervisor(Node):
    def __init__(self):
        super().__init__("safety_supervisor")
        self.declare_parameter("lost_action", "land")
        self.declare_parameter("grace_s", 1.0)
        self.declare_parameter("vehicle_status_topic", "/fmu/out/vehicle_status")
        self.action = self.get_parameter("lost_action").value
        self.grace = float(self.get_parameter("grace_s").value)

        self.cmd_pub = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", PX4_QOS)
        self.create_subscription(VehicleStatus, self.get_parameter("vehicle_status_topic").value,
                                 self.on_status, PX4_QOS)
        self.create_subscription(LocalizationHealth, "/peryton/localization_health", self.on_health, 10)
        self.status = None
        self.lost_since = None
        self.acted = False

    def on_status(self, msg: VehicleStatus):
        self.status = msg

    def on_health(self, h: LocalizationHealth):
        now = self.get_clock().now().nanoseconds * 1e-9
        if h.state != LocalizationHealth.LOST:
            self.lost_since, self.acted = None, False
            return
        if self.lost_since is None:
            self.lost_since = now
        if self.acted or now - self.lost_since < self.grace or self.status is None:
            return
        armed = self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if not armed:
            return
        if self.status.nav_state in PILOT_NAV_STATES:
            self.get_logger().warn("Localization LOST, pilot in control: not intervening", throttle_duration_sec=5.0)
            return
        self.acted = True
        if self.action == "land":
            self.cmd_pub.publish(make_command(self, CMD_NAV_LAND))
        elif self.action == "hold":
            self.cmd_pub.publish(make_command(self, CMD_DO_SET_MODE, p1=1.0, p2=PX4_MAIN_AUTO, p3=PX4_SUB_AUTO_LOITER))
        self.get_logger().error(f"Localization LOST ({h.reason}) in autonomous flight -> {self.action}")


def main():
    rclpy.init()
    node = SafetySupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
