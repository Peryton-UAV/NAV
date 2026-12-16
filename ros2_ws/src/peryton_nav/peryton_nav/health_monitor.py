"""Watches VIO/SLAM odometry and publishes LocalizationHealth (GOOD / DEGRADED / LOST)."""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32
from peryton_nav_msgs.msg import LocalizationHealth

from peryton_nav.core.health import HealthMonitor, HealthConfig


class HealthMonitorNode(Node):
    def __init__(self):
        super().__init__("health_monitor")
        self.declare_parameter("odom_topic", "/vio/odometry")
        self.declare_parameter("features_topic", "/vio/tracked_features")  # optional std_msgs/Int32
        cfg = HealthConfig()
        for name, default in vars(cfg).items():
            self.declare_parameter(name, default)
            setattr(cfg, name, type(default)(self.get_parameter(name).value))
        self.mon = HealthMonitor(cfg=cfg)

        self.pub = self.create_publisher(LocalizationHealth, "/peryton/localization_health", 10)
        self.create_subscription(Odometry, self.get_parameter("odom_topic").value, self.on_odom, 50)
        self.create_subscription(Int32, self.get_parameter("features_topic").value,
                                 lambda m: self.mon.set_features(m.data), 10)
        self.create_timer(0.1, self.on_tick)
        self._last_state = None

    def _t(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        C = np.asarray(msg.pose.covariance, dtype=float).reshape(6, 6)
        var = np.diag(C)[:3]
        std = float(math.sqrt(var.max())) if np.any(var > 0) else float("nan")
        self.mon.update(self._t(), (p.x, p.y, p.z), std if math.isfinite(std) else 0.0)

    def on_tick(self):
        s = self.mon.tick(self._t())
        out = LocalizationHealth()
        out.stamp = self.get_clock().now().to_msg()
        out.state, out.reason = s.state, s.reason
        out.position_std_m = float(s.position_std_m)
        out.tracked_features = int(s.tracked_features)
        out.odom_rate_hz = float(s.rate_hz)
        out.odom_age_s = float(min(s.age_s, 1e6))
        self.pub.publish(out)
        if s.state != self._last_state:
            log = self.get_logger().info if s.state == 0 else self.get_logger().warn
            log(f"Localization {s.name}: {s.reason}")
            self._last_state = s.state


def main():
    rclpy.init()
    node = HealthMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
