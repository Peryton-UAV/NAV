"""Simulated VIO for SITL testing without cameras or a GPU.

Takes ground-truth odometry from Gazebo (bridged to nav_msgs/Odometry) and republishes it
as /vio/odometry with realistic faults: white noise, slow drift, rate limiting, plus
scheduled low-texture and dropout windows so the health monitor and failsafes get exercised.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32


class FakeVio(Node):
    def __init__(self):
        super().__init__("fake_vio")
        self.declare_parameter("truth_topic", "/model/x500_0/odometry")
        self.declare_parameter("rate_hz", 30.0)
        self.declare_parameter("noise_std_m", 0.02)
        self.declare_parameter("drift_mps", 0.005)          # random-walk drift speed
        self.declare_parameter("degraded_windows", [40.0, 55.0])   # [start, end, start, end, ...] s after start
        self.declare_parameter("dropout_windows", [90.0, 92.0])
        self.declare_parameter("seed", 1)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.period = 1.0 / float(g("rate_hz"))
        self.noise, self.drift_rate = float(g("noise_std_m")), float(g("drift_mps"))
        self.degraded = list(zip(*[iter(g("degraded_windows"))] * 2))
        self.dropout = list(zip(*[iter(g("dropout_windows"))] * 2))
        self.rng = np.random.default_rng(int(g("seed")))

        self.pub = self.create_publisher(Odometry, "/vio/odometry", 10)
        self.feat_pub = self.create_publisher(Int32, "/vio/tracked_features", 10)
        self.create_subscription(Odometry, g("truth_topic"), self.on_truth, 50)
        self.t0 = None
        self.last_pub = -1e9
        self.drift = np.zeros(3)
        self.get_logger().info(f"Fake VIO from {g('truth_topic')}; degraded {self.degraded}, dropout {self.dropout}")

    @staticmethod
    def _in(t, windows):
        return any(a <= t < b for a, b in windows)

    def on_truth(self, msg: Odometry):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        if now - self.last_pub < self.period:
            return
        dt = min(now - self.last_pub, 0.2) if self.last_pub > 0 else self.period
        self.last_pub = now
        t = now - self.t0

        if self._in(t, self.dropout):
            self.feat_pub.publish(Int32(data=0))
            return
        degraded = self._in(t, self.degraded)
        scale = 6.0 if degraded else 1.0
        self.drift += self.rng.normal(0, self.drift_rate * scale * np.sqrt(dt), 3)
        n = self.rng.normal(0, self.noise * scale, 3)

        out = Odometry()
        out.header = msg.header
        out.header.frame_id = "odom"
        out.child_frame_id = "base_link"
        out.pose.pose = msg.pose.pose
        out.pose.pose.position.x += float(self.drift[0] + n[0])
        out.pose.pose.position.y += float(self.drift[1] + n[1])
        out.pose.pose.position.z += float(self.drift[2] + n[2])
        out.twist = msg.twist
        var = (self.noise * scale) ** 2 + float(np.dot(self.drift, self.drift)) / 3
        cov = [0.0] * 36
        for i in range(3):
            cov[i * 7] = var
            cov[(i + 3) * 7] = 1e-3 * scale
        out.pose.covariance = cov
        out.twist.covariance = [0.0] * 36
        for i in range(3):
            out.twist.covariance[i * 7] = 0.01 * scale
        self.pub.publish(out)
        feats = int(self.rng.integers(30, 50)) if degraded else int(self.rng.integers(150, 220))
        self.feat_pub.publish(Int32(data=feats))


def main():
    rclpy.init()
    node = FakeVio()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
