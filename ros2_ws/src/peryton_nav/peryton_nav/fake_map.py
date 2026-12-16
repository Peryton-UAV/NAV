"""Simulated SLAM map for SITL: a 30 x 20 m warehouse that is 'revealed' as the drone explores.

Publishes nav_msgs/OccupancyGrid on /map (latched). Cells within `sensor_range_m` of the drone's
position become known, so the GCS shows the map growing like a real SLAM map.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


def warehouse(res=0.1, w_m=30.0, h_m=20.0, ox=-5.0, oy=-5.0):
    w, h = int(w_m / res), int(h_m / res)
    g = np.zeros((h, w), dtype=np.int8)

    def box(x0, y0, x1, y1):
        c = lambda x, y: (int((x - ox) / res), int((y - oy) / res))  # noqa: E731
        (a, b), (c2, d) = c(x0, y0), c(x1, y1)
        g[max(b, 0):max(d, 0), max(a, 0):max(c2, 0)] = 100

    box(-5, -5, 25, -4.8)
    box(-5, 14.8, 25, 15)
    box(-5, -5, -4.8, 15)
    box(24.8, -5, 25, 15)
    for x in (3, 8, 13, 18):                # racks with an aisle gap
        box(x, -1, x + 1.2, 6)
        box(x, 8.5, x + 1.2, 12.5)
    box(10, 6.5, 10.4, 8.5)                 # pillar
    return g, res, ox, oy


class FakeMap(Node):
    def __init__(self):
        super().__init__("fake_map")
        self.declare_parameter("odom_topic", "/vio/odometry")
        self.declare_parameter("sensor_range_m", 6.0)
        self.truth, self.res, self.ox, self.oy = warehouse()
        self.known = np.zeros_like(self.truth, dtype=bool)
        self.range = float(self.get_parameter("sensor_range_m").value)
        h, w = self.truth.shape
        ys, xs = np.mgrid[0:h, 0:w]
        self.cx = self.ox + (xs + 0.5) * self.res
        self.cy = self.oy + (ys + 0.5) * self.res
        self.pub = self.create_publisher(OccupancyGrid, "/map", LATCHED)
        self.create_subscription(Odometry, self.get_parameter("odom_topic").value, self.on_odom, 10)
        self.pos = (0.0, 0.0)
        self.create_timer(1.0, self.publish)

    def on_odom(self, m):
        self.pos = (m.pose.pose.position.x, m.pose.pose.position.y)

    def publish(self):
        self.known |= (self.cx - self.pos[0]) ** 2 + (self.cy - self.pos[1]) ** 2 <= self.range ** 2
        data = np.where(self.known, self.truth, -1).astype(np.int8)
        g = OccupancyGrid()
        g.header.frame_id = "map"
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = self.res
        g.info.height, g.info.width = data.shape
        g.info.origin.position.x, g.info.origin.position.y = self.ox, self.oy
        g.info.origin.orientation.w = 1.0
        g.data = data.ravel().tolist()
        self.pub.publish(g)


def main():
    rclpy.init()
    node = FakeMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
