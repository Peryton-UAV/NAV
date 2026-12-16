"""TCP link between the drone and Peryton GCS (QGC's SLAM view).

Serves the JSON-lines protocol in core/protocol.py. Streams pose, localization health, navigation
state, explored trail, planned path, occupancy map, mission, no-go zones and saved maps; receives
navigation and map commands and forwards them to navigator / map_manager.

Safe actions (Hold, Land, RTL) do NOT go through here: QGC sends them over MAVLink, so they keep
working even if this node or the companion computer fails.
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import String
from peryton_nav_msgs.msg import LocalizationHealth

from peryton_nav.core import protocol as P
from peryton_nav.core.tcp_server import TcpServer

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
NAV_CMDS = {"goto", "mission_set", "mission_start", "pause", "resume", "cancel", "return_explored", "nogo_set"}
MAP_CMDS = {"map_list", "map_save", "map_load", "relocalize"}


def _yaw_deg(q):
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


class GcsBridge(Node):
    def __init__(self):
        super().__init__("gcs_bridge")
        self.declare_parameter("bind_host", "0.0.0.0")
        self.declare_parameter("port", P.DEFAULT_PORT)
        self.declare_parameter("odom_topic", "/vio/odometry")
        self.declare_parameter("map_period_s", 2.0)
        self.map_period = float(self.get_parameter("map_period_s").value)

        self.nav_cmd = self.create_publisher(String, "/peryton/nav_cmd", 10)
        self.map_cmd = self.create_publisher(String, "/peryton/map_cmd", 10)

        self.create_subscription(Odometry, self.get_parameter("odom_topic").value, self.on_odom, 10)
        self.create_subscription(LocalizationHealth, "/peryton/localization_health", self.on_health, 10)
        self.create_subscription(String, "/peryton/nav_state", self.on_nav, 10)
        self.create_subscription(String, "/peryton/ack", self.on_ack, 20)
        self.create_subscription(Path, "/peryton/trail", self.on_trail, 10)
        self.create_subscription(Path, "/peryton/planned_path", self.on_path, LATCHED)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        self.create_subscription(String, "/peryton/mission", lambda m: self._latch("mission", m), LATCHED)
        self.create_subscription(String, "/peryton/nogo", lambda m: self._latch("nogo", m), LATCHED)
        self.create_subscription(String, "/peryton/maps", lambda m: self._latch("maps", m), LATCHED)

        self.pose = None
        self.health = {"state": 2, "reason": "no data", "std": None, "features": -1, "rate": 0.0}
        self.nav = {"mode": "idle", "message": "Idle", "wp_index": -1, "target": None}
        self.latched: dict[str, dict] = {}
        self.map_msg = None
        self.map_dirty = False
        self.last_map_sent = 0.0

        port = int(self.get_parameter("port").value)
        self.server = TcpServer(self.get_parameter("bind_host").value, port, self.get_logger())
        self.server.start()
        self.create_timer(0.1, self.on_fast)
        self.create_timer(0.5, self.on_slow)
        self.get_logger().info(f"Peryton GCS link listening on TCP {port}")

    # ---- ROS -> GCS ------------------------------------------------------
    def on_odom(self, m: Odometry):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = {"x": round(p.x, 3), "y": round(p.y, 3), "z": round(p.z, 3), "yaw": round(_yaw_deg(q), 1)}

    def on_health(self, h):
        std = h.position_std_m
        self.health = {"state": int(h.state), "reason": h.reason, "std": None if math.isnan(std) else round(std, 3),
                       "features": int(h.tracked_features), "rate": round(float(h.odom_rate_hz), 1)}

    def on_nav(self, m):
        try:
            self.nav = json.loads(m.data)
        except ValueError:
            pass

    def on_ack(self, m):
        try:
            a = json.loads(m.data)
            self.server.broadcast(P.ack(a.get("cmd", "?"), bool(a.get("ok")), str(a.get("msg", ""))))
        except ValueError:
            pass

    def on_trail(self, path: Path):
        pts = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)] for p in path.poses]
        self.server.broadcast({"t": "trail", "points": pts})

    def on_path(self, path: Path):
        pts = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)] for p in path.poses]
        self.latched["path"] = {"t": "path", "points": pts}
        self.server.broadcast(self.latched["path"])

    def _latch(self, kind, m: String):
        try:
            body = json.loads(m.data)
        except ValueError:
            return
        msg = {"t": kind, **body}
        self.latched[kind] = msg
        self.server.broadcast(msg)

    def on_map(self, g: OccupancyGrid):
        self.map_msg = g
        self.map_dirty = True

    def _send_map(self, only=None):
        g = self.map_msg
        i = g.info
        msg = P.map_message(i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y, g.data)
        self.server.broadcast(msg, only=only)

    def on_fast(self):
        # new clients get a full snapshot
        while not self.server.new_clients.empty():
            c = self.server.new_clients.get()
            self.server.broadcast({"t": "hello", "protocol": P.PROTOCOL_VERSION}, only=c)
            for msg in self.latched.values():
                self.server.broadcast(msg, only=c)
            if self.map_msg is not None:
                self._send_map(only=c)
            self.map_cmd.publish(String(data=json.dumps({"cmd": "map_list"})))
        # commands from GCS
        while not self.server.inbox.empty():
            c, line = self.server.inbox.get()
            try:
                cmd = P.parse_command(line)
            except P.ProtocolError as e:
                self.server.broadcast(P.ack("?", False, str(e)), only=c)
                continue
            name = cmd["cmd"]
            if name == "hello":
                continue
            target = self.nav_cmd if name in NAV_CMDS else self.map_cmd
            target.publish(String(data=json.dumps(cmd)))
        if self.server.count:
            self.server.broadcast({"t": "state", "pose": self.pose, "health": self.health, "nav": self.nav})

    def on_slow(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.map_dirty and self.server.count and now - self.last_map_sent >= self.map_period:
            self._send_map()
            self.map_dirty, self.last_map_sent = False, now

    def destroy_node(self):
        self.server.running = False
        super().destroy_node()


def main():
    rclpy.init()
    node = GcsBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
