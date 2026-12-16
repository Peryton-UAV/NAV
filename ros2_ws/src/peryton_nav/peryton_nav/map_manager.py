"""Saved SLAM maps: save / list / load / relocalize.

A saved "site" = the occupancy map + the no-go zones + the mission, so a site can be re-flown later.
Files live in `maps_dir` (default ~/.peryton/maps/<name>.json).

Loading publishes the stored grid on /peryton/map_prior and restores zones + mission. Relocalizing
publishes /peryton/relocalize_request (PoseWithCovarianceStamped, map frame) and /peryton/slam_reset;
the SLAM backend adapter must act on these (backend-specific: e.g. cuVSLAM localize_in_map service).
"""
import base64
import json
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Empty, String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class MapManager(Node):
    def __init__(self):
        super().__init__("map_manager")
        self.declare_parameter("maps_dir", os.path.expanduser("~/.peryton/maps"))
        self.dir = os.path.expanduser(self.get_parameter("maps_dir").value)
        os.makedirs(self.dir, exist_ok=True)

        self.ack_pub = self.create_publisher(String, "/peryton/ack", 10)
        self.maps_pub = self.create_publisher(String, "/peryton/maps", LATCHED)
        self.prior_pub = self.create_publisher(OccupancyGrid, "/peryton/map_prior", LATCHED)
        self.reloc_pub = self.create_publisher(PoseWithCovarianceStamped, "/peryton/relocalize_request", 10)
        self.reset_pub = self.create_publisher(Empty, "/peryton/slam_reset", 10)
        self.nav_cmd = self.create_publisher(String, "/peryton/nav_cmd", 10)

        self.create_subscription(OccupancyGrid, "/map", lambda g: setattr(self, "grid", g), LATCHED)
        self.create_subscription(String, "/peryton/nogo", lambda m: setattr(self, "nogo", m.data), LATCHED)
        self.create_subscription(String, "/peryton/mission", lambda m: setattr(self, "mission", m.data), LATCHED)
        self.create_subscription(String, "/peryton/map_cmd", self.on_cmd, 10)
        self.grid, self.nogo, self.mission, self.active = None, None, None, ""
        self.publish_list()

    def ack(self, cmd, ok, msg):
        self.ack_pub.publish(String(data=json.dumps({"cmd": cmd, "ok": ok, "msg": msg})))

    def _path(self, name):
        p = os.path.realpath(os.path.join(self.dir, name + ".json"))
        if os.path.dirname(p) != os.path.realpath(self.dir):
            raise ValueError("bad map name")
        return p

    def publish_list(self):
        items = []
        for f in sorted(os.listdir(self.dir)):
            if f.endswith(".json"):
                full = os.path.join(self.dir, f)
                items.append({"name": f[:-5], "saved": time.strftime("%d %b %Y %H:%M", time.localtime(os.path.getmtime(full))),
                              "size_kb": round(os.path.getsize(full) / 1024)})
        self.maps_pub.publish(String(data=json.dumps({"items": items, "active": self.active})))

    def on_cmd(self, m: String):
        try:
            c = json.loads(m.data)
        except ValueError:
            return
        cmd = c.get("cmd")
        try:
            if cmd == "map_list":
                self.publish_list()
            elif cmd == "map_save":
                self.save(c["name"])
            elif cmd == "map_load":
                self.load(c["name"])
            elif cmd == "relocalize":
                self.relocalize(c["x"], c["y"], c.get("yaw", 0.0))
        except (OSError, ValueError, KeyError) as e:
            self.ack(cmd, False, f"Failed: {e}")

    def save(self, name):
        if self.grid is None:
            return self.ack("map_save", False, "No map from SLAM yet")
        g = self.grid
        i = g.info
        doc = {"version": 1, "width": i.width, "height": i.height, "resolution": i.resolution,
               "origin": [i.origin.position.x, i.origin.position.y],
               "data": base64.b64encode(np.asarray(g.data, dtype=np.int8).tobytes()).decode(),
               "nogo": json.loads(self.nogo) if self.nogo else {"zones": []},
               "mission": json.loads(self.mission) if self.mission else {"waypoints": []}}
        tmp = self._path(name) + ".tmp"
        with open(tmp, "w") as f:
            json.dump(doc, f)
        os.replace(tmp, self._path(name))
        self.active = name
        self.publish_list()
        self.ack("map_save", True, f"Saved '{name}' with {len(doc['nogo']['zones'])} zones and "
                                   f"{len(doc['mission']['waypoints'])} waypoints")

    def load(self, name):
        with open(self._path(name)) as f:
            doc = json.load(f)
        g = OccupancyGrid()
        g.header.frame_id = "map"
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.width, g.info.height, g.info.resolution = doc["width"], doc["height"], doc["resolution"]
        g.info.origin.position.x, g.info.origin.position.y = doc["origin"]
        g.info.origin.orientation.w = 1.0
        g.data = np.frombuffer(base64.b64decode(doc["data"]), dtype=np.int8).tolist()
        self.prior_pub.publish(g)
        self.nav_cmd.publish(String(data=json.dumps({"cmd": "nogo_set", **doc["nogo"]})))
        if doc["mission"]["waypoints"]:
            self.nav_cmd.publish(String(data=json.dumps({"cmd": "mission_set", **doc["mission"]})))
        self.active = name
        self.publish_list()
        self.ack("map_load", True, f"Loaded '{name}'. Fly near a known spot and press Relocalize.")

    def relocalize(self, x, y, yaw_deg):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        h = math.radians(yaw_deg) / 2
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(h), math.cos(h)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.25
        cov[35] = 0.1
        m.pose.covariance = cov
        self.reloc_pub.publish(m)
        self.reset_pub.publish(Empty())
        self.ack("relocalize", True, f"Relocalize requested at ({x:.1f}, {y:.1f}), heading {yaw_deg:.0f}°")


def main():
    rclpy.init()
    node = MapManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
