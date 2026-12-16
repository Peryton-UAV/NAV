"""SLAM-frame navigation: go-to, missions, return via explored path, no-go zones.

Commands arrive as JSON on /peryton/nav_cmd (from gcs_bridge). The navigator plans on the SLAM
occupancy map (/map), then flies the path in PX4 Offboard mode with a speed-limited setpoint.

Frames: the SLAM map frame is assumed to be the VIO odometry frame that vio_bridge feeds to
EKF2, so PX4 local NED = (y, x, -z) of the map ENU position.

Safety: only flies when armed and airborne; stops if localization is LOST or the pilot switches
mode; cancel puts PX4 in Hold (AUTO.LOITER).
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Header, String
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition,
                          VehicleStatus, VehicleLandDetected)
from peryton_nav_msgs.msg import LocalizationHealth

from peryton_nav.core.planner import GridPlanner, NoGoZone, OccupancyMap, PathFollower, TrailRecorder
from peryton_nav.px4_util import (PX4_QOS, CMD_DO_SET_MODE, PX4_MAIN_AUTO, PX4_SUB_AUTO_LOITER, make_command,
                                  now_us)

NAV_STATE_OFFBOARD = 14
PX4_MAIN_OFFBOARD = 6.0
MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class Navigator(Node):
    def __init__(self):
        super().__init__("navigator")
        self.declare_parameter("speed_mps", 1.0)
        self.declare_parameter("robot_radius_m", 0.5)
        self.declare_parameter("unknown_is_free", False)
        self.declare_parameter("rate_hz", 20.0)
        self.speed = float(self.get_parameter("speed_mps").value)
        self.planner = GridPlanner(robot_radius_m=float(self.get_parameter("robot_radius_m").value),
                                   unknown_is_free=bool(self.get_parameter("unknown_is_free").value))
        self.dt = 1.0 / float(self.get_parameter("rate_hz").value)

        self.ocm_pub = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", PX4_QOS)
        self.sp_pub = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", PX4_QOS)
        self.cmd_pub = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", PX4_QOS)
        self.state_pub = self.create_publisher(String, "/peryton/nav_state", 10)
        self.ack_pub = self.create_publisher(String, "/peryton/ack", 10)
        self.path_pub = self.create_publisher(Path, "/peryton/planned_path", MAP_QOS)
        self.trail_pub = self.create_publisher(Path, "/peryton/trail", 10)
        self.mission_pub = self.create_publisher(String, "/peryton/mission", MAP_QOS)
        self.nogo_pub = self.create_publisher(String, "/peryton/nogo", MAP_QOS)

        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self.on_pos, PX4_QOS)
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status", self.on_status, PX4_QOS)
        self.create_subscription(VehicleLandDetected, "/fmu/out/vehicle_land_detected", self.on_land, PX4_QOS)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, MAP_QOS)
        self.create_subscription(String, "/peryton/nav_cmd", self.on_cmd, 10)
        self.create_subscription(LocalizationHealth, "/peryton/localization_health", self.on_health, 10)

        self.pos = None            # map ENU (x, y, z)
        self.heading_ned = 0.0
        self.status = None
        self.landed = True
        self.map = None
        self.health = LocalizationHealth.LOST
        self.zones: list[NoGoZone] = []
        self.mission: list[dict] = []
        self.trail = TrailRecorder()

        self.mode = "idle"         # idle | goto | mission | return | paused
        self.paused_from = None
        self.follower = None
        self.hold_pos = None
        self.yaw_ned = float("nan")
        self.wp_index = -1
        self.hold_until = None
        self.message = "Idle"
        self.target = None
        self.offboard_requested = False
        self.offboard_tick = 0
        self.ticks = 0
        self.create_timer(self.dt, self.on_timer)
        self.create_timer(1.0, self.publish_trail)

    # ---- inputs ----------------------------------------------------------
    def on_pos(self, m: VehicleLocalPosition):
        if m.xy_valid and m.z_valid:
            self.pos = (float(m.y), float(m.x), float(-m.z))
            self.heading_ned = float(m.heading)
            if not self.landed:
                self.trail.add(self.pos)

    def on_status(self, m):
        self.status = m

    def on_land(self, m):
        self.landed = bool(m.landed)

    def on_health(self, m):
        self.health = m.state
        if m.state == LocalizationHealth.LOST and self.mode != "idle":
            self._stop(f"Stopped: localization lost ({m.reason})", hold=False)

    def on_map(self, g: OccupancyGrid):
        i = g.info
        self.map = OccupancyMap.from_list(i.width, i.height, i.resolution, i.origin.position.x,
                                          i.origin.position.y, g.data)

    # ---- commands --------------------------------------------------------
    def ack(self, cmd, ok, msg):
        self.ack_pub.publish(String(data=json.dumps({"cmd": cmd, "ok": ok, "msg": msg})))
        (self.get_logger().info if ok else self.get_logger().warn)(f"{cmd}: {msg}")

    def _can_fly(self):
        if self.pos is None:
            return "No position from PX4 yet"
        if self.status is None or self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED or self.landed:
            return "Take off first (QGC Takeoff), then send the command"
        if self.health == LocalizationHealth.LOST:
            return "Localization is LOST"
        return None

    def on_cmd(self, msg: String):
        try:
            c = json.loads(msg.data)
        except ValueError:
            return
        cmd = c.get("cmd")
        handler = getattr(self, f"cmd_{cmd}", None)
        if handler:
            handler(c)

    def cmd_goto(self, c):
        why = self._can_fly()
        if why:
            return self.ack("goto", False, why)
        goal = (c["x"], c["y"], c["z"])
        if self._start_path([goal], "goto", "goto"):
            self.target = goal
            if c.get("yaw") is not None:
                self.yaw_ned = math.radians(90.0 - c["yaw"])       # ENU yaw (deg) -> NED yaw (rad)

    def cmd_mission_set(self, c):
        self.mission = c["waypoints"]
        self.mission_pub.publish(String(data=json.dumps({"waypoints": self.mission})))
        self.ack("mission_set", True, f"Mission saved on drone: {len(self.mission)} waypoints")

    def cmd_mission_start(self, c):
        why = self._can_fly() or (None if self.mission else "No mission set")
        if why:
            return self.ack("mission_start", False, why)
        self.wp_index = 0
        self._start_mission_leg()

    def cmd_return_explored(self, c):
        why = self._can_fly()
        if why:
            return self.ack("return_explored", False, why)
        path = self.trail.return_path(self.pos)
        if len(path) < 2:
            return self.ack("return_explored", False, "No explored trail recorded yet")
        self._set_follow(path, "return")
        self.target = path[-1]
        self.ack("return_explored", True, f"Returning along explored path ({len(path) - 1} legs)")

    def cmd_pause(self, c):
        if self.mode in ("idle", "paused"):
            return self.ack("pause", False, "Nothing to pause")
        self.paused_from, self.mode = self.mode, "paused"
        self.hold_pos = self.pos
        self.message = "Paused"
        self.ack("pause", True, "Paused: holding position")

    def cmd_resume(self, c):
        if self.mode != "paused":
            return self.ack("resume", False, "Not paused")
        self.mode = self.paused_from
        self.ack("resume", True, "Resumed")

    def cmd_cancel(self, c):
        self._stop("Cancelled: holding", hold=True)
        self.ack("cancel", True, "Cancelled; PX4 is in Hold")

    def cmd_nogo_set(self, c):
        self.zones = [NoGoZone(z["name"], [tuple(p) for p in z["points"]], z["zmin"], z["zmax"]) for z in c["zones"]]
        self.nogo_pub.publish(String(data=json.dumps({"zones": c["zones"]})))
        self.ack("nogo_set", True, f"{len(self.zones)} no-go zones active")

    # ---- navigation ------------------------------------------------------
    def _plan_chain(self, goals):
        """Plan through a list of 3D goals; altitude changes happen at the start of each leg."""
        pts3 = [self.pos]
        cur = self.pos
        for gx, gy, gz in goals:
            r = self.planner.plan(self.map, (cur[0], cur[1]), (gx, gy), self.zones, max(cur[2], gz))
            if not r.ok:
                return None, r.message
            pts3.append((cur[0], cur[1], gz))
            pts3 += [(x, y, gz) for x, y in r.path[1:]]
            cur = (gx, gy, gz)
        return pts3, r.message

    def _start_path(self, goals, mode, cmd):
        path, msg = self._plan_chain(goals)
        if path is None:
            self.ack(cmd, False, msg)
            return False
        self._set_follow(path, mode)
        self.ack(cmd, True, msg)
        return True

    def _set_follow(self, path3, mode):
        self.follower = PathFollower(path=path3, speed_mps=self.speed)
        self.mode = mode
        if math.isnan(self.yaw_ned):
            self.yaw_ned = self.heading_ned
        self.message = {"goto": "Flying to point", "return": "Returning along explored path",
                        "mission": f"Mission: to WP{self.wp_index + 1}"}.get(mode, mode)
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y, z in path3:
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x, p.pose.position.y, p.pose.position.z = x, y, z
            msg.poses.append(p)
        self.path_pub.publish(msg)

    def _start_mission_leg(self):
        wp = self.mission[self.wp_index]
        self.target = (wp["x"], wp["y"], wp["z"])
        self._start_path([self.target], "mission", "mission_start" if self.wp_index == 0 else "mission_leg")
        self.hold_until = None

    def _stop(self, message, hold):
        was_flying = self.mode != "idle"
        self.mode, self.follower, self.target, self.wp_index = "idle", None, None, -1
        self.yaw_ned = float("nan")
        self.message = message
        self.offboard_requested = False
        self.path_pub.publish(Path(header=self._hdr()))
        if hold and was_flying:
            self.cmd_pub.publish(make_command(self, CMD_DO_SET_MODE, p1=1.0, p2=PX4_MAIN_AUTO, p3=PX4_SUB_AUTO_LOITER))

    def _hdr(self):
        return Header(frame_id="map", stamp=self.get_clock().now().to_msg())

    def on_timer(self):
        self.ticks += 1
        if self.mode != "idle" and self.pos is not None:
            self._fly()
        if self.ticks % 4 == 0:
            self.publish_state()

    def _fly(self):
        # pilot took over?
        if self.offboard_requested and self.status is not None and self.ticks > self.offboard_tick + 20 \
                and self.status.nav_state != NAV_STATE_OFFBOARD:
            return self._stop("Stopped: pilot changed flight mode", hold=False)

        if self.mode == "paused":
            sp = self.hold_pos
        else:
            sp, done = self.follower.step(self.pos, self.dt)
            if done:
                if self.mode == "mission":
                    wp = self.mission[self.wp_index]
                    if self.hold_until is None:
                        self.hold_until = self.ticks + int(wp.get("hold", 0.0) / self.dt)
                        self.message = f"At {wp.get('name', 'WP')}: holding"
                    elif self.ticks >= self.hold_until:
                        self.wp_index += 1
                        if self.wp_index >= len(self.mission):
                            self._stop("Mission complete: holding", hold=True)
                            return self.ack("mission", True, "Mission complete")
                        self._start_mission_leg()
                else:
                    finished = self.mode
                    label = "Arrived: holding" if finished == "goto" else "Back at start: holding"
                    self._stop(label, hold=True)
                    return self.ack(finished, True, label)

        ocm = OffboardControlMode()
        ocm.timestamp = now_us(self)
        ocm.position = True
        self.ocm_pub.publish(ocm)
        t = TrajectorySetpoint()
        t.timestamp = now_us(self)
        t.position = [float(sp[1]), float(sp[0]), float(-sp[2])]
        t.velocity = [float("nan")] * 3
        t.acceleration = [float("nan")] * 3
        t.yaw = float(self.yaw_ned)
        self.sp_pub.publish(t)

        if not self.offboard_requested:
            self.offboard_requested, self.offboard_tick = True, self.ticks
        elif self.ticks == self.offboard_tick + 10:           # PX4 needs a setpoint stream before switching
            self.cmd_pub.publish(make_command(self, CMD_DO_SET_MODE, p1=1.0, p2=PX4_MAIN_OFFBOARD))

    # ---- outputs ---------------------------------------------------------
    def publish_state(self):
        s = {"mode": self.mode, "message": self.message, "wp_index": self.wp_index,
             "target": list(self.target) if self.target else None}
        self.state_pub.publish(String(data=json.dumps(s)))

    def publish_trail(self):
        msg = Path(header=self._hdr())
        for x, y, z in self.trail.points[-2000:]:
            p = PoseStamped()
            p.pose.position.x, p.pose.position.y, p.pose.position.z = x, y, z
            msg.poses.append(p)
        self.trail_pub.publish(msg)


def main():
    rclpy.init()
    node = Navigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
