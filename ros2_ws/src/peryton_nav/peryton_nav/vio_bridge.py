"""VIO/SLAM -> PX4 bridge.

Subscribes to any SLAM/VIO output as nav_msgs/Odometry (ENU world, FLU body, REP-103),
converts it to PX4's NED/FRD convention and publishes px4_msgs/VehicleOdometry on
/fmu/in/vehicle_visual_odometry, which EKF2 fuses as external vision.

Works with OpenVINS, Isaac ROS cuVSLAM, VINS-Fusion, ORB-SLAM3 wrappers, FAST-LIO, ...
"""
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty
from px4_msgs.msg import VehicleOdometry

from peryton_nav.core import frames as F
from peryton_nav.px4_util import PX4_QOS, now_us


def _cov6_blocks(cov36):
    C = np.asarray(cov36, dtype=float).reshape(6, 6)
    return C[:3, :3], C[3:, 3:]


class VioBridge(Node):
    def __init__(self):
        super().__init__("vio_bridge")
        self.declare_parameter("odom_topic", "/vio/odometry")
        self.declare_parameter("px4_topic", "/fmu/in/vehicle_visual_odometry")
        self.declare_parameter("min_position_var", 1e-4)    # floor so EKF2 never over-trusts VIO
        self.declare_parameter("min_orientation_var", 1e-4)
        self.declare_parameter("min_velocity_var", 1e-3)
        self.declare_parameter("default_position_var", 0.01)  # used when VIO reports zero/unknown covariance
        self.declare_parameter("send_velocity", True)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.min_pv, self.min_ov, self.min_vv = g("min_position_var"), g("min_orientation_var"), g("min_velocity_var")
        self.default_pv = g("default_position_var")
        self.send_velocity = g("send_velocity")

        self.pub = self.create_publisher(VehicleOdometry, g("px4_topic"), PX4_QOS)
        self.sub = self.create_subscription(Odometry, g("odom_topic"), self.on_odom, 10)
        self.reset_counter = 0
        self.rejected = 0
        self.create_subscription(Empty, "/peryton/slam_reset", lambda _: self.notify_reset(), 10)
        self.get_logger().info(f"Bridging {g('odom_topic')} -> {g('px4_topic')}")

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        p_enu = np.array([p.x, p.y, p.z])
        q_enu_flu = F.ros_quat_to_wxyz((o.x, o.y, o.z, o.w))
        if not F.is_valid_pose(p_enu, q_enu_flu):
            self.rejected += 1
            self.get_logger().warn(f"Rejected invalid VIO pose ({self.rejected} so far)", throttle_duration_sec=2.0)
            return

        out = VehicleOdometry()
        out.timestamp = now_us(self)
        stamp = msg.header.stamp
        out.timestamp_sample = int(stamp.sec * 1_000_000 + stamp.nanosec // 1000) or out.timestamp

        out.pose_frame = VehicleOdometry.POSE_FRAME_NED
        out.position = F.position_enu_to_ned(p_enu).astype(np.float32).tolist()
        out.q = F.orientation_enu_flu_to_ned_frd(q_enu_flu).astype(np.float32).tolist()

        Pp, Po = _cov6_blocks(msg.pose.covariance)
        pv = np.diag(F.cov3_rotate(Pp, F.R_NED_ENU))
        if not np.any(pv > 0):
            pv = np.full(3, self.default_pv)
        ov = np.diag(F.cov3_rotate(Po, F.R_NED_ENU))
        out.position_variance = np.maximum(pv, self.min_pv).astype(np.float32).tolist()
        out.orientation_variance = np.maximum(ov, self.min_ov).astype(np.float32).tolist()

        if self.send_velocity:
            v = msg.twist.twist.linear
            w = msg.twist.twist.angular
            Pv, _ = _cov6_blocks(msg.twist.covariance)
            out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_BODY_FRD
            out.velocity = F.vector_flu_to_frd([v.x, v.y, v.z]).astype(np.float32).tolist()
            out.angular_velocity = F.vector_flu_to_frd([w.x, w.y, w.z]).astype(np.float32).tolist()
            vv = np.diag(F.cov3_rotate(Pv, F.R_FRD_FLU))
            out.velocity_variance = np.maximum(vv, self.min_vv).astype(np.float32).tolist()
        else:
            out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_UNKNOWN
            nan3 = [float("nan")] * 3
            out.velocity, out.angular_velocity, out.velocity_variance = nan3, nan3, nan3

        out.reset_counter = self.reset_counter
        out.quality = 100
        self.pub.publish(out)

    def notify_reset(self):
        """Call when the SLAM map is reset/relocalized so EKF2 handles the jump."""
        self.reset_counter = (self.reset_counter + 1) % 256


def main():
    rclpy.init()
    node = VioBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
