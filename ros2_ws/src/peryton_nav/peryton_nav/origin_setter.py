"""Sets a fake GPS global origin on PX4 so SLAM positions get lat/lon.

With an origin set, QGC shows the drone on its map and normal missions, geofences,
RTL and go-to work in GPS-denied flight. Resends until EKF2 reports that origin.
"""
import rclpy
from rclpy.node import Node
from px4_msgs.msg import VehicleCommand, VehicleLocalPosition

from peryton_nav.px4_util import PX4_QOS, CMD_SET_GPS_GLOBAL_ORIGIN, make_command


class OriginSetter(Node):
    def __init__(self):
        super().__init__("origin_setter")
        self.declare_parameter("latitude", 19.0760)    # placeholder: set to the real takeoff point
        self.declare_parameter("longitude", 72.8777)
        self.declare_parameter("altitude_amsl", 10.0)
        self.declare_parameter("local_position_topic", "/fmu/out/vehicle_local_position")
        self.declare_parameter("retry_period_s", 2.0)
        self.lat = float(self.get_parameter("latitude").value)
        self.lon = float(self.get_parameter("longitude").value)
        self.alt = float(self.get_parameter("altitude_amsl").value)

        self.cmd_pub = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", PX4_QOS)
        self.create_subscription(VehicleLocalPosition, self.get_parameter("local_position_topic").value,
                                 self.on_local_position, PX4_QOS)
        self.done = False
        self.attempts = 0
        self.timer = self.create_timer(float(self.get_parameter("retry_period_s").value), self.send)
        self.send()

    def send(self):
        if self.done:
            return
        self.attempts += 1
        self.cmd_pub.publish(make_command(self, CMD_SET_GPS_GLOBAL_ORIGIN,
                                          p5=self.lat, p6=self.lon, p7=self.alt, target_system=0))
        if self.attempts % 5 == 1:
            self.get_logger().info(f"Setting global origin {self.lat:.6f}, {self.lon:.6f} (attempt {self.attempts})")

    def on_local_position(self, msg: VehicleLocalPosition):
        if self.done or not msg.xy_global:
            return
        if abs(msg.ref_lat - self.lat) < 1e-6 and abs(msg.ref_lon - self.lon) < 1e-6:
            self.done = True
            self.timer.cancel()
            self.get_logger().info("EKF2 global origin confirmed; QGC will show the vehicle on the map")
        elif self.attempts > 3:
            self.get_logger().warn(
                f"EKF2 origin is {msg.ref_lat:.6f}, {msg.ref_lon:.6f}, not the requested one. "
                "If GPS was used earlier this boot, reboot without GPS.", throttle_duration_sec=10.0)


def main():
    rclpy.init()
    node = OriginSetter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
