"""Shared helpers for talking to PX4 over uXRCE-DDS."""
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

# PX4 publishes /fmu/out/* best-effort; this profile works for both directions.
PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

# VehicleCommand ids (see px4_msgs/msg/VehicleCommand.msg)
CMD_NAV_LAND = 21
CMD_DO_SET_MODE = 176
CMD_SET_GPS_GLOBAL_ORIGIN = 100000

# PX4 custom main/sub modes for DO_SET_MODE
PX4_MAIN_AUTO = 4.0
PX4_SUB_AUTO_LOITER = 3.0

# nav_state values in which a pilot is flying by hand: never override these
PILOT_NAV_STATES = {0, 1, 2, 10, 15}  # MANUAL, ALTCTL, POSCTL, ACRO, STAB


def now_us(node) -> int:
    return int(node.get_clock().now().nanoseconds / 1000)


def make_command(node, command, p1=0.0, p2=0.0, p3=0.0, p4=0.0, p5=0.0, p6=0.0, p7=0.0,
                 target_system=1):
    from px4_msgs.msg import VehicleCommand
    msg = VehicleCommand()
    msg.timestamp = now_us(node)
    msg.command = int(command)
    msg.param1, msg.param2, msg.param3, msg.param4 = float(p1), float(p2), float(p3), float(p4)
    msg.param5, msg.param6, msg.param7 = float(p5), float(p6), float(p7)
    msg.target_system = target_system
    msg.target_component = 1
    msg.source_system = 1
    msg.source_component = 1
    msg.from_external = True
    return msg
