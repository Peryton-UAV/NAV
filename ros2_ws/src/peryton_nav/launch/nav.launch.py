"""Bring up the Peryton nav layer. Use sim:=true to add the fake VIO for SITL."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory("peryton_nav"), "config", "nav.yaml")
    cfg = LaunchConfiguration("config")
    sim = LaunchConfiguration("sim")

    def node(executable, **kw):
        return Node(package="peryton_nav", executable=executable, name=executable,
                    parameters=[cfg], output="screen", **kw)

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_cfg),
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("truth_topic", default_value="/model/x500_0/odometry"),
        node("vio_bridge"),
        node("origin_setter"),
        node("health_monitor"),
        node("safety_supervisor"),
        node("navigator"),
        node("gcs_bridge"),
        node("map_manager"),
        Node(package="peryton_nav", executable="fake_map", name="fake_map", output="screen",
             condition=IfCondition(sim)),
        Node(package="peryton_nav", executable="fake_vio", name="fake_vio", output="screen",
             parameters=[{"truth_topic": LaunchConfiguration("truth_topic")}],
             condition=IfCondition(sim)),
    ])
