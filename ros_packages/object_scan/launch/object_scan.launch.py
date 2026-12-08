"""ros2 launch object_scan object_scan.launch.py [out_dir:=/data/skill-lab/objects] [port:=8095]"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("object_scan"), "config", "object_scan.yaml")
    args = [DeclareLaunchArgument("out_dir", default_value="/data/skill-lab/objects"),
            DeclareLaunchArgument("port", default_value="8095"),
            DeclareLaunchArgument("name", default_value="object")]
    node = Node(package="object_scan", executable="object_scan", output="screen",
                parameters=[{"config": cfg, "out_dir": LaunchConfiguration("out_dir"), "host": "0.0.0.0",
                             "port": LaunchConfiguration("port"), "name": LaunchConfiguration("name")}])
    return LaunchDescription(args + [node])
