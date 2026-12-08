from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="skill_runner", executable="skill_runner", name="skill_runner", output="screen"),
    ])
