from math import pi

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="trajsim2d_ros", executable="trajsim2d_node", output="screen"),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="world_to_map_broadcaster",
            arguments=[
                "--roll", str(pi / 2),
                "--frame-id", "world",
                "--child-frame-id", "map",
            ],
            output="screen",
        ),
    ])
