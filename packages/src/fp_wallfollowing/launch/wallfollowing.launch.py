from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="fp_wallfollowing",
            executable="wallfollowing_node",
            name="wall_follower",
            output="screen",
        )
    ])
