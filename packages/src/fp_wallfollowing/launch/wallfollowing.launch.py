from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    wall_follower = Node(
        package='fp_wallfollowing',
        executable='wallfollowing_node',
        namespace='robot1',
        name='wall_follower',
        output='screen'
    )

    return LaunchDescription([
        wall_follower
    ])
