from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    config_file = LaunchConfiguration('config_file')

    return LaunchDescription([


        DeclareLaunchArgument(
            'config_file',
            default_value=get_package_share_directory('fp_slam') + '/config/slam.yaml'
        ),

        PushRosNamespace('robot1'),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            parameters=[config_file],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
                ('/map', 'map'),
                ('/map_metadata', 'map_metadata'),
                ('/map_updates', 'map_updates')
            ]
        ),
    ])
