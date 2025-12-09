from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    config_file = LaunchConfiguration('config_file')

    return LaunchDescription([

        # declare config parameter
        DeclareLaunchArgument(
            'config_file',
            default_value=get_package_share_directory('fp_slam') + '/config/slam.yaml'
        ),

        # REQUIRED BY EXERCISE
        PushRosNamespace('robot1'),

        # run slam
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            parameters=[config_file],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static')
            ]
        ),
    ])
