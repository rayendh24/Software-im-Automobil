from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    slam_config = LaunchConfiguration('slam_config')

    slam_config_arg = DeclareLaunchArgument(
        'slam_config',
        default_value='config/slam.yaml',
        description='Full path to the slam_toolbox config file'
    )

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
            ('/map', 'map'),
            ('/map_metadata', 'map_metadata')
        ]
    )

    # Push into robot namespace (e.g. "robot1")
    namespaced_slam = PushRosNamespace(
        LaunchConfiguration('robot_namespace')
    )

    robot_ns_arg = DeclareLaunchArgument(
        'robot_namespace',
        default_value='',
        description='Namespace for the robot'
    )

    return LaunchDescription([
        slam_config_arg,
        robot_ns_arg,
        namespaced_slam,
        slam_node
    ])
