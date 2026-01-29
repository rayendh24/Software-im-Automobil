#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    """
    Generate launch description for PS4 controller nodes.

    This launch file starts the joy node and joy_teleop node for PS4 controller integration.
    Uses environment variables for namespace configuration.
    """

    # Get environment variables
    robot_namespace = os.environ.get('ROBOT_NAMESPACE', 'auna')
    robot_index = os.environ.get('ROBOT_INDEX', '0')

    if robot_namespace == '':
        namespace = ''
    else:
        namespace = f'{robot_namespace}{robot_index}'

    # Launch arguments
    joy_device = LaunchConfiguration('joy_device')
    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace_launch_config = LaunchConfiguration('namespace')

    # Declare arguments
    declare_joy_device_arg = DeclareLaunchArgument(
        'joy_device',
        default_value='/dev/input/ps4-controller',
        description='Joystick device path'
    )

    # Get simulation setting from environment for use_sim_time default
    simulation_env = os.environ.get('SIMULATION', 'true').lower()
    use_sim_default = 'true' if simulation_env == 'true' else 'false'

    declare_use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value=use_sim_default,
        description='Use simulation (Gazebo) clock if true'
    )

    declare_namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value=namespace,
        description='Namespace for the PS4 controller nodes (empty for none)'
    )

    # Config file path
    auna_common_config_path = "/home/ubuntu/workspace/auna_common"
    config_file = PathJoinSubstitution([
        auna_common_config_path,
        'config',
        'auna_ps4_controller',
        'config',
        'ps4_controller.yml'
    ])

    # Joy node for controller input
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[
            config_file,
            {
                'device': joy_device,
                'use_sim_time': use_sim_time
            }
        ],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static')
        ]
    )

    # Joy teleop node for mapping joystick inputs to topics and services
    joy_teleop_node = Node(
        package='joy_teleop',
        executable='joy_teleop',
        name='joy_teleop',
        output='screen',
        parameters=[
            config_file,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static')
        ]
    )

    # Group actions with namespace
    namespaced_group = GroupAction([
        PushRosNamespace(namespace_launch_config),
        joy_node,
        joy_teleop_node
    ])

    return LaunchDescription([
        declare_joy_device_arg,
        declare_use_sim_time_arg,
        declare_namespace_arg,
        namespaced_group
    ])
