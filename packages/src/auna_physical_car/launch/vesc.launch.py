# Copyright 2025 Phoenix Racing Team
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Sensor launch file."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.launch_context import LaunchContext
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include_launch_description(context: LaunchContext):
    """Return launch description."""
    # Launch configurations
    vesc_config = LaunchConfiguration('vesc_config')
    use_sim_time = LaunchConfiguration('use_sim_time')

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    # Nodes and other launch files
    vesc_driver_node = Node(
        package='vesc_driver',
        executable='vesc_driver_node',
        name='vesc_driver_node',
        parameters=[vesc_config, {'use_sim_time': use_sim_time}],
        output='screen',
    )

    vesc_to_odom_node = Node(
        package='vesc_ackermann',
        executable='vesc_to_odom_node',
        name='vesc_to_odom_node',
        parameters=[vesc_config, {'use_sim_time': use_sim_time}],
        output='screen',
        remappings=remappings,
    )

    ackermann_to_vesc_node = Node(
        package='vesc_ackermann',
        executable='ackermann_to_vesc_node',
        name='ackermann_to_vesc_node',
        parameters=[vesc_config, {'use_sim_time': use_sim_time}],
        output='screen',
        remappings=[('ackermann_cmd', 'cmd_vel_ackermann')],
    )

    launch_description_content = []
    launch_description_content.append(vesc_driver_node)
    launch_description_content.append(vesc_to_odom_node)
    launch_description_content.append(ackermann_to_vesc_node)

    return launch_description_content


def generate_launch_description():
    """Return launch description."""
    # Package Directories
    auna_common_config_path = '/home/ubuntu/workspace/auna_common'

    # Config files
    vesc_config = os.path.join(
        auna_common_config_path,
        'config',
        'auna_physical_car',
        'config',
        'vesc.config.yaml',
    )

    # Launch arguments
    vesc_config_arg = DeclareLaunchArgument('vesc_config', default_value=vesc_config)

    # Get simulation setting from environment for use_sim_time default
    simulation_env = os.environ.get('SIMULATION', 'true').lower()
    use_sim_default = 'true' if simulation_env == 'true' else 'false'

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value=use_sim_default,
        description='Use simulation (Gazebo) clock if true',
    )

    # Launch Description
    launch_description = LaunchDescription()

    launch_description.add_action(vesc_config_arg)
    launch_description.add_action(use_sim_time_arg)

    launch_description.add_action(OpaqueFunction(function=include_launch_description))

    return launch_description
