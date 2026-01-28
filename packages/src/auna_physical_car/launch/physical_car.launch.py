# Copyright 2025 Auna Project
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
"""Physical car launch file."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    """Return launch description."""
    # Paths to folders and files
    physical_car_pkg_dir = get_package_share_directory('auna_physical_car')
    physical_car_launch_file_dir = os.path.join(physical_car_pkg_dir, 'launch')

    # Get namespace from environment variable or use default
    robot_index = os.environ.get('ROBOT_INDEX', '0')
    namespace = f'robot{robot_index}'

    # Get simulation setting from environment for use_sim_time default
    simulation_env = os.environ.get('SIMULATION', 'false').lower()
    use_sim_default = 'true' if simulation_env == 'true' else 'false'

    # Launch configurations
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Declare launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value=use_sim_default,
        description='Use simulation (Gazebo) clock if true',
    )

    # Nodes and other launch files
    lidar_launch_file = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(physical_car_launch_file_dir, 'lidar_sensor.launch.py')
        )
    )

    vesc_launch_file = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(physical_car_launch_file_dir, 'vesc.launch.py'))
    )

    vesc_start_node = Node(
        package='auna_physical_car',
        executable='vesc_start',
        name='vesc_start',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('/cmd_vel_ackermann', f'/{namespace}/cmd_vel_ackermann')],
    )

    # Group action with namespace
    physical_car_group = GroupAction([
        PushRosNamespace(namespace),
        lidar_launch_file,
        vesc_launch_file,
        vesc_start_node,
    ])

    return LaunchDescription([
        use_sim_time_arg,
        physical_car_group,
    ])
