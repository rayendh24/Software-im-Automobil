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
"""Lidar sensor launch file."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.launch_context import LaunchContext
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def include_launch_description(context: LaunchContext):
    """Return launch description."""
    # File Paths
    config_file_path = os.path.join(
        '/home/ubuntu/workspace/auna_common',
        'config',
        'auna_physical_car',
        'config',
        'lidar_params.yaml',
    )

    # Launch configurations
    scan_topic_name = LaunchConfiguration('scan_topic_name')
    urg_node_name = LaunchConfiguration('node_name')
    auto_start = LaunchConfiguration('auto_start')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # Nodes and other launch files
    lifecycle_node = LifecycleNode(
        package='urg_node',
        executable='urg_node_driver',
        name=urg_node_name,
        remappings=[('scan', scan_topic_name)],
        parameters=[config_file_path, {'use_sim_time': use_sim_time}],
        namespace='',
        output='screen',
    )

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    static_transform_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='screen',
        arguments=['0.21', '0', '0.135', '0', '0', '0', 'base_link', 'laser'],
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=remappings,
    )

    urg_node2_node_configure_event_handler = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=lifecycle_node,
            on_start=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(lifecycle_node),
                        transition_id=Transition.TRANSITION_CONFIGURE,
                    ),
                ),
            ],
        ),
        condition=IfCondition(auto_start),
    )

    urg_node2_node_activate_event_handler = RegisterEventHandler(
        event_handler=OnStateTransition(
            target_lifecycle_node=lifecycle_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(lifecycle_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    ),
                ),
            ],
        ),
        condition=IfCondition(auto_start),
    )

    launch_description_content = []

    launch_description_content.append(lifecycle_node)
    launch_description_content.append(static_transform_node)
    launch_description_content.append(urg_node2_node_configure_event_handler)
    launch_description_content.append(urg_node2_node_activate_event_handler)

    return launch_description_content


def generate_launch_description():
    """Return launch description."""
    # Get simulation setting from environment for use_sim_time default
    simulation_env = os.environ.get('SIMULATION', 'true').lower()
    use_sim_default = 'true' if simulation_env == 'true' else 'false'

    # Launch arguments
    autostart_arg = DeclareLaunchArgument('auto_start', default_value='true')
    node_name_arg = DeclareLaunchArgument('node_name', default_value='urg_node2')
    scan_topic_name_arg = DeclareLaunchArgument('scan_topic_name', default_value='scan')
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value=use_sim_default,
        description='Use simulation (Gazebo) clock if true',
    )

    # Launch Description
    launch_description = LaunchDescription()

    launch_description.add_action(autostart_arg)
    launch_description.add_action(node_name_arg)
    launch_description.add_action(scan_topic_name_arg)
    launch_description.add_action(use_sim_time_arg)

    launch_description.add_action(OpaqueFunction(function=include_launch_description))

    return launch_description
