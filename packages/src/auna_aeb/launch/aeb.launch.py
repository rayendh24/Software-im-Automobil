import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node

def _default_robot_name():
    idx = os.environ.get('ROBOT_INDEX', '1').strip()
    return f"robot{idx if idx else '1'}"

def generate_launch_description():
    default_robot = _default_robot_name()
    robot = LaunchConfiguration('robot')
    params = LaunchConfiguration('params')

    remaps = [
        ('/robot1/scan',            [TextSubstitution(text='/'), robot, TextSubstitution(text='/scan')]),
        ('/robot1/odom',            [TextSubstitution(text='/'), robot, TextSubstitution(text='/odom')]),
        ('/robot1/cmd_vel/teleop',  [TextSubstitution(text='/'), robot, TextSubstitution(text='/cmd_vel/teleop')]),
        # /trigger_emergency_stop is global; no remap
    ]

    default_params = os.path.join(
        get_package_share_directory('auna_aeb'),
        'config',
        'aeb.params.yaml'
    )

    node = Node(
        package='auna_aeb',
        executable='aeb_node',
        name='aeb_node',
        output='screen',
        parameters=[params],
        remappings=remaps,
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot',
            default_value=TextSubstitution(text=default_robot),
            description='Robot namespace (e.g. robot1, robot2)'
        ),
        DeclareLaunchArgument('params',
            default_value=TextSubstitution(text=default_params),
            description='Path to parameters YAML'
        ),
        node
    ])
