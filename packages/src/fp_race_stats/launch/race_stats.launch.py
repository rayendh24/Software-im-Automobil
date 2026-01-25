from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="fp_race_stats",
            executable="race_statistics_node",
            name="race_statistics",
            output="screen",
            parameters=[{
                "use_sim_time": True,

                "odom_topic": "/robot1/odom",
                "pose_topic": "/robot1/gazebo_pose",

                "print_period_s": 0.5,

                "finish_line.p1": [2.4177308082580566, 0.3479340076446533],
                "finish_line.p2": [2.4177308082580566, -0.9494815468788147],

                # If laps never count, flip this to -1 or swap p1/p2
                "crossing_direction": -1,

                "min_lap_time_s": 5.0,
                "crossing_cooldown_s": 2.0,
            }],
        )
    ])
