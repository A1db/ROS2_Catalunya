"""Launch 4-agent Catalunya simulation: 1 ego Follow-the-Gap + 3 slower pace robots."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('f1tenth_gym_ros')
    sim_launch = os.path.join(pkg_share, 'launch', 'gym_bridge_launch.py')

    use_rviz = LaunchConfiguration('use_rviz')
    map_path = LaunchConfiguration('map_path')

    ld = LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('map_path', default_value='Catalunya_obstacles'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={
                'config_file': 'sim_4agents.yaml',
                'map_path': map_path,
                'use_rviz': use_rviz,
            }.items(),
        ),
    ])

    # 3 slower opponent cars (Slow cars 1-3)
    for i in range(1, 4):
        ld.add_action(
            Node(
                package='controllers',
                executable='gap_node',
                name=f'opp_{i}_gap_node',
                output='screen',
                parameters=[{
                    'scan_topic': f'/opp_{i}/scan',
                    'odom_topic': f'/opp_racecar_{i}/odom',
                    'drive_topic': f'/opp_{i}/drive',
                    'marker_topic': f'/opp_{i}/lap_hud_marker',
                    'hud_topic': f'/opp_{i}/race_hud',
                    'max_speed': 2.6,
                    'min_speed': 1.4,
                    'steer_alpha': 0.75,
                    'deep_ratio': 0.75,
                    'bubble_radius': 0.32,
                    'disparity_radius': 0.24,
                    'slow_down_dist': 4.0,
                    'stop_on_finish': False,
                }],
            )
        )

    # 5th car: Ego car (aggressive, noticeably faster than slow cars, slightly slower than Robot)
    ld.add_action(
        Node(
            package='controllers',
            executable='gap_node',
            name='opp_4_gap_node',
            output='screen',
            parameters=[{
                'scan_topic': '/opp_4/scan',
                'odom_topic': '/opp_racecar_4/odom',
                'drive_topic': '/opp_4/drive',
                'marker_topic': '/opp_4/lap_hud_marker',
                'hud_topic': '/opp_4/race_hud',
                'max_speed': 7.5,
                'min_speed': 2.4,
                'steer_alpha': 0.65,
                'bubble_radius': 0.26,
                'disparity_radius': 0.20,
                'gap_threshold': 0.85,
                'slow_down_dist': 6.5,
                'stop_on_finish': False,
            }],
        )
    )

    # Robot (main fastest Follow-the-Gap car)
    ld.add_action(
        Node(
            package='controllers',
            executable='gap_node',
            name='ego_gap_node',
            output='screen',
            parameters=[{
                'scan_topic': '/scan',
                'odom_topic': '/ego_racecar/odom',
                'drive_topic': '/drive',
                'marker_topic': '/lap_hud_marker',
                'hud_topic': '/race_hud',
                'max_speed': 9.5,
                'min_speed': 2.5,
                'bubble_radius': 0.30,
                'disparity_radius': 0.22,
                'gap_threshold': 0.85,
                'target_laps': 10,
                'stop_on_finish': True,
            }],
        )
    )

    return ld
