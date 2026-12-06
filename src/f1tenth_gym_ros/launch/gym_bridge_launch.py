# MIT License

# Copyright (c) 2020 Hongrui Zheng

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    package_share = get_package_share_directory('f1tenth_gym_ros')

    config_arg = LaunchConfiguration('config_file').perform(context)
    if os.path.isabs(config_arg):
        config = config_arg
    elif os.path.isfile(os.path.join(package_share, 'config', config_arg)):
        config = os.path.join(package_share, 'config', config_arg)
    else:
        config = config_arg

    with open(config, 'r', encoding='utf-8') as config_file:
        config_dict = yaml.safe_load(config_file)
    bridge_params = config_dict['bridge']['ros__parameters']

    map_override = LaunchConfiguration('map_path').perform(context).strip()
    configured_map_path = map_override if map_override else bridge_params['map_path']
    map_path = (
        configured_map_path if os.path.isabs(configured_map_path)
        else os.path.join(package_share, 'maps', configured_map_path)
    )
    map_yaml = map_path + '.yaml'
    map_image = map_path + bridge_params['map_img_ext']
    missing_assets = [p for p in (map_yaml, map_image) if not os.path.isfile(p)]
    if missing_assets:
        raise FileNotFoundError('Configured map assets are missing: ' + ', '.join(missing_assets))

    num_agent = int(bridge_params.get('num_agent', 1))
    opp_ns_base = bridge_params.get('opp_namespace', 'opp_racecar')

    rviz_config = LaunchConfiguration('rviz_config')
    use_rviz = LaunchConfiguration('use_rviz')
    numba_cache = '/tmp/f1tenth-numba-cache'
    os.makedirs(numba_cache, exist_ok=True)

    clean_env = {
        k: v for k, v in os.environ.items()
        if '/snap/' not in v and not k.startswith('SNAP')
    }

    actions = [
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            arguments=['-d', rviz_config],
            env=clean_env,
            condition=IfCondition(use_rviz),
        ),
        Node(
            package='f1tenth_gym_ros',
            executable='gym_bridge',
            name='bridge',
            parameters=[config, {'map_path': map_path}],
            additional_env={'NUMBA_CACHE_DIR': numba_cache},
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            parameters=[
                {'yaml_filename': map_yaml},
                {'topic': 'map'},
                {'frame_id': 'map'},
                {'output': 'screen'},
                {'use_sim_time': True},
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[
                {'use_sim_time': True},
                {'autostart': True},
                {'node_names': ['map_server']},
            ],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='ego_robot_state_publisher',
            parameters=[{
                'robot_description': Command([
                    'xacro ', os.path.join(package_share, 'launch', 'ego_racecar.xacro')
                ])
            }],
            remappings=[('/robot_description', 'ego_robot_description')],
        ),
    ]

    for i in range(1, num_agent):
        car_name = opp_ns_base if num_agent == 2 else f'{opp_ns_base}_{i}'
        node_name = 'opp_robot_state_publisher' if num_agent == 2 else f'opp_{i}_robot_state_publisher'
        desc_topic = 'opp_robot_description' if num_agent == 2 else f'opp_{i}_robot_description'
        actions.append(
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name=node_name,
                parameters=[{
                    'robot_description': Command([
                        'xacro ', os.path.join(package_share, 'launch', 'opp_racecar.xacro'),
                        f' car_name:={car_name}',
                    ])
                }],
                remappings=[('/robot_description', desc_topic)],
            )
        )

    return actions


def generate_launch_description():
    package_share = get_package_share_directory('f1tenth_gym_ros')
    rviz_default = os.path.join(package_share, 'launch', 'catalunya.rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value='sim_4agents.yaml',
            description='Simulator config YAML (filename in config/ or absolute path).'),
        DeclareLaunchArgument(
            'map_path', default_value='',
            description='Optional map basename (in maps/) or path overriding sim.yaml map_path.'),
        DeclareLaunchArgument(
            'rviz_config', default_value=rviz_default,
            description='RViz configuration file.'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Start RViz (disable for headless simulation).'),
        OpaqueFunction(function=_launch_setup),
    ])
