# MIT License

# Copyright (c) 2020 Hongrui Zheng

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
import os
import yaml


def generate_launch_description():
    ld = LaunchDescription()
    pkg_share = get_package_share_directory('f1tenth_gym_ros')
    config = os.path.join(pkg_share, 'config', 'sim.yaml')

    with open(config, 'r') as f:
        config_dict = yaml.safe_load(f)

    params = config_dict['bridge']['ros__parameters']
    num_agents = int(params.get('num_agent', 1))
    has_opp = num_agents >= 2
    has_extra_opps = num_agents == 4

    bridge_node = Node(
        package='f1tenth_gym_ros',
        executable='gym_bridge',
        name='bridge',
        parameters=[config]
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        arguments=['-d', os.path.join(pkg_share, 'launch', 'gym_bridge.rviz')]
    )
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        parameters=[{
            'yaml_filename': params['map_path'] + '.yaml',
            'topic': 'map',
            'frame_id': 'map',
            'output': 'screen',
            'use_sim_time': True
        }]
    )
    nav_lifecycle_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['map_server']
        }]
    )

    ego_xacro = os.path.join(pkg_share, 'launch', 'ego_racecar.xacro')
    opp_xacro = os.path.join(pkg_share, 'launch', 'opp_racecar.xacro')
    
    opp2_xacro = os.path.join(pkg_share, 'launch', 'opp2_racecar.xacro')
    opp3_xacro = os.path.join(pkg_share, 'launch', 'opp3_racecar.xacro')

    ego_robot_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='ego_robot_state_publisher',
        parameters=[{'robot_description': Command(['xacro ', ego_xacro])}],
        remappings=[('/robot_description', 'ego_robot_description')]
    )

    ld.add_action(rviz_node)
    ld.add_action(bridge_node)
    ld.add_action(nav_lifecycle_node)
    ld.add_action(map_server_node)
    ld.add_action(ego_robot_publisher)

    if has_opp:
        opp_robot_publisher = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='opp_robot_state_publisher',
            parameters=[{'robot_description': Command(['xacro ', opp_xacro])}],
            remappings=[('/robot_description', 'opp_robot_description')]
        )
        ld.add_action(opp_robot_publisher)

    if has_extra_opps:
        opp2_robot_publisher = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='opp2_robot_state_publisher',
            parameters=[{'robot_description': Command(['xacro ', opp2_xacro])}],
            remappings=[('/robot_description', 'opp2_robot_description')]
        )
        opp3_robot_publisher = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='opp3_robot_state_publisher',
            parameters=[{'robot_description': Command(['xacro ', opp3_xacro])}],
            remappings=[('/robot_description', 'opp3_robot_description')]
        )
        ld.add_action(opp2_robot_publisher)
        ld.add_action(opp3_robot_publisher)

    return ld
