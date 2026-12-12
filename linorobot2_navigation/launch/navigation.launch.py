# Copyright (c) 2021 Juan Miguel Jimeno
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http:#www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from _nav2_params import adapt_nav2_params_for_distro  # noqa: E402


MAP_NAME = 'turtlebot3_world'  # change to the name of your own map here


def generate_launch_description():
    ros_distro = os.environ.get('ROS_DISTRO', 'jazzy')

    nav2_launch_path = PathJoinSubstitution(
        [FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py']
    )

    rviz_config_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'rviz', 'linorobot2_navigation.rviz']
    )

    default_map_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_navigation'), 'maps', f'{MAP_NAME}.yaml']
    )

    raw_nav2_config_path = os.path.join(
        get_package_share_directory('linorobot2_navigation'),
        'config',
        'navigation.yaml',
    )
    adapted_nav2_config_path = adapt_nav2_params_for_distro(raw_nav2_config_path, ros_distro)

    # Seed AMCL with the initial_pose_* launch args. Without an initial pose,
    # map->base_link never appears and the costmaps abort bringup after
    # initial_transform_timeout (60 s) unless a pose is set in RViz first.
    nav2_params = RewrittenYaml(
        source_file=adapted_nav2_config_path,
        param_rewrites={
            'amcl.ros__parameters.set_initial_pose': 'true',
            'amcl.ros__parameters.initial_pose.x': LaunchConfiguration('initial_pose_x'),
            'amcl.ros__parameters.initial_pose.y': LaunchConfiguration('initial_pose_y'),
            'amcl.ros__parameters.initial_pose.z': '0.0',
            'amcl.ros__parameters.initial_pose.yaw': LaunchConfiguration('initial_pose_yaw'),
        },
        convert_types=True,
    )

    nav2_launch_args = {
        'map': LaunchConfiguration('map'),
        'use_sim_time': LaunchConfiguration('sim'),
        'params_file': nav2_params,
    }
    if ros_distro in ('lyrical', 'rolling'):
        # Nav2 1.5+ bringup enables mask servers by default; unconfigured mask
        # servers publish on /map and fight with map_server.
        nav2_launch_args['use_keepout_zones'] = 'False'
        nav2_launch_args['use_speed_zones'] = 'False'

    return LaunchDescription([
        DeclareLaunchArgument(
            name='sim',
            default_value='false',
            description='Enable use_sim_time to true'
        ),

        DeclareLaunchArgument(
            name='rviz',
            default_value='false',
            description='Run rviz'
        ),

        DeclareLaunchArgument(
            name='map',
            default_value=default_map_path,
            description='Navigation map path'
        ),

        DeclareLaunchArgument(
            name='initial_pose_x',
            default_value='0.5',
            description='Initial robot X position'
        ),

        DeclareLaunchArgument(
            name='initial_pose_y',
            default_value='0.0',
            description='Initial robot Y position'
        ),

        DeclareLaunchArgument(
            name='initial_pose_yaw',
            default_value='0.0',
            description='Initial robot yaw'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch_path),
            launch_arguments=nav2_launch_args.items()
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_path],
            condition=IfCondition(LaunchConfiguration('rviz')),
            parameters=[{'use_sim_time': LaunchConfiguration('sim')}]
        )
    ])
