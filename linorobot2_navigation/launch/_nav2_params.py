# Copyright (c) 2021 Juan Miguel Jimeno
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

import os
import re
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def _managed_node_names(src: str) -> list:
    """Read the managed Nav2 server list from the installed navigation_launch.py."""
    for pattern in (
        r"lifecycle_nodes\s*=\s*\[(.*?)\]",
        r"def get_lifecycle_nodes\([^)]*\):\s*return\s*[\(\[](.*?)[\)\]]",
    ):
        match = re.search(pattern, src, re.S)
        if match:
            names = re.findall(r"'([a-z0-9_]+)'", match.group(1))
            if names:
                return names
    return []


def nav2_lifecycle_manager_action(use_sim_time):
    """Return a lifecycle_manager_navigation Node when navigation_launch.py omits one.

    Nav2 >= 1.5 (Lyrical / Rolling) moved lifecycle_manager_navigation out of
    nav2_bringup/launch/navigation_launch.py into bringup_launch.py. When
    slam.launch.py includes navigation_launch.py directly, start a manager for
    the exact node list declared in the installed navigation_launch.py.
    """
    nav_launch = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'launch',
        'navigation_launch.py',
    )
    try:
        with open(nav_launch, 'r', encoding='utf-8') as fh:
            src = fh.read()
    except OSError:
        return None
    if 'lifecycle_manager_navigation' in src:
        return None
    managed = _managed_node_names(src)
    if not managed:
        return None
    return Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': managed,
        }],
    )


def adapt_nav2_params_for_distro(config_path: str, distro: str) -> str:
    """Adapt canonical Jazzy navigation.yaml for Nav2 >= 1.5 (Lyrical / Rolling)."""
    if distro not in ('lyrical', 'rolling'):
        return config_path

    with open(config_path, 'r', encoding='utf-8') as fh:
        data = yaml.safe_load(fh)

    # 1. bt_navigator uses error_code_name_prefixes instead of error_code_names
    bt_params = data.setdefault('bt_navigator', {}).setdefault('ros__parameters', {})
    bt_params.pop('error_code_names', None)
    bt_params['error_code_name_prefixes'] = [
        'compute_path', 'follow_path', 'route', 'assisted_teleop',
        'backup', 'dock_robot', 'drive_on_heading', 'spin',
        'undock_robot', 'wait',
    ]

    # 2. Nav2 >= 1.5 defaults TwistPublisher/TwistSubscriber to TwistStamped;
    #    linorobot2 firmware subscribes to unstamped geometry_msgs/Twist.
    for server in (
        'controller_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'docking_server',
        'following_server',
    ):
        data.setdefault(server, {}).setdefault('ros__parameters', {})[
            'enable_stamped_cmd_vel'
        ] = False

    # 3. controller_server nests primary_controller inside FollowPath.
    ctrl_params = data.setdefault('controller_server', {}).setdefault('ros__parameters', {})
    follow_path = ctrl_params.setdefault('FollowPath', {})
    if isinstance(follow_path.get('primary_controller'), str):
        primary_plugin = follow_path['primary_controller']
        # Keys removed from RPP in Nav2 1.5+
        for removed in ('transform_tolerance', 'max_robot_pose_search_dist', 'stateful'):
            follow_path.pop(removed, None)
        # Keys moved inside FollowPath.primary_controller
        rpp_keys = (
            'desired_linear_vel',
            'lookahead_dist',
            'min_lookahead_dist',
            'max_lookahead_dist',
            'lookahead_time',
            'use_velocity_scaled_lookahead_dist',
            'min_approach_linear_velocity',
            'approach_velocity_scaling_dist',
            'use_collision_detection',
            'max_allowed_time_to_collision_up_to_carrot',
            'use_regulated_linear_velocity_scaling',
            'use_cost_regulated_linear_velocity_scaling',
            'regulated_linear_scaling_min_radius',
            'regulated_linear_scaling_min_speed',
            'use_fixed_curvature_lookahead',
            'curvature_lookahead_dist',
            'use_rotate_to_heading',
            'allow_reversing',
            'rotate_to_heading_min_angle',
        )
        nested = {'plugin': primary_plugin}
        for key in rpp_keys:
            if key in follow_path:
                nested[key] = follow_path.pop(key)
        # Keep rotate_to_heading_angular_vel & max_angular_accel on both shim and RPP
        for shared in ('rotate_to_heading_angular_vel', 'max_angular_accel'):
            if shared in follow_path:
                nested[shared] = follow_path[shared]
        follow_path['primary_controller'] = nested

    fd, tmp_path = tempfile.mkstemp(prefix=f'linorobot2_nav2_{distro}_', suffix='.yaml')
    with os.fdopen(fd, 'w', encoding='utf-8') as fh:
        yaml.safe_dump(data, fh, sort_keys=False)
    return tmp_path
