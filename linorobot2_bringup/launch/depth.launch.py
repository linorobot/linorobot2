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
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import (
    EqualsSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from launch_ros.actions import Node


def _launch_astra(context, *args, **kwargs):
    sensor = LaunchConfiguration('sensor').perform(context)
    if sensor not in ('astra', 'astrapro'):
        return []
    pkg_prefix = get_package_prefix('astra_camera')
    astra_lib = os.path.join(pkg_prefix, 'lib')
    ld_path = ':'.join(p for p in (astra_lib, os.environ.get('LD_LIBRARY_PATH', '')) if p)
    return [Node(
        package='astra_camera',
        executable='astra_camera_node',
        name='camera',
        namespace='camera',
        output='screen',
        additional_env={'LD_LIBRARY_PATH': ld_path},
        parameters=[{
            'camera_name': 'camera',
            'depth_registration': False,
            'serial_number': '',
            'device_num': 1,
            'vendor_id': 0,
            'product_id': 0,
            'enable_colored_point_cloud': False,
            'point_cloud_qos': 'default',
            'connection_delay': 100,
            'color_width': 640, 'color_height': 480, 'color_fps': 30,
            'enable_color': True, 'flip_color': False,
            'color_qos': 'default', 'color_camera_info_qos': 'default',
            'depth_width': 640, 'depth_height': 480, 'depth_fps': 30,
            'enable_depth': True, 'flip_depth': False,
            'depth_qos': 'default', 'depth_camera_info_qos': 'default',
            'ir_width': 640, 'ir_height': 480, 'ir_fps': 30, 'flip_ir': False,
            'ir_qos': 'default', 'ir_camera_info_qos': 'default',
            'publish_tf': True,
            'ir_info_url': '', 'color_info_url': '',
            'color_roi_x': -1, 'color_roi_y': -1, 'color_roi_width': -1, 'color_roi_height': -1,
            'depth_roi_x': -1, 'depth_roi_y': -1, 'depth_roi_width': -1, 'depth_roi_height': -1,
            'depth_scale': 1,
            'color_depth_synchronization': False,
            'use_uvc_camera': True,
            'uvc_vendor_id': 0x2BC5,
            'uvc_product_id': 0x0501,
            'uvc_retry_count': 100,
            'uvc_camera_format': 'mjpeg',
            'uvc_flip': False,
            'oni_log_level': 'verbose', 'oni_log_to_console': False, 'oni_log_to_file': False,
            'enable_d2c_viewer': False,
            'enable_publish_extrinsic': False,
            'enable_ir': False,
            'enable_point_cloud': False,
            'tf_publish_rate': 0.0,
            'camera_link_frame_id': 'camera_link',
            'depth_frame_id': 'camera_depth_frame',
            'depth_optical_frame_id': 'camera_depth_optical_frame',
            'color_frame_id': 'camera_color_frame',
            'color_optical_frame_id': 'camera_color_optical_frame',
            'ir_frame_id': 'camera_ir_frame',
            'ir_optical_frame_id': 'camera_ir_optical_frame',
        }],
    )]


def generate_launch_description():
    zed_sensors = ['zed', 'zed2', 'zed2i', 'zedm']
    zed_common_config_path = PathJoinSubstitution(
        [FindPackageShare('linorobot2_bringup'), 'config', 'zed_common.yaml']
    )

    oakd_sensors = ['oakd', 'oakdlite', 'oakdpro']
    to_oakd_vars = {
        "oakd": "OAK-D",
        "oakdlite": "OAK-D-LITE",
        "oakdpro": "OAK-D-PRO"
    }
    return LaunchDescription([
        DeclareLaunchArgument(
            name='sensor', 
            default_value='realsense',
            description='Sensor to launch'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py']
            )),
            condition=IfCondition(EqualsSubstitution(LaunchConfiguration('sensor'), 'realsense')),
            launch_arguments={
                'pointcloud.enable': 'true',
                'ordered_pc': 'true', 
                'initial_reset': 'true'
            }.items()   
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('zed_wrapper'), 'launch/include', 'zed_camera.launch.py']
            )),
            condition=IfCondition(PythonExpression(['"', LaunchConfiguration('sensor'), '" in "', str(zed_sensors), '"'])),
            launch_arguments={
                'camera_model': LaunchConfiguration('sensor'),
                'config_common_path': zed_common_config_path,
                'camera_name': '',
                'node_name': 'zed',
                'publish_urdf': 'true',
                'base_frame': 'camera_link'
            }.items()   
        ),
        
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('depthai_examples'), 'launch', 'stereo.launch.py']
            )),
            condition=IfCondition(PythonExpression(['"', LaunchConfiguration('sensor'), '" in "', str(oakd_sensors), '"'])),
            launch_arguments={
                'camera_model': to_oakd_vars.get(LaunchConfiguration('sensor'), None),              
            }.items()   
        ),

        OpaqueFunction(function=_launch_astra),
    ])

