#!/usr/bin/python3
#
# Copyright (c) 2023 Direct Drive Technology Co., Ltd. All rights reserved.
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

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def detect_robot_namespace():
    env_ns = os.environ.get('ROBOT_NS', '').strip().strip('/')
    if env_ns:
        return env_ns

    unique_id_file = '/proc/device-tree/serial-number'
    try:
        with open(unique_id_file, 'r') as file:
            unique_id = file.read().strip().replace('\x00', '')
            if len(unique_id) > 6:
                return 'd1' + unique_id[6:]
    except OSError:
        pass
    return 'd1'


def generate_launch_description():
    robot_ns_arg = DeclareLaunchArgument(
        'robot_ns',
        default_value=detect_robot_namespace(),
        description='Target robot namespace without leading slash (e.g. d13007137)',
    )

    config = os.path.join(
        get_package_share_directory('user_command'),
        'config',
        'param.yaml',
    )

    return LaunchDescription([
        robot_ns_arg,
        Node(
            package='user_command',
            executable='user_command_node',
            name='user_command_node',
            namespace=LaunchConfiguration('robot_ns'),
            output='screen',
            parameters=[config],
        ),
    ])
