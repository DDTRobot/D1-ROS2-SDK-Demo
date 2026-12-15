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
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def detect_robot_namespace():
    """Resolve robot namespace: ROBOT_NS env > device-tree serial > 'd1'."""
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


d1_namespace = detect_robot_namespace()


def get_config_param(prj_name, param):
    return os.path.join(
        get_package_share_directory(prj_name),
        'config',
        param,
    )


def wait_and_launch(node1, node2):
    ld = LaunchDescription()
    ld.add_action(node1)
    ld.add_action(RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=node1,
            on_start=[node2],
        )
    ))
    return ld


def launch_single_node(package, executable, name, namespace=None, output='screen'):
    return Node(
        package=package,
        executable=executable,
        name=name,
        namespace=namespace,
        output=output,
    )


def return_launch_file(package, launch_dir, launch_file, launch_arguments=None):
    package_node_dir = get_package_share_directory(package)
    package_launch_path = os.path.join(package_node_dir, launch_dir, launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(package_launch_path),
        launch_arguments=launch_arguments,
    )
