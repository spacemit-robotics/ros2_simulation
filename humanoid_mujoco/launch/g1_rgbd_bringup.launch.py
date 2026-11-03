# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package = get_package_share_directory('humanoid_mujoco')

    def include(role, names):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                package, 'launch', f'g1_rgbd_{role}.launch.py')),
            condition=IfCondition(LaunchConfiguration(f'start_{role}')),
            launch_arguments={name: LaunchConfiguration(name) for name in names}.items(),
        )

    return LaunchDescription([
        DeclareLaunchArgument('start_sim', default_value='true'),
        DeclareLaunchArgument('start_slam', default_value='true'),
        DeclareLaunchArgument('start_nav2', default_value='true'),
        # Included sim launch declares sdk_root, robot_config_path and camera parameters.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            package, 'launch', 'g1_rgbd_sim.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_sim'))),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('localization', default_value='false'),
        DeclareLaunchArgument('start_viz', default_value='true'),
        DeclareLaunchArgument(
            'database_path', default_value=os.path.expanduser('~/.ros/g1_rgbd_textured_map.db')),
        DeclareLaunchArgument(
            'params', default_value=os.path.join(package, 'config', 'g1_rgbd_nav2.yaml')),
        include('slam', ('use_sim_time', 'localization', 'start_viz', 'database_path')),
        include('nav2', ('use_sim_time', 'params')),
    ])
