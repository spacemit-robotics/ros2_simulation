# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_root = os.environ.get('SDK_ROOT') or os.environ.get('SROBOTIS_ROOT')
    if not default_root:
        default_root = os.getcwd()
        candidate = os.path.join(default_root, 'spacemit_robot')
        if os.path.isdir(candidate):
            default_root = candidate
    root = LaunchConfiguration('sdk_root')
    config = LaunchConfiguration('robot_config_path')
    environment = {
        'SDK_ROOT': root,
        'G1_CONFIG': config,
        'LD_LIBRARY_PATH': [root, '/output/staging/lib:', os.environ.get('LD_LIBRARY_PATH', '')],
    }
    camera_parameters = [
        ('camera_width', '320', int), ('camera_height', '240', int),
        ('camera_rate_hz', '10.0', float), ('odom_rate_hz', '50.0', float),
        # Ideal aligned RGB/depth intrinsics; not a substitute for hardware calibration.
        ('camera_horizontal_fov_deg', '69.0', float),
        ('camera_min_range', '0.1', float), ('camera_max_range', '8.0', float),
    ]
    driver = Node(
        package='humanoid_mujoco', executable='g1_mujoco_rgbd_driver_node',
        name='g1_mujoco_rgbd_driver', output='screen', additional_env=environment,
        parameters=[{
            'robot_config_path': ParameterValue(config, value_type=str),
            'scene_xml': ParameterValue(LaunchConfiguration('scene_xml'), value_type=str),
            **{name: ParameterValue(LaunchConfiguration(name), value_type=kind)
               for name, _, kind in camera_parameters},
        }],
    )
    control = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('start_control')),
        cmd=[PathJoinSubstitution([root, 'output/staging/bin/control_runtime']), config],
        additional_env=environment, output='screen',
    )
    hmi = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('start_hmi')),
        cmd=[PathJoinSubstitution([root, 'output/staging/bin/hmi_runtime']), config, '--sim'],
        additional_env=environment, output='screen',
    )
    bridge = os.path.join(
        get_package_share_directory('humanoid'), 'launch', 'g1_cmd_vel_bridge.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('sdk_root', default_value=default_root),
        DeclareLaunchArgument('robot_config_path', default_value=[
            root, '/application/native/humanoid_unitree_g1/config/g1_rgbd.yaml']),
        DeclareLaunchArgument('scene_xml', default_value='scene_rgbd.xml'),
        DeclareLaunchArgument('start_control', default_value='true'),
        DeclareLaunchArgument('start_hmi', default_value='true'),
        DeclareLaunchArgument('start_bridge', default_value='true'),
        DeclareLaunchArgument(
            'min_angular_velocity', default_value='0.0',
            description='Minimum turn rate in rad/s for all nonzero yaw commands.'),
        DeclareLaunchArgument(
            'min_in_place_angular_velocity', default_value='0.3',
            description='Additional minimum turn rate in rad/s for pure rotation.'),
        *[DeclareLaunchArgument(name, default_value=default)
          for name, default, _ in camera_parameters],
        *[RegisterEventHandler(OnProcessExit(
            target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason='G1 simulation core process exited'))],
        )) for process in (driver, control, hmi)],
        driver, control, hmi,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bridge),
            condition=IfCondition(LaunchConfiguration('start_bridge')),
            launch_arguments={
                'robot_config_path': config,
                'min_angular_velocity': LaunchConfiguration('min_angular_velocity'),
                'min_in_place_angular_velocity': LaunchConfiguration('min_in_place_angular_velocity'),
            }.items(),
        ),
    ])
