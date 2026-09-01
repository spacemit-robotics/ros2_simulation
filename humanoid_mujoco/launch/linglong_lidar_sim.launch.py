import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_sdk_root():
    if os.environ.get('SDK_ROOT'):
        return os.environ['SDK_ROOT']
    cwd = os.getcwd()
    candidate = os.path.join(cwd, 'spacemit_robot')
    return candidate if os.path.isdir(candidate) else cwd


def generate_launch_description():
    sdk_root = LaunchConfiguration('sdk_root')
    robot_config_path = LaunchConfiguration('robot_config_path')
    start_control = LaunchConfiguration('start_control')
    package_dir = get_package_share_directory('humanoid_mujoco')
    params_file = os.path.join(
        package_dir, 'config', 'linglong_lidar_driver.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('sdk_root', default_value=_default_sdk_root()),
        DeclareLaunchArgument(
            'robot_config_path',
            default_value=[
                sdk_root,
                '/application/native/humanoid_linglong/config/linglong_mujoco_lidar.yaml',
            ],
        ),
        DeclareLaunchArgument('start_control', default_value='true'),

        ExecuteProcess(
            condition=IfCondition(start_control),
            cmd=[
                'bash', '-lc',
                [
                    'export SDK_ROOT="', sdk_root, '"; ',
                    'export LD_LIBRARY_PATH="', sdk_root,
                    '/output/staging/lib:${LD_LIBRARY_PATH}"; ',
                    'export PATH="', sdk_root, '/output/staging/bin:${PATH}"; ',
                    '"', sdk_root, '/output/staging/bin/control_runtime" "',
                    robot_config_path,
                    '"',
                ],
            ],
            output='screen',
        ),
        Node(
            package='humanoid_mujoco',
            executable='humanoid_rl_mujoco_lidar_driver_node',
            name='humanoid_rl_mujoco_lidar_driver',
            output='screen',
            parameters=[
                params_file,
                {
                    'robot_config_path': robot_config_path,
                    'sensor_mode': 'lidar',
                    'scene_xml': 'scene_lidar.xml',
                    'use_sim_time': True,
                    'publish_clock': True,
                },
            ],
            arguments=[],
            additional_env={
                'SDK_ROOT': sdk_root,
                'LD_LIBRARY_PATH': [
                    sdk_root, '/output/staging/lib:', os.environ.get('LD_LIBRARY_PATH', '')
                ],
            },
        ),
    ])
