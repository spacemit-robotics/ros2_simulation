import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
    use_sim_time = LaunchConfiguration('use_sim_time')
    start_control = LaunchConfiguration('start_control')
    start_slam = LaunchConfiguration('start_slam')
    start_nav2 = LaunchConfiguration('start_nav2')
    auto_fsm = LaunchConfiguration('auto_fsm')
    auto_policy = LaunchConfiguration('auto_policy')

    simulation_pkg = get_package_share_directory('humanoid_mujoco')
    rtabmap_launch = os.path.join(
        simulation_pkg, 'launch', 'linglong_lidar_slam.launch.py')
    nav2_launch = os.path.join(
        simulation_pkg, 'launch', 'linglong_lidar_nav2.launch.py')
    nav2_params = os.path.join(
        simulation_pkg, 'config', 'linglong_lidar_nav2.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('sdk_root', default_value=_default_sdk_root()),
        DeclareLaunchArgument(
            'robot_config_path',
            default_value=[
                sdk_root,
                '/application/native/humanoid_linglong/config/linglong_mujoco_lidar.yaml',
            ],
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_control', default_value='true'),
        DeclareLaunchArgument('start_slam', default_value='true'),
        DeclareLaunchArgument('start_nav2', default_value='true'),
        DeclareLaunchArgument('auto_fsm', default_value='false'),
        DeclareLaunchArgument('auto_policy', default_value='walk_mjlab'),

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
            parameters=[{
                'robot_config_path': robot_config_path,
                'use_sim_time': use_sim_time,
                'publish_clock': True,
            }],
            additional_env={
                'SDK_ROOT': sdk_root,
                'LD_LIBRARY_PATH': [
                    sdk_root, '/output/staging/lib:', os.environ.get('LD_LIBRARY_PATH', '')
                ],
            },
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rtabmap_launch),
            condition=IfCondition(start_slam),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'localization': 'false',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            condition=IfCondition(start_nav2),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params': nav2_params,
            }.items(),
        ),
        Node(
            package='humanoid',
            executable='humanoid_nav_rl_bridge_node',
            name='humanoid_nav_rl_bridge',
            output='screen',
            parameters=[{
                'robot_config_path': robot_config_path,
                'cmd_vel_topic': '/cmd_vel',
                'auto_fsm': auto_fsm,
                'auto_policy': auto_policy,
            }],
        ),
    ])
