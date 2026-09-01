import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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
    start_viz = LaunchConfiguration('start_viz')
    localization = LaunchConfiguration('localization')
    auto_fsm = LaunchConfiguration('auto_fsm')
    auto_policy = LaunchConfiguration('auto_policy')

    package_dir = get_package_share_directory('humanoid_mujoco')
    driver_launch = os.path.join(
        package_dir, 'launch', 'linglong_rgbd_sim.launch.py')
    rtabmap_launch = os.path.join(
        package_dir, 'launch', 'linglong_rgbd_slam.launch.py')
    nav2_launch = os.path.join(
        package_dir, 'launch', 'linglong_rgbd_nav2.launch.py')
    nav2_params = os.path.join(
        package_dir, 'config', 'linglong_rgbd_nav2.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('sdk_root', default_value=_default_sdk_root()),
        DeclareLaunchArgument(
            'robot_config_path',
            default_value=[
                sdk_root,
                '/application/native/humanoid_linglong/config/linglong_mujoco_rgbd.yaml',
            ],
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_control', default_value='true'),
        DeclareLaunchArgument('start_slam', default_value='true'),
        DeclareLaunchArgument('start_nav2', default_value='true'),
        DeclareLaunchArgument('start_viz', default_value='true'),
        DeclareLaunchArgument('localization', default_value='false'),
        DeclareLaunchArgument('auto_fsm', default_value='false'),
        DeclareLaunchArgument('auto_policy', default_value='walk_mjlab'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(driver_launch),
            launch_arguments={
                'sdk_root': sdk_root,
                'robot_config_path': robot_config_path,
                'start_control': start_control,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rtabmap_launch),
            condition=IfCondition(start_slam),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'localization': localization,
                'start_viz': start_viz,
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
