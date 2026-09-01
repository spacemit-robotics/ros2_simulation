from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    localization = LaunchConfiguration('localization')
    start_viz = LaunchConfiguration('start_viz')

    parameters = {
        'use_sim_time': use_sim_time,
        'frame_id': 'base_footprint',
        'odom_frame_id': 'odom',
        'map_frame_id': 'map',
        'subscribe_depth': True,
        'subscribe_odom_info': False,
        'approx_sync': False,
        'queue_size': 10,
        'publish_tf': True,
        'use_action_for_goal': True,
        'Rtabmap/DetectionRate': '5.0',
        'Reg/Force3DoF': 'true',
        'Grid/FromDepth': 'true',
        'Grid/RayTracing': 'true',
        'Grid/3D': 'false',
        'Grid/RangeMax': '6.0',
        'Grid/NormalsSegmentation': 'false',
        'Grid/MaxGroundHeight': '0.10',
        'Grid/MaxObstacleHeight': '2.0',
        'Optimizer/GravitySigma': '0',
    }
    remappings = [
        ('odom', '/odom'),
        ('rgb/image', '/camera/image_raw'),
        ('rgb/camera_info', '/camera/camera_info'),
        ('depth/image', '/camera/depth/image_raw'),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('localization', default_value='false'),
        DeclareLaunchArgument('start_viz', default_value='true'),

        Node(
            condition=UnlessCondition(localization),
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[parameters],
            remappings=remappings,
            arguments=['-d'],
        ),
        Node(
            condition=IfCondition(localization),
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[
                parameters,
                {
                    'Mem/IncrementalMemory': 'false',
                    'Mem/InitWMWithAllNodes': 'true',
                },
            ],
            remappings=remappings,
        ),
        Node(
            condition=IfCondition(start_viz),
            package='rtabmap_viz',
            executable='rtabmap_viz',
            name='rtabmap_viz',
            output='screen',
            parameters=[parameters],
            remappings=remappings,
        ),
        Node(
            package='rtabmap_util',
            executable='point_cloud_xyz',
            name='rgbd_point_cloud',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'decimation': 2,
                'max_depth': 6.0,
                'voxel_size': 0.04,
            }],
            remappings=[
                ('depth/image', '/camera/depth/image_raw'),
                ('depth/camera_info', '/camera/camera_info'),
                ('cloud', '/camera/cloud'),
            ],
        ),
        Node(
            package='rtabmap_util',
            executable='obstacles_detection',
            name='rgbd_obstacles_detection',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'frame_id': 'base_footprint',
                'Grid/NormalsSegmentation': 'false',
                'Grid/MinGroundHeight': '-0.20',
                'Grid/MaxGroundHeight': '0.10',
                'Grid/MaxObstacleHeight': '2.0',
                'Grid/ClusterRadius': '0.10',
                'Grid/MinClusterSize': '20',
            }],
            remappings=[
                ('cloud', '/camera/cloud'),
                ('ground', '/camera/ground'),
                ('obstacles', '/camera/obstacles'),
            ],
        ),
    ])
