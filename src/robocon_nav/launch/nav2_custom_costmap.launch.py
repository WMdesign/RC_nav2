import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    nav_pkg = get_package_share_directory('robocon_nav')
    nav2_bringup_pkg = get_package_share_directory('nav2_bringup')

    map_file = os.path.join(nav_pkg, 'maps', 'robocon_field.yaml')
    params_file = os.path.join(nav_pkg, 'config', 'nav2_params_custom_costmap.yaml')

    return LaunchDescription([
        # 1. 发布 2027 障碍赛先验地图
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'yaml_filename': map_file,
            }],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': ['map_server'],
            }],
        ),

        # 2. 启动 Nav2 规划/控制/代价地图/行为树（不启动 AMCL，直接用 map->odom）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_pkg, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'autostart': 'true',
                'params_file': params_file,
            }.items(),
        ),
    ])
