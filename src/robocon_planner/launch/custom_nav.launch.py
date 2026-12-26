import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _create_mission_manager_node(context, *args, **kwargs):
    planner_pkg = get_package_share_directory('robocon_planner')
    wf = LaunchConfiguration('waypoints_file').perform(context)
    mission_yaml = wf if os.path.isabs(wf) else os.path.join(planner_pkg, 'config', wf)

    use_sim_time_bool = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    mission_auto_start_bool = ParameterValue(
        LaunchConfiguration('mission_auto_start'), value_type=bool)
    proxy_mode_bool = ParameterValue(LaunchConfiguration('proxy_mode'), value_type=bool)

    return [
        Node(
            package='robocon_planner',
            executable='mission_manager_node',
            name='mission_manager_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_mission')),
            parameters=[{
                'use_sim_time': use_sim_time_bool,
                'mission_yaml': mission_yaml,
                'auto_start': mission_auto_start_bool,
                'proxy_mode': proxy_mode_bool,
            }],
        )
    ]


def generate_launch_description():
    planner_pkg = get_package_share_directory('robocon_planner')
    nav_pkg = get_package_share_directory('robocon_nav')

    params_file = os.path.join(planner_pkg, 'config', 'custom_nav_params.yaml')
    static_map_yaml = os.path.join(nav_pkg, 'maps', 'robocon_field.yaml')
    lethal_prior_yaml = os.path.join(nav_pkg, 'maps', 'field_lethal_prior.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_amcl = LaunchConfiguration('use_amcl')
    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'use_amcl',
            default_value='false',
            description='Launch map_server + amcl localization nodes if true',
        ),
        DeclareLaunchArgument(
            'enable_mission',
            default_value='true',
            description='Launch mission_manager_node if true',
        ),
        DeclareLaunchArgument(
            'mission_auto_start',
            default_value='false',
            description='Auto-start mission after startup grace period',
        ),
        DeclareLaunchArgument(
            'waypoints_file',
            default_value='mission_waypoints.yaml',
            description='Mission YAML filename under config/ or absolute path',
        ),
        DeclareLaunchArgument(
            'proxy_mode',
            default_value='false',
            description='Skip 3D obstacle segments (proxy_skip: true) for wheeled proxy rehearsal',
        ),

        # 可选仿真纯定位模块（仅 map_server + amcl，不启动任何 Nav2 规划/控制节点）
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            condition=IfCondition(use_amcl),
            parameters=[{
                'use_sim_time': use_sim_time_bool,
                'yaml_filename': static_map_yaml,
            }],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            condition=IfCondition(use_amcl),
            parameters=[
                params_file,
                {'use_sim_time': use_sim_time_bool},
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            condition=IfCondition(use_amcl),
            parameters=[{
                'use_sim_time': use_sim_time_bool,
                'autostart': True,
                'node_names': ['map_server', 'amcl'],
            }],
        ),

        # 全自研导航核心链路（始终启动）
        Node(
            package='robocon_nav',
            executable='elevation_costmap_node',
            name='elevation_costmap_node',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time_bool,
                    'lethal_prior_yaml': lethal_prior_yaml,
                },
            ],
        ),
        Node(
            package='robocon_planner',
            executable='global_planner_node',
            name='global_planner_node',
            output='screen',
            parameters=[
                params_file,
                {'use_sim_time': use_sim_time_bool},
            ],
        ),
        Node(
            package='robocon_planner',
            executable='path_follower_node',
            name='path_follower_node',
            output='screen',
            parameters=[
                params_file,
                {'use_sim_time': use_sim_time_bool},
            ],
        ),
        OpaqueFunction(function=_create_mission_manager_node),
    ])
