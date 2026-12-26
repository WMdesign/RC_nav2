import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


# 基准平地出生高度 z0 = 0.05 m；启动区 2 (platform_09) 顶面高度 z_top = 0.36 m，加 0.01 m 防穿模
SPAWN_PRESETS = {
    'start1': ('0.0', '0.0', '0.05', '0.0'),
    'start2': ('-6.20', '-2.00', '0.42', '1.5708'),
    'start2_foot': ('-6.20', '-0.30', '0.05', '1.5708'),
}


def _create_spawn_actions(context, *args, **kwargs):
    zone = LaunchConfiguration('spawn_zone').perform(context).strip()
    if zone not in SPAWN_PRESETS:
        raise RuntimeError(
            f"Unsupported spawn_zone='{zone}'. Valid options: {list(SPAWN_PRESETS.keys())}"
        )

    px, py, pz, pyaw = SPAWN_PRESETS[zone]

    def resolve_override(preset_val, legacy_name, override_name):
        ov = LaunchConfiguration(override_name).perform(context).strip()
        if ov:
            return ov
        lv = LaunchConfiguration(legacy_name).perform(context).strip()
        if lv:
            return lv
        return preset_val

    x = resolve_override(px, 'x_pose', 'spawn_x')
    y = resolve_override(py, 'y_pose', 'spawn_y')
    z = resolve_override(pz, 'z_pose', 'spawn_z')
    yaw = resolve_override(pyaw, 'yaw_pose', 'spawn_yaw')

    return [
        LogInfo(
            msg=(
                f"[sim_field] Spawning robocon_dog_proxy | spawn_zone={zone} | "
                f"pose=({x}, {y}, {z}, yaw={yaw}) | map->odom=identity (planar_move publishes WorldPose)"
            )
        ),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            output='screen',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'robocon_dog_proxy',
                '-x', x,
                '-y', y,
                '-z', z,
                '-Y', yaw,
                '-spawn_service_timeout', '60',
            ],
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('robocon_sim')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    world_dir = os.path.join(pkg_share, 'worlds')
    map_dir = os.path.join(world_dir, 'gazebo_map')
    world_file = os.path.join(map_dir, 'ROBOCON2027_light.world')
    xacro_file = os.path.join(pkg_share, 'urdf', 'robocon_dog_proxy.urdf.xacro')

    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    model_path = f"{world_dir}:{map_dir}:{existing_model_path}".rstrip(':')

    existing_resource_path = os.environ.get('GAZEBO_RESOURCE_PATH', '')
    resource_path = f"{map_dir}:{existing_resource_path}".rstrip(':')

    gui = LaunchConfiguration('gui', default='true')

    return LaunchDescription([
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', resource_path),

        DeclareLaunchArgument(
            'spawn_zone',
            default_value='start1',
            description='Spawn preset: start1 (0,0), start2 (-6.20,-2.00,z=0.42), start2_foot (-6.20,-0.30)',
        ),
        DeclareLaunchArgument('spawn_x', default_value='', description='Optional X override'),
        DeclareLaunchArgument('spawn_y', default_value='', description='Optional Y override'),
        DeclareLaunchArgument('spawn_z', default_value='', description='Optional Z override'),
        DeclareLaunchArgument('spawn_yaw', default_value='', description='Optional Yaw override'),
        DeclareLaunchArgument('x_pose', default_value='', description='Legacy optional X override'),
        DeclareLaunchArgument('y_pose', default_value='', description='Legacy optional Y override'),
        DeclareLaunchArgument('z_pose', default_value='', description='Legacy optional Z override'),
        DeclareLaunchArgument('yaw_pose', default_value='', description='Legacy optional Yaw override'),
        DeclareLaunchArgument('gui', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={'world': world_file, 'gui': gui}.items(),
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'robot_description': Command(['xacro ', xacro_file]),
            }],
        ),

        OpaqueFunction(function=_create_spawn_actions),

        # libgazebo_ros_planar_move 直接以 Gazebo 绝对世界坐标 (WorldPose) 发布 odom -> base_footprint，
        # 因此无论 spawn_zone 位于何处，静态 map -> odom 均须保持恒等变换 (0, 0, 0, 0, 0, 0) 以避免双重偏移。
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='temp_map_to_odom',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'map', '--child-frame-id', 'odom'],
            parameters=[{'use_sim_time': True}],
        ),
    ])
