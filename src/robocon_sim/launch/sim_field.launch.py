import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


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

    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')
    z_pose = LaunchConfiguration('z_pose', default='0.05')
    yaw_pose = LaunchConfiguration('yaw_pose', default='0.0')
    gui = LaunchConfiguration('gui', default='true')

    return LaunchDescription([
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', resource_path),

        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument('z_pose', default_value='0.05'),
        DeclareLaunchArgument('yaw_pose', default_value='0.0'),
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

        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            output='screen',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'robocon_dog_proxy',
                '-x', x_pose,
                '-y', y_pose,
                '-z', z_pose,
                '-Y', yaw_pose, '-spawn_service_timeout', '60',
            ],
        ),

        # 临时提供无漂移定位真值 (map -> odom)，后期替换为感知队友的 3D SLAM 重定位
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
