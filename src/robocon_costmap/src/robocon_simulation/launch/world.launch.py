from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from pathlib import Path


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot", default_value="false"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(Path(__file__).with_name("simulation.launch.py"))
                ),
                launch_arguments={"robot": LaunchConfiguration("robot")}.items(),
            ),
        ]
    )
