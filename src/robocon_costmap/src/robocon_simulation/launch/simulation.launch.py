from pathlib import Path
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
import os, yaml, tempfile
from launch.actions import RegisterEventHandler, OpaqueFunction
from launch.event_handlers import OnShutdown


def generate_launch_description():
    p = get_package_share_path("robocon_simulation")
    urdf = p / "robots/diff_robot/fishbot_gazebo.urdf"
    args = dict(gui="true", robot="true", rviz="false", use_sim_time="true")
    args.update(yaml.safe_load((p / "config/spawn.yaml").read_text()))
    sim = {"use_sim_time": Arg("use_sim_time")}
    # 仅补充初始相机与本地资源路径，原始 world 和物理几何保持原样。
    world = (p / "worlds/ROBOCON2027.world").read_text()
    import xml.etree.ElementTree as ET

    # 显式展开随包模型，避免 Gazebo 先命中用户缓存中的同名空目录。
    for name in ("sun", "ground_plane"):
        model = ET.parse(p / "models" / name / "model.sdf").getroot()[0]
        world = world.replace(
            f"<include><uri>model://{name}</uri></include>", ET.tostring(model, encoding="unicode")
        )
    cam = '<gui><camera name="user_camera"><pose>0 -6 12 0 1.10715 1.570796</pose></camera></gui>'
    with tempfile.NamedTemporaryFile(mode="w", suffix=".world", delete=False) as f:
        f.write(
            world.replace("</world>", cam + "</world>").replace(
                "<uri>meshes/", "<uri>file://" + str(p / "worlds/meshes") + "/"
            )
        )
    return LaunchDescription(
        [
            RegisterEventHandler(
                OnShutdown(
                    on_shutdown=[
                        OpaqueFunction(function=lambda ctx: Path(f.name).unlink(missing_ok=True))
                    ]
                )
            ),
            *[DeclareLaunchArgument(k, default_value=str(v)) for k, v in args.items()],
            SetEnvironmentVariable(
                "GAZEBO_MODEL_PATH", str(p / "models") + ":" + os.getenv("GAZEBO_MODEL_PATH", "")
            ),
            SetEnvironmentVariable(
                "GAZEBO_RESOURCE_PATH",
                str(p / "worlds") + ":" + os.getenv("GAZEBO_RESOURCE_PATH", "/usr/share/gazebo-11"),
            ),
            SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
            ExecuteProcess(
                cmd=[
                    "gzserver",
                    "--verbose",
                    "-s",
                    "libgazebo_ros_init.so",
                    "-s",
                    "libgazebo_ros_factory.so",
                    f.name,
                ],
                output="screen",
            ),
            ExecuteProcess(
                cmd=["gzclient", "--verbose"], condition=IfCondition(Arg("gui")), output="screen"
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                condition=IfCondition(Arg("robot")),
                parameters=[sim, {"robot_description": urdf.read_text()}],
            ),
            Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                condition=IfCondition(Arg("robot")),
                arguments=[
                    "-entity",
                    "diff_robot",
                    "-file",
                    str(urdf),
                    "-x",
                    Arg("x"),
                    "-y",
                    Arg("y"),
                    "-z",
                    Arg("z"),
                    "-Y",
                    Arg("yaw"),
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-f", "odom"],
                parameters=[sim],
                condition=IfCondition(Arg("rviz")),
            ),
        ]
    )
