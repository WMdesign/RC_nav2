from ament_index_python.packages import get_package_share_path, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import math
import yaml


def start(context, share):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    mode = arg("mode")
    profile = arg("profile")
    o08 = profile == "optimized_o08"
    o09 = profile == "optimized_o09"
    o07 = o09 or o08 or profile == "optimized_o07"
    optimized = o07 or profile == "optimized"
    if arg("outward_offset") and not o08:
        raise ValueError("outward_offset 仅供 optimized_o08 仿真")
    view = "inflation" if profile != "current" else arg("view")
    folder = share / "maps" / ("optimized_o07" if o08 or o09 else profile)
    params = yaml.safe_load(open(arg("params"), encoding="utf8"))["traversability_node"][
        "ros__parameters"
    ]
    params.setdefault("raw_topic", "/robocon/global_costmap_raw")
    params.setdefault("cost_topic", "/robocon/global_costmap")
    for key in ("input_layer", "input_topic", "output_topic", "raw_topic", "cost_topic"):
        if arg(key):
            params[key] = arg(key)
    if mode == "external" and arg("qos") == "sensor":
        params.update(input_reliable=False, input_transient_local=False)
    if optimized:
        cfg = yaml.safe_load((share / "config/optimized.yaml").read_text())
        generated = yaml.safe_load((folder / "parameters.yaml").read_text())
        source_geometry = generated["base_map_geometry" if o07 else "map_geometry"]
        if cfg["map_geometry"] != source_geometry or cfg["boundary"] != generated["boundary"]:
            raise ValueError("地图参数发生变化，请用 generate.py 重新生成地图，O07 还需执行 expand_o07.py")
        params.update(cfg["inflation"])
        if o07:
            extra = yaml.safe_load((share / "config/optimized_o07.yaml").read_text())
            geo = generated["map_geometry"]
            if (geo["resolution"] != source_geometry["resolution"] or
                    any(geo["padding_" + k] != extra["padding_m"]
                        for k in ("left", "right", "bottom", "top"))):
                raise ValueError("请用 expand_o07.py 重新扩图")
            params.update(extra["inflation"])
            if o08 or o09:
                experiment = yaml.safe_load((share / "config" / (profile + ".yaml")).read_text())
                d = float(arg("outward_offset") or experiment["boundary"]["outward_offset"])
                margin = min(geo["padding_" + k] for k in ("left", "right", "bottom", "top"))
                if o09:
                    # 由 F0 到画布边缘的距离推算裁剪量，不能把外移量加两次。
                    pad = experiment["padding_m"]
                    cut = (margin - pad) / geo["resolution"]
                    if not math.isfinite(cut) or cut <= 0 or abs(cut - round(cut)) > 1e-8:
                        raise ValueError("O09 要求正整数格对称裁剪")
                    params["output_crop_cells"] = round(cut)
                    margin = pad
                if not math.isfinite(d) or d < 0 or d > margin - geo["resolution"]:
                    raise ValueError("outward_offset 必须有限、非负且至少保留一格场外种子")
                params["boundary.outward_offset"] = d
        params.update(r07_enabled=True, r07_field=str(folder / "field.yaml"))
        if arg("debug"):
            params["r07_debug"] = arg("debug") == "true"
    elif view == "inflation":
        path = (
            share / "config/r07_baseline.yaml" if profile == "baseline" else arg("inflation_params")
        )
        with open(path, encoding="utf8") as config:
            cfg = yaml.safe_load(config)
        params.update(
            r07_enabled=True,
            r07_field=arg("field"),
            soft_radius_m=float(cfg["soft_radius_m"]),
            soft_decay_per_m=float(cfg["soft_decay_per_m"]),
            r07_debug=cfg["r07_debug"] if not arg("debug") else arg("debug") == "true",
        )
    nodes = [
        Node(
            package="robocon_costmap",
            executable="traversability_node",
            parameters=[params],
            output="screen",
        )
    ]
    if mode != "external":
        path = (
            str(folder / "elevation.yaml")
            if optimized
            else (str(share / "maps/elevation.yaml") if mode == "real" else "")
        )
        nodes.append(
            Node(
                package="robocon_costmap",
                executable="static_map.py",
                parameters=[{"map_yaml": path, "topic": params["input_topic"]}],
                output="screen",
            )
        )
    if optimized:
        view = "optimized_raw" if arg("raw_view") == "true" else "optimized"
    if arg("rviz") == "true":
        # Humble 退出时回调组晚于插件析构。只对 RViz 保持显示库加载至进程结束。
        plugin = get_package_prefix("grid_map_rviz_plugin") + "/lib/libgrid_map_rviz_plugin.so"
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                additional_env={"LD_PRELOAD": plugin},
                arguments=["-d", str(share / "rviz" / (view + ".rviz"))],
                remappings=[
                    ("/robocon/traversability_map", params["output_topic"]),
                    ("/robocon/global_costmap", params["cost_topic"]),
                ],
                output="screen",
            )
        )
    return nodes


def generate_launch_description():
    share = get_package_share_path("robocon_costmap")
    return LaunchDescription(
        [
            DeclareLaunchArgument("outward_offset", default_value=""),
            DeclareLaunchArgument("raw_view", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument(
                "profile", default_value="current", choices=["current", "baseline", "optimized", "optimized_o07", "optimized_o08", "optimized_o09"]
            ),
            DeclareLaunchArgument(
                "mode", default_value="real", choices=["real", "demo", "external"]
            ),
            DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument(
                "view", default_value="map", choices=["map", "flat", "cost", "inflation"]
            ),
            DeclareLaunchArgument("field", default_value=str(share / "config/field_r07.yaml")),
            DeclareLaunchArgument(
                "inflation_params", default_value=str(share / "config/inflation.yaml")
            ),
            DeclareLaunchArgument("debug", default_value="", choices=["", "true", "false"]),
            DeclareLaunchArgument("qos", default_value="config", choices=["config", "sensor"]),
            DeclareLaunchArgument("params", default_value=str(share / "config/baseline.yaml")),
            *[
                DeclareLaunchArgument(k, default_value="")
                for k in ("input_layer", "input_topic", "output_topic", "raw_topic", "cost_topic")
            ],
            OpaqueFunction(function=start, args=[share]),
        ]
    )
