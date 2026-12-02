"""One-click ROS 2 launch starting BOTH `omnicarto_node` AND OmniCarto Studio Web Gateway.

Usage:
  ros2 launch omnicarto_ros2 omnicarto_studio.launch.py \
      config_path:=/path/to/config.yaml \
      mode:=MAPPING \
      port:=8080
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode


def _resolve_repo_root() -> str:
    # Works whether launched from source tree or colcon install space
    here = os.path.abspath(__file__)
    for parent in [os.path.dirname(here)] + [
        os.path.abspath(os.path.join(os.path.dirname(here), *([".."] * i)))
        for i in range(1, 6)
    ]:
        if os.path.isfile(os.path.join(parent, "omnicarto_web", "run_studio.sh")):
            return parent
    return os.getcwd()


def _build_actions(context, *args, **kwargs):
    config_path = os.path.expanduser(LaunchConfiguration("config_path").perform(context).strip())
    mode = LaunchConfiguration("mode").perform(context).strip().upper()
    map_path = os.path.expanduser(LaunchConfiguration("map_path").perform(context).strip())
    omap_path = os.path.expanduser(LaunchConfiguration("omap_path").perform(context).strip())
    resolved_map_path = map_path or omap_path
    port = LaunchConfiguration("port").perform(context).strip()
    data_roots = LaunchConfiguration("data_roots").perform(context).strip()
    autostart = LaunchConfiguration("autostart").perform(context).strip().lower() in (
        "true",
        "1",
        "yes",
    )
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).strip().lower() in (
        "true",
        "1",
        "yes",
    )

    actions = [
        LifecycleNode(
            package="omnicarto_ros2",
            executable="omnicarto_node",
            name="omnicarto_node",
            namespace="",
            output="screen",
            parameters=[
                {
                    "config_path": config_path,
                    "initial_mode": mode,
                    "omap_path": resolved_map_path,
                    "publish_odom_tf": True,
                    "autostart": autostart,
                    "use_sim_time": use_sim_time,
                }
            ],
        )
    ]

    repo_root = _resolve_repo_root()
    studio_script = os.path.join(repo_root, "omnicarto_web", "run_studio.sh")
    cmd = ["bash", studio_script, "--host", "0.0.0.0", "--port", port]
    if data_roots:
        cmd.extend(["--data-roots", data_roots])

    actions.append(ExecuteProcess(cmd=cmd, output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_path",
                default_value="",
                description="OmniCarto-3D single-file YAML config path",
            ),
            DeclareLaunchArgument(
                "mode",
                default_value="MAPPING",
                description="Initial mode: MAPPING | PURE_LOCALIZATION",
            ),
            DeclareLaunchArgument(
                "map_path",
                default_value="",
                description="Prior .omap path when mode:=PURE_LOCALIZATION",
            ),
            DeclareLaunchArgument(
                "omap_path",
                default_value="",
                description="Alias for `map_path` (compatible with omnicarto.launch.py)",
            ),
            DeclareLaunchArgument(
                "port",
                default_value="8080",
                description="HTTP/WebSocket port for OmniCarto Studio",
            ),
            DeclareLaunchArgument(
                "data_roots",
                default_value="",
                description="Optional colon-separated OMNICARTO_DATA_ROOTS whitelist",
            ),
            DeclareLaunchArgument(
                "autostart",
                default_value="true",
                description="Automatically transition omnicarto_node to active",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulated /clock time (set true when replaying ros2 bag play --clock)",
            ),
            OpaqueFunction(function=_build_actions),
        ]
    )
