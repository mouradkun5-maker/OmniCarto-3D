import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def _build_nodes(context, *args, **kwargs):
    pkg_share = get_package_share_directory("omnicarto_ros2")

    platform = LaunchConfiguration("platform").perform(context).strip()
    config_path = os.path.expanduser(LaunchConfiguration("config_path").perform(context).strip())
    if not config_path:
        config_path = os.path.join(pkg_share, "config", f"{platform}.yaml")

    omap_path = os.path.expanduser(LaunchConfiguration("omap_path").perform(context).strip())
    map_path = os.path.expanduser(LaunchConfiguration("map_path").perform(context).strip())
    resolved_omap = omap_path or map_path

    mode = LaunchConfiguration("mode").perform(context).strip().upper()
    publish_odom_tf = LaunchConfiguration("publish_odom_tf").perform(context).strip().lower() in (
        "true",
        "1",
        "yes",
    )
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

    omnicarto_lifecycle_node = LifecycleNode(
        package="omnicarto_ros2",
        executable="omnicarto_node",
        name="omnicarto_node",
        namespace="",
        output="screen",
        parameters=[
            {
                "config_path": config_path,
                "initial_mode": mode,
                "omap_path": resolved_omap,
                "publish_odom_tf": publish_odom_tf,
                "autostart": autostart,
                "use_sim_time": use_sim_time,
            }
        ],
    )

    rviz_config_file = os.path.join(pkg_share, "rviz", "omnicarto.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="omnicarto_rviz2",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        output="screen",
    )

    return [omnicarto_lifecycle_node, rviz_node]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "platform",
                default_value="ugv_diff",
                description="Platform template name in config/ (uav | ugv_diff | legged | handheld_rtk)",
            ),
            DeclareLaunchArgument(
                "config_path",
                default_value="",
                description="Optional explicit path to a YAML config file (overrides `platform`)",
            ),
            DeclareLaunchArgument(
                "mode",
                default_value="MAPPING",
                description="Initial operating mode: MAPPING or PURE_LOCALIZATION",
            ),
            DeclareLaunchArgument(
                "omap_path",
                default_value="",
                description="Path to frozen `.omap` map file when mode:=PURE_LOCALIZATION",
            ),
            DeclareLaunchArgument(
                "map_path",
                default_value="",
                description="Alias for `omap_path` (compatible with omnicarto_studio.launch.py)",
            ),
            DeclareLaunchArgument(
                "publish_odom_tf",
                default_value="true",
                description="Whether OmniCartoNode broadcasts the `odom -> base_link` TF transform",
            ),
            DeclareLaunchArgument(
                "autostart",
                default_value="true",
                description="Automatically transition LifecycleNode through configure -> activate",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="false",
                description="Launch RViz2 with preset OmniCarto-3D diagnostic layout",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use /clock simulation time",
            ),
            OpaqueFunction(function=_build_nodes),
        ]
    )
