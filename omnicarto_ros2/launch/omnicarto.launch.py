import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    pkg_share = get_package_share_directory("omnicarto_ros2")

    platform_arg = DeclareLaunchArgument(
        "platform",
        default_value="ugv_diff",
        description="Platform template name in config/ (uav | ugv_diff | legged | handheld_rtk)",
    )
    config_path_arg = DeclareLaunchArgument(
        "config_path",
        default_value="",
        description="Optional explicit path to a YAML config file (overrides `platform`)",
    )
    mode_arg = DeclareLaunchArgument(
        "mode",
        default_value="MAPPING",
        description="Initial operating mode: MAPPING or PURE_LOCALIZATION",
    )
    omap_path_arg = DeclareLaunchArgument(
        "omap_path",
        default_value="",
        description="Path to frozen `.omap` map file when mode:=PURE_LOCALIZATION",
    )
    publish_odom_tf_arg = DeclareLaunchArgument(
        "publish_odom_tf",
        default_value="true",
        description="Whether OmniCartoNode broadcasts the `odom -> base_link` TF transform",
    )
    autostart_arg = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically transition LifecycleNode through configure -> activate",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="Launch RViz2 with preset OmniCarto-3D diagnostic layout",
    )
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use /clock simulation time",
    )

    default_cfg = PathJoinSubstitution(
        [pkg_share, "config", [LaunchConfiguration("platform"), ".yaml"]]
    )

    omnicarto_lifecycle_node = LifecycleNode(
        package="omnicarto_ros2",
        executable="omnicarto_node",
        name="omnicarto_node",
        namespace="",
        output="screen",
        parameters=[
            {
                "config_path": default_cfg,
                "initial_mode": LaunchConfiguration("mode"),
                "omap_path": LaunchConfiguration("omap_path"),
                "publish_odom_tf": LaunchConfiguration("publish_odom_tf"),
                "autostart": LaunchConfiguration("autostart"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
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

    return LaunchDescription(
        [
            platform_arg,
            config_path_arg,
            mode_arg,
            omap_path_arg,
            publish_odom_tf_arg,
            autostart_arg,
            use_rviz_arg,
            use_sim_time_arg,
            omnicarto_lifecycle_node,
            rviz_node,
        ]
    )
