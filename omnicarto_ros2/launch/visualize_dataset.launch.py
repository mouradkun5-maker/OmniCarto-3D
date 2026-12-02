"""One-click interactive RViz2 / Foxglove visualization replay launch for OmniCarto-3D.

Usage examples:
  # 1. Mapping visualization with RViz2
  ros2 launch omnicarto_ros2 visualize_dataset.launch.py \
      bag_path:=/data/m2dgr_street_01 \
      config_file:=/ws/config/datasets/m2dgr.yaml \
      mode:=mapping rate:=1.0

  # 2. Pure localization visualization with frozen `.omap` + optional GT TUM overlay
  ros2 launch omnicarto_ros2 visualize_dataset.launch.py \
      bag_path:=/data/m2dgr_street_01 \
      config_file:=/ws/config/datasets/m2dgr.yaml \
      mode:=localization \
      map_path:=/data/street_01.omap \
      gt_tum_path:=/data/street_01_gt.tum \
      enable_foxglove:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def _build_runtime_actions(context, *args, **kwargs):
    pkg_share = get_package_share_directory("omnicarto_ros2")

    bag_path = os.path.expanduser(LaunchConfiguration("bag_path").perform(context))
    config_file = os.path.expanduser(LaunchConfiguration("config_file").perform(context))
    mode_raw = LaunchConfiguration("mode").perform(context).strip().lower()
    map_path = os.path.expanduser(LaunchConfiguration("map_path").perform(context))
    gt_tum_path = os.path.expanduser(LaunchConfiguration("gt_tum_path").perform(context))
    rate = LaunchConfiguration("rate").perform(context)
    enable_rviz = LaunchConfiguration("enable_rviz").perform(context).strip().lower() in (
        "true",
        "1",
        "yes",
    )
    enable_foxglove = LaunchConfiguration("enable_foxglove").perform(context).strip().lower() in (
        "true",
        "1",
        "yes",
    )

    initial_mode = (
        "PURE_LOCALIZATION"
        if mode_raw in ("localization", "pure_localization", "loc")
        else "MAPPING"
    )

    actions = []

    # 1. OmniCarto LifecycleNode (auto configure -> activate via `autostart:=true`, sim time ON)
    omnicarto_node = LifecycleNode(
        package="omnicarto_ros2",
        executable="omnicarto_node",
        name="omnicarto_node",
        namespace="",
        output="screen",
        parameters=[
            {
                "config_path": config_file,
                "initial_mode": initial_mode,
                "omap_path": map_path,
                "publish_odom_tf": True,
                "autostart": True,
                "use_sim_time": True,
            }
        ],
    )
    actions.append(omnicarto_node)

    # 2. Optional Ground-Truth TUM Path overlay (`/omnicarto/ground_truth_path`)
    if gt_tum_path:
        gt_node = Node(
            package="omnicarto_ros2",
            executable="ground_truth_path_node.py",
            name="omnicarto_gt_path_publisher",
            output="screen",
            parameters=[
                {
                    "tum_path": gt_tum_path,
                    "frame_id": "map",
                    "use_sim_time": True,
                }
            ],
        )
        actions.append(gt_node)

    # 3. Optional RViz2 with upgraded Mapping + Pure-Localization preset layout
    if enable_rviz:
        rviz_cfg = os.path.join(pkg_share, "rviz", "omnicarto.rviz")
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="omnicarto_rviz2",
                arguments=["-d", rviz_cfg],
                parameters=[{"use_sim_time": True}],
                output="screen",
            )
        )

    # 4. Optional Foxglove Bridge (WebSocket port 8765 for Foxglove Studio live inspection)
    if enable_foxglove:
        actions.append(
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                parameters=[{"port": 8765, "use_sim_time": True}],
                output="screen",
            )
        )

    # 5. Delayed `ros2 bag play --clock --rate <rate>` with conflicting `/tf` remapped away
    if bag_path:
        bag_play_cmd = [
            "ros2",
            "bag",
            "play",
            bag_path,
            "--clock",
            "--rate",
            str(rate),
            "--remap",
            "/tf:=/bag_tf_ignored",
        ]
        actions.append(
            TimerAction(
                period=1.5,
                actions=[
                    ExecuteProcess(
                        cmd=bag_play_cmd,
                        output="screen",
                    )
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bag_path",
                default_value="",
                description="Path to ROS 2 bag directory or MCAP file to replay",
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value="",
                description="Path to OmniCarto-3D YAML config file",
            ),
            DeclareLaunchArgument(
                "mode",
                default_value="mapping",
                description="Operating mode: mapping | localization",
            ),
            DeclareLaunchArgument(
                "map_path",
                default_value="",
                description="Frozen `.omap` file path (required when mode:=localization)",
            ),
            DeclareLaunchArgument(
                "gt_tum_path",
                default_value="",
                description="Optional ground-truth TUM trajectory file for live RViz2 overlay",
            ),
            DeclareLaunchArgument(
                "rate",
                default_value="1.0",
                description="ros2 bag play playback speed multiplier",
            ),
            DeclareLaunchArgument(
                "enable_rviz",
                default_value="true",
                description="Launch RViz2 with OmniCarto-3D preset layout",
            ),
            DeclareLaunchArgument(
                "enable_foxglove",
                default_value="false",
                description="Launch foxglove_bridge WebSocket server on port 8765",
            ),
            OpaqueFunction(function=_build_runtime_actions),
        ]
    )
