#!/usr/bin/python3
"""Lightweight ROS 2 node publishing a TUM ground-truth trajectory as `/omnicarto/ground_truth_path`."""

import os
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


class GroundTruthPathNode(Node):
    def __init__(self):
        super().__init__("omnicarto_gt_path_publisher")
        self.declare_parameter("tum_path", "")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("stride", 1)

        tum_path = self.get_parameter("tum_path").get_parameter_value().string_value
        frame_id = self.get_parameter("frame_id").get_parameter_value().string_value
        stride = max(1, int(self.get_parameter("stride").get_parameter_value().integer_value))

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub = self.create_publisher(Path, "/omnicarto/ground_truth_path", qos)
        self.path_msg = self._load_tum(tum_path, frame_id, stride)
        if self.path_msg is not None:
            self.pub.publish(self.path_msg)
            self.timer = self.create_timer(2.0, self._republish)
            self.get_logger().info(
                f"Published {len(self.path_msg.poses)} ground-truth poses from '{tum_path}'."
            )
        else:
            self.get_logger().warn(f"Ground-truth TUM file not found or empty: '{tum_path}'.")

    def _load_tum(self, tum_path: str, frame_id: str, stride: int):
        if not tum_path or not os.path.isfile(tum_path):
            return None
        path = Path()
        path.header.frame_id = frame_id
        idx = 0
        with open(tum_path, "r", encoding="utf-8") as f:
            for line in f:
                s = line.strip()
                if not s or s.startswith("#"):
                    continue
                parts = s.split()
                if len(parts) < 8:
                    continue
                if idx % stride == 0:
                    ts = float(parts[0])
                    sec = int(ts)
                    nsec = int(round((ts - sec) * 1e9))
                    ps = PoseStamped()
                    ps.header.frame_id = frame_id
                    ps.header.stamp.sec = sec
                    ps.header.stamp.nanosec = max(0, min(999_999_999, nsec))
                    ps.pose.position.x = float(parts[1])
                    ps.pose.position.y = float(parts[2])
                    ps.pose.position.z = float(parts[3])
                    ps.pose.orientation.x = float(parts[4])
                    ps.pose.orientation.y = float(parts[5])
                    ps.pose.orientation.z = float(parts[6])
                    ps.pose.orientation.w = float(parts[7])
                    path.poses.append(ps)
                idx += 1
        if not path.poses:
            return None
        path.header.stamp = path.poses[-1].header.stamp
        return path

    def _republish(self):
        if self.path_msg is not None:
            self.pub.publish(self.path_msg)


def main():
    rclpy.init()
    node = GroundTruthPathNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
