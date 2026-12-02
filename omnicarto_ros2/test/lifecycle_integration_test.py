#!/usr/bin/python3
"""Live ROS 2 LifecycleNode & Service integration test for `omnicarto_node`.

Verifies end-to-end against a real `omnicarto_node` OS process:
  1. `ros2 lifecycle set /omnicarto_node configure` -> `inactive`
  2. `ros2 lifecycle set /omnicarto_node activate`  -> `active`
  3. Live multi-sensor bag replay into `omnicarto_node`:
     - `/tf` continuously publishes `map -> odom` and `odom -> base_link` with strictly
       monotonic (non-regressing) timestamps;
     - `/omnicarto/health_diagnostics` publishes valid `visualization_msgs/msg/MarkerArray`;
  4. Live ROS 2 Service calls:
     - `/omnicarto/save_map` (exports `.omap` + `.pcd`, both non-empty on disk);
     - `/omnicarto/switch_mode` (`MAPPING` -> `PURE_LOCALIZATION`);
     - `/omnicarto/trigger_relocalization` (live relocalization trigger + continued tracking);
  5. `ros2 lifecycle set /omnicarto_node deactivate` -> `cleanup` -> `shutdown` + clean exit
     with returncode == 0 (zero segfaults, zero deadlocks).
"""

import argparse
import glob
import os
import signal
import sqlite3
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from omnicarto_ros2.srv import SaveMap, SwitchMode, TriggerRelocalization


def stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class IntegrationHarnessNode(Node):
    def __init__(self):
        super().__init__("omnicarto_lifecycle_test_harness")

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )
        self.imu_pub = self.create_publisher(Imu, "/synth/imu", sensor_qos)
        self.odom_pub = self.create_publisher(Odometry, "/synth/wheel_odom", sensor_qos)
        self.pc2_pub = self.create_publisher(PointCloud2, "/synth/lidar_points", sensor_qos)

        self.lock = threading.Lock()
        self.map_to_odom_stamps = []
        self.odom_to_base_stamps = []
        self.tf_regressions = []
        self.health_diag_count = 0
        self.health_marker_total = 0

        self.tf_sub = self.create_subscription(TFMessage, "/tf", self._on_tf, 100)
        self.diag_sub = self.create_subscription(
            MarkerArray, "/omnicarto/health_diagnostics", self._on_diag, 20
        )

        self.save_cli = self.create_client(SaveMap, "/omnicarto/save_map")
        self.switch_cli = self.create_client(SwitchMode, "/omnicarto/switch_mode")
        self.reloc_cli = self.create_client(
            TriggerRelocalization, "/omnicarto/trigger_relocalization"
        )

    def _on_tf(self, msg: TFMessage):
        with self.lock:
            for t in msg.transforms:
                parent = t.header.frame_id.lstrip("/")
                child = t.child_frame_id.lstrip("/")
                ts = stamp_to_ns(t.header.stamp)
                if parent == "map" and child == "odom":
                    if self.map_to_odom_stamps and ts < self.map_to_odom_stamps[-1]:
                        self.tf_regressions.append(
                            f"map->odom regressed: {ts} < {self.map_to_odom_stamps[-1]}"
                        )
                    self.map_to_odom_stamps.append(ts)
                elif parent == "odom" and child == "base_link":
                    if self.odom_to_base_stamps and ts < self.odom_to_base_stamps[-1]:
                        self.tf_regressions.append(
                            f"odom->base_link regressed: {ts} < {self.odom_to_base_stamps[-1]}"
                        )
                    self.odom_to_base_stamps.append(ts)

    def _on_diag(self, msg: MarkerArray):
        with self.lock:
            self.health_diag_count += 1
            self.health_marker_total += len(msg.markers)


def run_ros2_lifecycle_cmd(args_list, env, timeout=15.0) -> str:
    cmd = ["ros2", "lifecycle"] + args_list
    res = subprocess.run(
        cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=timeout
    )
    if res.returncode != 0:
        raise RuntimeError(f"Command {' '.join(cmd)} failed ({res.returncode}):\n{res.stdout}")
    return res.stdout.strip()


def call_service_sync(harness: IntegrationHarnessNode, client, req, timeout_sec=15.0):
    if not client.wait_for_service(timeout_sec=timeout_sec):
        raise RuntimeError(f"Service {client.srv_name} not available within {timeout_sec}s")
    fut = client.call_async(req)
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        if fut.done():
            return fut.result()
        time.sleep(0.02)
    raise TimeoutError(f"Service call to {client.srv_name} timed out after {timeout_sec}s")


def load_bag_messages(bag_dir: str):
    db_files = sorted(glob.glob(os.path.join(bag_dir, "*.db3")))
    if not db_files:
        raise RuntimeError(f"No .db3 file found in {bag_dir}")
    conn = sqlite3.connect(db_files[0])
    cur = conn.cursor()
    cur.execute(
        "SELECT m.timestamp, t.name, m.data "
        "FROM messages m JOIN topics t ON m.topic_id = t.id "
        "ORDER BY m.timestamp ASC, m.id ASC"
    )
    rows = cur.fetchall()
    conn.close()

    decoded = []
    for ts_ns, topic, blob in rows:
        raw = bytes(blob)
        if topic == "/synth/imu":
            decoded.append((ts_ns, topic, deserialize_message(raw, Imu)))
        elif topic == "/synth/wheel_odom":
            decoded.append((ts_ns, topic, deserialize_message(raw, Odometry)))
        elif topic == "/synth/lidar_points":
            decoded.append((ts_ns, topic, deserialize_message(raw, PointCloud2)))
    return decoded


def stream_bag_slice(harness: IntegrationHarnessNode, messages, start_idx: int, end_idx: int):
    prev_ts = None
    for idx in range(start_idx, end_idx):
        ts_ns, topic, msg = messages[idx]
        if prev_ts is not None and ts_ns > prev_ts:
            # Play at ~2.5x realtime so DDS subscribers process smoothly without packet drops
            dt_wall = min(0.02, (ts_ns - prev_ts) * 1e-9 / 2.5)
            if dt_wall > 0.0005:
                time.sleep(dt_wall)
        prev_ts = ts_ns
        if topic == "/synth/imu":
            harness.imu_pub.publish(msg)
        elif topic == "/synth/wheel_odom":
            harness.odom_pub.publish(msg)
        elif topic == "/synth/lidar_points":
            harness.pc2_pub.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--node-bin", required=True)
    parser.add_argument("--bag-dir", required=True)
    parser.add_argument("--config-yaml", required=True)
    parser.add_argument("--work-dir", required=True)
    args = parser.parse_args()

    env = os.environ.copy()
    env.setdefault("ROS_DOMAIN_ID", "89")

    print("=== [Lifecycle 1/6] Launching omnicarto_node (autostart=false) ===", flush=True)
    node_proc = subprocess.Popen(
        [
            args.node_bin,
            "--ros-args",
            "-p",
            f"config_path:={args.config_yaml}",
            "-p",
            "autostart:=false",
        ],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )

    rclpy.init()
    harness = IntegrationHarnessNode()
    exec_thread_stop = threading.Event()
    executor = SingleThreadedExecutor()
    executor.add_node(harness)

    def spin_worker():
        while not exec_thread_stop.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.02)

    spinner = threading.Thread(target=spin_worker, daemon=True)
    spinner.start()

    try:
        # Wait for `/omnicarto_node` lifecycle services to appear
        deadline = time.monotonic() + 15.0
        state_out = ""
        while time.monotonic() < deadline:
            if node_proc.poll() is not None:
                out, _ = node_proc.communicate(timeout=2)
                raise RuntimeError(f"omnicarto_node exited prematurely:\n{out}")
            try:
                state_out = run_ros2_lifecycle_cmd(["get", "/omnicarto_node"], env, timeout=5.0)
                if "unconfigured" in state_out.lower():
                    break
            except Exception:
                time.sleep(0.25)
        assert "unconfigured" in state_out.lower(), f"Expected unconfigured, got: {state_out}"
        print(f"  Initial state verified: {state_out}", flush=True)

        print("=== [Lifecycle 2/6] Transitioning configure -> activate ===", flush=True)
        cfg_out = run_ros2_lifecycle_cmd(["set", "/omnicarto_node", "configure"], env)
        assert "transitioning successful" in cfg_out.lower(), cfg_out
        state_out = run_ros2_lifecycle_cmd(["get", "/omnicarto_node"], env)
        assert "inactive" in state_out.lower(), state_out

        act_out = run_ros2_lifecycle_cmd(["set", "/omnicarto_node", "activate"], env)
        assert "transitioning successful" in act_out.lower(), act_out
        state_out = run_ros2_lifecycle_cmd(["get", "/omnicarto_node"], env)
        assert "active" in state_out.lower(), state_out
        print(f"  Active state verified: {state_out}", flush=True)

        # Allow DDS discovery between publishers and `omnicarto_node` subscriptions
        time.sleep(0.6)

        messages = load_bag_messages(args.bag_dir)
        n_total = len(messages)
        n_map_end = int(n_total * 0.55)
        n_loc_mid = int(n_total * 0.80)

        print(
            f"=== [Lifecycle 3/6] Streaming MAPPING segment (0..{n_map_end}/{n_total}) ===",
            flush=True,
        )
        stream_bag_slice(harness, messages, 0, n_map_end)
        time.sleep(0.4)

        with harness.lock:
            n_mo_map = len(harness.map_to_odom_stamps)
            n_ob_map = len(harness.odom_to_base_stamps)
            n_diag_map = harness.health_diag_count
            regressions = list(harness.tf_regressions)

        assert not regressions, f"TF regressions during MAPPING: {regressions}"
        assert n_mo_map >= 15, f"Expected >= 15 map->odom TFs, got {n_mo_map}"
        assert n_ob_map >= 15, f"Expected >= 15 odom->base_link TFs, got {n_ob_map}"
        assert n_diag_map >= 15, f"Expected >= 15 health_diagnostics msgs, got {n_diag_map}"
        print(
            f"  MAPPING outputs verified: map->odom={n_mo_map}, odom->base_link={n_ob_map}, "
            f"health_diagnostics={n_diag_map}",
            flush=True,
        )

        print("=== [Lifecycle 4/6] Calling /omnicarto/save_map & /omnicarto/switch_mode ===", flush=True)
        omap_out = os.path.join(args.work_dir, "live_saved.omap")
        pcd_out = os.path.join(args.work_dir, "live_saved.pcd")

        save_req = SaveMap.Request()
        save_req.omap_path = omap_out
        save_req.pcd_path = pcd_out
        save_req.run_final_ba = True
        save_req.color_mode = "elevation"
        save_req.voxel_leaf_m = 0.0
        save_resp = call_service_sync(harness, harness.save_cli, save_req)
        assert save_resp.success, f"save_map failed: {save_resp.message}"
        assert save_resp.num_submaps >= 1, f"Expected >=1 submap, got {save_resp.num_submaps}"
        assert save_resp.total_points > 500, f"Expected >500 pts, got {save_resp.total_points}"
        assert os.path.isfile(omap_out) and os.path.getsize(omap_out) > 128
        assert os.path.isfile(pcd_out) and os.path.getsize(pcd_out) > 128
        print(
            f"  save_map succeeded: submaps={save_resp.num_submaps}, points={save_resp.total_points}",
            flush=True,
        )

        sw_req = SwitchMode.Request()
        sw_req.target_mode = "PURE_LOCALIZATION"
        sw_req.omap_path = omap_out
        sw_resp = call_service_sync(harness, harness.switch_cli, sw_req)
        assert sw_resp.success, f"switch_mode failed: {sw_resp.message}"
        assert sw_resp.previous_mode == "MAPPING", sw_resp.previous_mode
        assert sw_resp.current_mode == "PURE_LOCALIZATION", sw_resp.current_mode
        print(
            f"  switch_mode succeeded: {sw_resp.previous_mode} -> {sw_resp.current_mode}",
            flush=True,
        )

        print(
            f"=== [Lifecycle 5/6] Streaming PURE_LOCALIZATION & calling /omnicarto/trigger_relocalization ===",
            flush=True,
        )
        stream_bag_slice(harness, messages, n_map_end, n_loc_mid)
        time.sleep(0.3)

        reloc_req = TriggerRelocalization.Request()
        reloc_req.use_pose_hint = False
        reloc_resp = call_service_sync(harness, harness.reloc_cli, reloc_req)
        assert reloc_resp.success, f"trigger_relocalization failed: {reloc_resp.message}"
        print(f"  trigger_relocalization succeeded: {reloc_resp.message}", flush=True)

        stream_bag_slice(harness, messages, n_loc_mid, n_total)
        time.sleep(0.4)

        with harness.lock:
            n_mo_total = len(harness.map_to_odom_stamps)
            n_ob_total = len(harness.odom_to_base_stamps)
            n_diag_total = harness.health_diag_count
            regressions = list(harness.tf_regressions)
            mo_span_s = (
                (harness.map_to_odom_stamps[-1] - harness.map_to_odom_stamps[0]) * 1e-9
                if len(harness.map_to_odom_stamps) >= 2
                else 0.0
            )

        assert not regressions, f"TF timestamp regression detected: {regressions}"
        assert n_mo_total > n_mo_map + 10, (
            f"Expected PURE_LOCALIZATION to publish >=10 new map->odom TFs "
            f"(before={n_mo_map}, total={n_mo_total})"
        )
        assert n_ob_total > n_ob_map + 10, (
            f"Expected PURE_LOCALIZATION to publish >=10 new odom->base_link TFs "
            f"(before={n_ob_map}, total={n_ob_total})"
        )
        assert n_diag_total > n_diag_map + 10
        print(
            f"  Continuous monotonic TF & diagnostics verified across mode switch: "
            f"map->odom={n_mo_total} (span={mo_span_s:.2f}s, 0 regressions), "
            f"odom->base_link={n_ob_total}, health_diagnostics={n_diag_total}",
            flush=True,
        )

        print("=== [Lifecycle 6/6] Transitioning deactivate -> cleanup -> shutdown ===", flush=True)
        deact_out = run_ros2_lifecycle_cmd(["set", "/omnicarto_node", "deactivate"], env)
        assert "transitioning successful" in deact_out.lower(), deact_out
        state_out = run_ros2_lifecycle_cmd(["get", "/omnicarto_node"], env)
        assert "inactive" in state_out.lower(), state_out

        clean_out = run_ros2_lifecycle_cmd(["set", "/omnicarto_node", "cleanup"], env)
        assert "transitioning successful" in clean_out.lower(), clean_out
        state_out = run_ros2_lifecycle_cmd(["get", "/omnicarto_node"], env)
        assert "unconfigured" in state_out.lower(), state_out

        shut_out = run_ros2_lifecycle_cmd(["set", "/omnicarto_node", "shutdown"], env)
        assert "transitioning successful" in shut_out.lower(), shut_out
        state_out = run_ros2_lifecycle_cmd(["get", "/omnicarto_node"], env)
        assert "finalized" in state_out.lower(), state_out

        # Signal MultiThreadedExecutor to stop spinning and verify clean exit code 0
        node_proc.send_signal(signal.SIGINT)
        node_stdout, _ = node_proc.communicate(timeout=10.0)
        assert node_proc.returncode == 0, (
            f"omnicarto_node exited with non-zero code {node_proc.returncode}:\n{node_stdout}"
        )
        print(
            f"=== [PASS] omnicarto_node completed full lifecycle & services cleanly (exit_code=0)! ===",
            flush=True,
        )

    finally:
        exec_thread_stop.set()
        spinner.join(timeout=2.0)
        harness.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if node_proc.poll() is None:
            node_proc.kill()
            node_proc.wait(timeout=5.0)


if __name__ == "__main__":
    main()
