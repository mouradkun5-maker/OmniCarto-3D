#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "mcap_writer.h"
#include "omnicarto/config/config_loader.h"
#include "omnicarto/io/omap_io.h"
#include "omnicarto/map_builder.h"
#include "omnicarto_ros2/ros_conversions.h"
#include "streaming_event_sorter.h"

namespace {

enum class EventModality : uint8_t {
  kImu = 0,
  kWheelOdom = 1,
  kGnss = 2,
  kLandmark = 3,
  kLidar = 4,
};

struct BagSensorEvent {
  omnicarto::common::Timestamp timestamp_ns{0};
  EventModality modality{EventModality::kImu};
  omnicarto::sensor::ImuData imu;
  omnicarto::sensor::WheelOdomData wheel_odom;
  omnicarto::sensor::GnssData gnss;
  omnicarto::sensor::LandmarkObservation landmark;
  omnicarto::sensor::PointCloudPacket lidar_packet;
};

struct CompactTrajectoryRecord {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  omnicarto::common::Timestamp timestamp_ns{0};
  omnicarto::common::Pose3d T_odom_base{};
  omnicarto::common::Pose3d T_map_base{};
  bool localization_tracked{false};
};

// Lightweight Foxglove/RViz2 visualization MCAP exporter invoked during full-speed replay.
class OfflineVizMcapExporter {
 public:
  bool Open(const std::string& path, bool is_localization, const std::string& map_frame,
            const std::string& odom_frame, const std::string& base_frame) {
    if (!writer_.Open(path)) {
      return false;
    }
    is_localization_ = is_localization;
    map_frame_ = map_frame;
    odom_frame_ = odom_frame;
    base_frame_ = base_frame;
    path_msg_.header.frame_id = map_frame;

    const uint16_t s_tf = writer_.RegisterSchema(
        "tf2_msgs/msg/TFMessage", "ros2msg", omnicarto_tools::SimpleMcapWriter::SchemaTfMessage());
    const uint16_t s_odom = writer_.RegisterSchema(
        "nav_msgs/msg/Odometry", "ros2msg", omnicarto_tools::SimpleMcapWriter::SchemaOdometry());
    const uint16_t s_path = writer_.RegisterSchema(
        "nav_msgs/msg/Path", "ros2msg", omnicarto_tools::SimpleMcapWriter::SchemaPath());
    const uint16_t s_pc2 = writer_.RegisterSchema(
        "sensor_msgs/msg/PointCloud2", "ros2msg",
        omnicarto_tools::SimpleMcapWriter::SchemaPointCloud2());
    const uint16_t s_ma = writer_.RegisterSchema(
        "visualization_msgs/msg/MarkerArray", "ros2msg",
        omnicarto_tools::SimpleMcapWriter::SchemaMarkerArray());

    ch_tf_ = writer_.RegisterChannel(s_tf, "/tf");
    ch_odom_ = writer_.RegisterChannel(s_odom, "/omnicarto/odometry");
    ch_traj_ = writer_.RegisterChannel(s_path, "/omnicarto/trajectory");
    ch_scan_ = writer_.RegisterChannel(s_pc2, "/omnicarto/current_scan");
    ch_map_ = writer_.RegisterChannel(
        s_pc2, is_localization ? "/omnicarto/prior_map" : "/omnicarto/global_map");
    ch_diag_ = writer_.RegisterChannel(s_ma, "/omnicarto/health_diagnostics");
    return true;
  }

  void WritePriorOrGlobalMap(omnicarto::common::Timestamp ts_ns,
                             const omnicarto::io::OmapData& omap,
                             double voxel_leaf_m = 0.35) {
    if (!writer_.is_open() || omap.TotalSubmapPoints() == 0) {
      return;
    }
    auto pc2 = omnicarto_ros2::MakePointCloud2FromOmap(omap, map_frame_, voxel_leaf_m);
    pc2.header.stamp = omnicarto_ros2::TimestampNsToRosTime(ts_ns);
    WriteSerialized(ch_map_, ts_ns, pc2, pc2_ser_);
  }

  void WriteFrame(const omnicarto::SystemStateSnapshot& snap,
                  const omnicarto::sensor::PointCloudPacket* latest_scan,
                  bool rtk_fix_active) {
    if (!writer_.is_open()) {
      return;
    }
    ++frame_counter_;
    const uint64_t ts_u64 = (snap.timestamp_ns > 0) ? static_cast<uint64_t>(snap.timestamp_ns) : 0ULL;

    // 1. `/tf` (every frame)
    tf2_msgs::msg::TFMessage tf_msg;
    tf_msg.transforms.reserve(2);
    tf_msg.transforms.push_back(omnicarto_ros2::MakeTransformStamped(
        snap.timestamp_ns, map_frame_, odom_frame_, snap.T_map_odom));
    tf_msg.transforms.push_back(omnicarto_ros2::MakeTransformStamped(
        snap.timestamp_ns, odom_frame_, base_frame_, snap.T_odom_base));
    WriteSerialized(ch_tf_, ts_u64, tf_msg, tf_ser_);

    // 2. `/omnicarto/odometry` (every frame)
    const auto odom_msg =
        omnicarto_ros2::MakeOdometryMsg(snap, map_frame_, base_frame_, snap.T_map_base);
    WriteSerialized(ch_odom_, ts_u64, odom_msg, odom_ser_);

    // 3. `/omnicarto/trajectory` (decimated every 2 frames to keep MCAP compact)
    geometry_msgs::msg::PoseStamped ps;
    ps.header.stamp = omnicarto_ros2::TimestampNsToRosTime(snap.timestamp_ns);
    ps.header.frame_id = map_frame_;
    ps.pose = omnicarto_ros2::Pose3dToRosPose(snap.T_map_base);
    path_msg_.header = ps.header;
    path_msg_.poses.push_back(std::move(ps));
    if (frame_counter_ % 2 == 1) {
      WriteSerialized(ch_traj_, ts_u64, path_msg_, path_ser_);
    }

    // 4. `/omnicarto/current_scan` (decimated every 2 frames, transformed into map frame)
    if (latest_scan != nullptr && !latest_scan->points.empty() && (frame_counter_ % 2 == 1)) {
      sensor_msgs::msg::PointCloud2 scan_msg = MakePointCloud2FromPacketInMap(
          *latest_scan, snap.timestamp_ns, map_frame_, snap.T_map_base);
      WriteSerialized(ch_scan_, ts_u64, scan_msg, pc2_ser_);
    }

    // 5. `/omnicarto/health_diagnostics` (decimated every 2 frames)
    if (frame_counter_ % 2 == 1) {
      const auto diag_msg =
          omnicarto_ros2::MakeHealthDiagnosticMarkers(snap, map_frame_, rtk_fix_active);
      WriteSerialized(ch_diag_, ts_u64, diag_msg, ma_ser_);
    }
  }

  void Close() { writer_.Close(); }
  uint64_t total_messages() const noexcept { return writer_.total_messages(); }
  bool is_open() const noexcept { return writer_.is_open(); }

 private:
  template <typename MsgT>
  void WriteSerialized(uint16_t channel_id,
                       uint64_t ts_ns,
                       const MsgT& msg,
                       rclcpp::Serialization<MsgT>& ser) {
    rclcpp::SerializedMessage serialized;
    ser.serialize_message(&msg, &serialized);
    const auto& rcl = serialized.get_rcl_serialized_message();
    writer_.WriteMessage(channel_id, ++seq_, ts_ns, ts_ns, rcl.buffer, rcl.buffer_length);
  }

  static sensor_msgs::msg::PointCloud2 MakePointCloud2FromPacketInMap(
      const omnicarto::sensor::PointCloudPacket& pkt,
      omnicarto::common::Timestamp ts_ns,
      const std::string& map_frame,
      const omnicarto::common::Pose3d& T_map_base) {
    // Downsample stride for lightweight viz MCAP (~<= 1600 points/frame)
    const size_t stride = std::max<size_t>(1, pkt.points.size() / 1600);
    std::vector<std::array<float, 4>> pts;
    pts.reserve((pkt.points.size() + stride - 1) / stride);
    for (size_t i = 0; i < pkt.points.size(); i += stride) {
      const auto& p = pkt.points[i];
      if (!p.IsFinite()) {
        continue;
      }
      const Eigen::Vector3d pw = T_map_base * Eigen::Vector3d(p.x, p.y, p.z);
      pts.push_back({static_cast<float>(pw.x()), static_cast<float>(pw.y()),
                     static_cast<float>(pw.z()), p.intensity});
    }

    sensor_msgs::msg::PointCloud2 msg;
    msg.header.stamp = omnicarto_ros2::TimestampNsToRosTime(ts_ns);
    msg.header.frame_id = map_frame;
    msg.height = 1;
    msg.width = static_cast<uint32_t>(pts.size());
    msg.is_bigendian = false;
    msg.is_dense = true;
    msg.point_step = 16;
    msg.row_step = msg.point_step * msg.width;
    msg.fields.resize(4);
    const char* fnames[4] = {"x", "y", "z", "intensity"};
    for (int f = 0; f < 4; ++f) {
      msg.fields[static_cast<size_t>(f)].name = fnames[f];
      msg.fields[static_cast<size_t>(f)].offset = static_cast<uint32_t>(f * 4);
      msg.fields[static_cast<size_t>(f)].datatype = sensor_msgs::msg::PointField::FLOAT32;
      msg.fields[static_cast<size_t>(f)].count = 1;
    }
    msg.data.resize(msg.row_step);
    for (size_t i = 0; i < pts.size(); ++i) {
      std::memcpy(msg.data.data() + i * 16, pts[i].data(), 16);
    }
    return msg;
  }

  omnicarto_tools::SimpleMcapWriter writer_;
  bool is_localization_{false};
  std::string map_frame_{"map"};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_link"};
  uint16_t ch_tf_{0};
  uint16_t ch_odom_{0};
  uint16_t ch_traj_{0};
  uint16_t ch_scan_{0};
  uint16_t ch_map_{0};
  uint16_t ch_diag_{0};
  uint32_t seq_{0};
  uint64_t frame_counter_{0};
  nav_msgs::msg::Path path_msg_;

  rclcpp::Serialization<tf2_msgs::msg::TFMessage> tf_ser_;
  rclcpp::Serialization<nav_msgs::msg::Odometry> odom_ser_;
  rclcpp::Serialization<nav_msgs::msg::Path> path_ser_;
  rclcpp::Serialization<sensor_msgs::msg::PointCloud2> pc2_ser_;
  rclcpp::Serialization<visualization_msgs::msg::MarkerArray> ma_ser_;
};

void PrintUsage(const char* prog) {
  std::cout << "Usage:\n"
            << "  " << prog << " --bag <rosbag2_dir_or_mcap> --config <config.yaml>\n"
            << "      [--mode mapping|localization]\n"
            << "      [--input-omap <prior.omap>]         (required for --mode localization)\n"
            << "      [--output-omap <out.omap>]          (default: output.omap in mapping mode)\n"
            << "      [--output-tum <traj.tum>]           (exports TUM trajectory for evo_ape)\n"
            << "      [--output-pcd <cloud.pcd|.ply>]     (optional colored global cloud export)\n"
            << "      [--export_viz_mcap <viz.mcap>]      (exports lightweight Foxglove MCAP)\n"
            << "      [--output_stats_json <stats.json>]  (exports runtime & health metrics JSON)\n"
            << "      [--sort_window_sec <sec>]           (bounded min-heap window, default: 1.0)\n"
            << "      [--max_pending_tasks <N>]           (offline backpressure cap, default: 6)\n"
            << "      [--no_backpressure]                 (disable deterministic backpressure)\n"
            << "      [--storage-id <sqlite3|mcap>]       (optional, auto-detected by default)\n"
            << "      [--initial-pose <x> <y> <z> <yaw_rad>]\n";
}

bool WriteTumTrajectory(const std::string& path,
                        const std::vector<omnicarto::common::StampedPose>& poses) {
  std::ofstream ofs(path, std::ios::trunc);
  if (!ofs.is_open()) {
    return false;
  }
  ofs << "# timestamp tx ty tz qx qy qz qw\n";
  ofs << std::fixed;
  for (const auto& sp : poses) {
    const double t_sec = omnicarto::common::TimestampToSeconds(sp.timestamp_ns);
    const Eigen::Quaterniond q = omnicarto::common::NormalizeQuaternionSafe(sp.pose.rotation);
    const Eigen::Vector3d& p = sp.pose.translation;
    ofs << std::setprecision(9) << t_sec << " "
        << std::setprecision(6) << p.x() << " " << p.y() << " " << p.z() << " "
        << std::setprecision(8) << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
  }
  return ofs.good();
}

void RenderProgressBar(double fraction,
                       double realtime_factor,
                       uint64_t frames,
                       size_t loops,
                       uint64_t rtk_fixes,
                       bool newline = false) {
  constexpr int kBarWidth = 28;
  const double clamped = std::clamp(fraction, 0.0, 1.0);
  const int pos = static_cast<int>(std::round(clamped * kBarWidth));

  std::cout << "\r[";
  for (int i = 0; i < kBarWidth; ++i) {
    if (i < pos) {
      std::cout << "=";
    } else if (i == pos) {
      std::cout << ">";
    } else {
      std::cout << " ";
    }
  }
  std::cout << "] " << std::fixed << std::setprecision(1) << std::setw(5) << (clamped * 100.0)
            << "% | " << std::setprecision(1) << realtime_factor << "x realtime"
            << " | Frames: " << frames
            << " | Loops: " << loops
            << " | RTK Fix: " << rtk_fixes << std::flush;
  if (newline) {
    std::cout << "\n";
  }
}

}  // namespace

int main(int argc, char** argv) {
  std::string bag_path;
  std::string config_path;
  std::string storage_id;
  std::string mode = "mapping";
  std::string input_omap_path;
  std::string output_omap_path = "output.omap";
  std::string output_tum_path;
  std::string output_pcd_path;
  std::string export_viz_mcap_path;
  std::string output_stats_json_path;
  double sort_window_sec = 1.0;
  uint64_t max_pending_tasks = 6;
  bool enable_backpressure = true;
  bool has_initial_pose = false;
  omnicarto::common::Pose3d manual_initial_pose;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--bag" && i + 1 < argc) {
      bag_path = argv[++i];
    } else if (arg == "--config" && i + 1 < argc) {
      config_path = argv[++i];
    } else if (arg == "--storage-id" && i + 1 < argc) {
      storage_id = argv[++i];
    } else if (arg == "--mode" && i + 1 < argc) {
      mode = argv[++i];
    } else if (arg == "--input-omap" && i + 1 < argc) {
      input_omap_path = argv[++i];
    } else if (arg == "--output-omap" && i + 1 < argc) {
      output_omap_path = argv[++i];
    } else if (arg == "--output-tum" && i + 1 < argc) {
      output_tum_path = argv[++i];
    } else if (arg == "--output-pcd" && i + 1 < argc) {
      output_pcd_path = argv[++i];
    } else if ((arg == "--export_viz_mcap" || arg == "--export-viz-mcap") && i + 1 < argc) {
      export_viz_mcap_path = argv[++i];
    } else if ((arg == "--output_stats_json" || arg == "--output-stats-json") && i + 1 < argc) {
      output_stats_json_path = argv[++i];
    } else if ((arg == "--sort_window_sec" || arg == "--sort-window-sec") && i + 1 < argc) {
      sort_window_sec = std::stod(argv[++i]);
      if (!std::isfinite(sort_window_sec) || sort_window_sec < 0.0) {
        std::cerr << "[offline_runner] ERROR: --sort_window_sec must be >= 0.0.\n";
        return EXIT_FAILURE;
      }
    } else if ((arg == "--max_pending_tasks" || arg == "--max-pending-tasks") && i + 1 < argc) {
      max_pending_tasks = static_cast<uint64_t>(std::stoull(argv[++i]));
    } else if (arg == "--no_backpressure" || arg == "--no-backpressure") {
      enable_backpressure = false;
    } else if (arg == "--initial-pose" && i + 4 < argc) {
      const double x = std::stod(argv[i + 1]);
      const double y = std::stod(argv[i + 2]);
      const double z = std::stod(argv[i + 3]);
      const double yaw = std::stod(argv[i + 4]);
      manual_initial_pose = omnicarto::common::Pose3d(
          omnicarto::common::ExpSO3(Eigen::Vector3d(0.0, 0.0, yaw)),
          Eigen::Vector3d(x, y, z));
      has_initial_pose = true;
      i += 4;
    } else if (arg == "--help" || arg == "-h") {
      PrintUsage(argv[0]);
      return EXIT_SUCCESS;
    } else {
      std::cerr << "[offline_runner] Unknown option: " << arg << "\n";
      PrintUsage(argv[0]);
      return EXIT_FAILURE;
    }
  }

  if (bag_path.empty() || config_path.empty()) {
    PrintUsage(argv[0]);
    return EXIT_FAILURE;
  }

  const bool is_localization = (mode == "localization" || mode == "pure_localization");
  if (is_localization && input_omap_path.empty()) {
    std::cerr << "[offline_runner] ERROR: --input-omap <prior.omap> is required in localization mode.\n";
    return EXIT_FAILURE;
  }

  // 1. Load & validate SystemConfig + ROS2 topic bindings
  const auto load_res = omnicarto::config::ConfigLoader::LoadFromSingleFile(config_path);
  if (!load_res.ok()) {
    std::cerr << "[offline_runner] Config validation error:\n"
              << load_res.validation.FormatErrors() << "\n";
    return EXIT_FAILURE;
  }
  const omnicarto::config::SystemConfig sys_cfg = load_res.config;
  const omnicarto_ros2::Ros2TopicBindings bindings =
      omnicarto_ros2::ParseRos2TopicBindings(config_path, sys_cfg);

  std::unordered_map<std::string, omnicarto_ros2::LidarTopicBinding> lidar_topic_map;
  for (const auto& lt : bindings.lidar_topics) {
    lidar_topic_map[lt.topic] = lt;
  }
  std::unordered_map<uint16_t, omnicarto::config::LidarPointTimeRef> lidar_time_ref_map;
  for (const auto& lcfg : sys_cfg.sensors.lidars) {
    lidar_time_ref_map[static_cast<uint16_t>(lcfg.sensor_id)] = lcfg.point_time_reference;
  }

  // 2. Open rosbag2 stream (O(1) metadata lookup; NO full-bag RAM preloading)
  std::cout << "[offline_runner] Opening rosbag2 stream: " << bag_path
            << " (sort_window_sec=" << std::fixed << std::setprecision(2) << sort_window_sec
            << "s, backpressure=" << (enable_backpressure ? "ON" : "OFF") << ") ...\n";
  rosbag2_cpp::Reader reader;
  rosbag2_storage::StorageOptions storage_opts;
  storage_opts.uri = bag_path;
  storage_opts.storage_id = storage_id;

  try {
    reader.open(storage_opts);
  } catch (const std::exception& ex) {
    std::cerr << "[offline_runner] Failed to open rosbag2 '" << bag_path << "': " << ex.what()
              << "\n";
    return EXIT_FAILURE;
  }

  const auto& bag_meta = reader.get_metadata();
  const uint64_t total_bag_msgs = std::max<uint64_t>(1, bag_meta.message_count);

  // 3. Optional lightweight Foxglove visualization MCAP exporter
  OfflineVizMcapExporter viz_mcap;
  if (!export_viz_mcap_path.empty()) {
    if (!viz_mcap.Open(export_viz_mcap_path, is_localization, bindings.map_frame,
                       bindings.odom_frame, bindings.base_frame)) {
      std::cerr << "[offline_runner] ERROR: Failed to open viz MCAP for writing: "
                << export_viz_mcap_path << "\n";
      return EXIT_FAILURE;
    }
  }

  // 4. Initialize MapBuilder with deterministic offline backpressure
  omnicarto::MapBuilder builder(sys_cfg);
  omnicarto::OfflineBackpressureConfig bp_cfg;
  bp_cfg.enabled = enable_backpressure;
  bp_cfg.max_pending_backend_mutations = max_pending_tasks;
  builder.SetOfflineBackpressure(bp_cfg);

  std::vector<CompactTrajectoryRecord> recorded_states;
  recorded_states.reserve(4096);
  std::vector<double> frame_durations_ms;
  frame_durations_ms.reserve(4096);
  uint64_t produced_frames = 0;
  uint64_t total_lidar_points = 0;
  uint64_t rtk_fix_count = 0;
  bool rtk_fix_recent = false;
  bool prior_map_written_to_viz = false;
  omnicarto::io::OmapData loaded_prior_omap;
  omnicarto::sensor::PointCloudPacket latest_lidar_pkt;

  std::unordered_map<std::string, uint64_t> loc_health_counts = {
      {"UNINITIALIZED", 0}, {"RELOCATING", 0}, {"TRACKING", 0}, {"DEGRADED", 0}, {"LOST", 0},
  };

  builder.SetStateUpdateCallback([&](const omnicarto::SystemStateSnapshot& snap) {
    CompactTrajectoryRecord rec;
    rec.timestamp_ns = snap.timestamp_ns;
    rec.T_odom_base = snap.T_odom_base;
    rec.T_map_base = snap.T_map_base;
    rec.localization_tracked =
        (snap.localization_health.state == omnicarto::localization::LocalizationState::kTracking ||
         snap.localization_health.state == omnicarto::localization::LocalizationState::kDegraded);
    recorded_states.push_back(rec);
    ++produced_frames;

    if (is_localization) {
      switch (snap.localization_health.state) {
        case omnicarto::localization::LocalizationState::kUninitialized:
          ++loc_health_counts["UNINITIALIZED"];
          break;
        case omnicarto::localization::LocalizationState::kRelocating:
          ++loc_health_counts["RELOCATING"];
          break;
        case omnicarto::localization::LocalizationState::kTracking:
          ++loc_health_counts["TRACKING"];
          break;
        case omnicarto::localization::LocalizationState::kDegraded:
          ++loc_health_counts["DEGRADED"];
          break;
        case omnicarto::localization::LocalizationState::kLost:
          ++loc_health_counts["LOST"];
          break;
      }
      if (viz_mcap.is_open() && !prior_map_written_to_viz) {
        viz_mcap.WritePriorOrGlobalMap(snap.timestamp_ns, loaded_prior_omap, 0.30);
        prior_map_written_to_viz = true;
      }
    }

    if (viz_mcap.is_open()) {
      viz_mcap.WriteFrame(snap, &latest_lidar_pkt, rtk_fix_recent);
    }
  });

  if (is_localization) {
    std::string err;
    if (!omnicarto::io::LoadOmap(input_omap_path, loaded_prior_omap, &err) ||
        !builder.StartPureLocalization(loaded_prior_omap, &err)) {
      std::cerr << "[offline_runner] StartPureLocalization failed: " << err << "\n";
      return EXIT_FAILURE;
    }
    if (has_initial_pose) {
      builder.SetInitialPoseHint(manual_initial_pose);
    }
  } else {
    builder.StartMapping();
  }

  // 5. Stream bag through bounded sliding-window min-heap into MapBuilder
  rclcpp::Serialization<sensor_msgs::msg::Imu> imu_ser;
  rclcpp::Serialization<sensor_msgs::msg::PointCloud2> pc2_ser;
  rclcpp::Serialization<nav_msgs::msg::Odometry> odom_ser;
  rclcpp::Serialization<sensor_msgs::msg::NavSatFix> gnss_ser;
  rclcpp::Serialization<visualization_msgs::msg::MarkerArray> lm_ser;

  const omnicarto::common::Timestamp window_ns =
      omnicarto::common::SecondsToTimestamp(sort_window_sec);
  omnicarto_tools::StreamingEventSorter<BagSensorEvent> sorter(window_ns);

  bool has_first_ts = false;
  omnicarto::common::Timestamp first_dispatched_ts_ns = 0;
  omnicarto::common::Timestamp last_dispatched_ts_ns = 0;
  uint64_t dispatched_events = 0;
  uint64_t read_bag_msgs = 0;
  size_t detected_loops = 0;
  const auto wall_start = std::chrono::steady_clock::now();

  const auto dispatch_event = [&](BagSensorEvent&& ev) {
    if (!has_first_ts) {
      first_dispatched_ts_ns = ev.timestamp_ns;
      has_first_ts = true;
    }
    last_dispatched_ts_ns = std::max(last_dispatched_ts_ns, ev.timestamp_ns);
    ++dispatched_events;

    switch (ev.modality) {
      case EventModality::kImu:
        builder.AddImu(ev.imu);
        break;
      case EventModality::kWheelOdom:
        builder.AddWheelOdom(ev.wheel_odom);
        break;
      case EventModality::kGnss:
        rtk_fix_recent = (ev.gnss.status == omnicarto::sensor::GnssStatus::kRtkFix);
        if (rtk_fix_recent) {
          ++rtk_fix_count;
        }
        builder.AddGnss(ev.gnss);
        break;
      case EventModality::kLandmark:
        builder.AddLandmark(ev.landmark);
        break;
      case EventModality::kLidar: {
        total_lidar_points += ev.lidar_packet.points.size();
        if (viz_mcap.is_open()) {
          latest_lidar_pkt = ev.lidar_packet;
        }
        const auto t_frame_start = std::chrono::steady_clock::now();
        builder.AddLidarPacket(ev.lidar_packet);
        const double frame_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_frame_start)
                .count();
        frame_durations_ms.push_back(frame_ms);
        break;
      }
    }

    if (dispatched_events % 250 == 0) {
      const double wall_sec = std::max(
          1e-4,
          std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count());
      const double sim_elapsed = omnicarto::common::SafeDurationSeconds(
          first_dispatched_ts_ns, last_dispatched_ts_ns);
      const double rt_factor = std::max(0.1, sim_elapsed) / wall_sec;
      const double frac =
          std::min(0.999, static_cast<double>(read_bag_msgs) / static_cast<double>(total_bag_msgs));
      RenderProgressBar(frac, rt_factor, produced_frames, detected_loops, rtk_fix_count, false);
    }
  };

  while (reader.has_next()) {
    auto bag_msg = reader.read_next();
    ++read_bag_msgs;
    if (!bag_msg || !bag_msg->serialized_data) {
      continue;
    }
    const std::string& topic = bag_msg->topic_name;
    rclcpp::SerializedMessage ser_msg(*bag_msg->serialized_data);

    if (topic == bindings.imu_topic) {
      sensor_msgs::msg::Imu m;
      imu_ser.deserialize_message(&ser_msg, &m);
      BagSensorEvent ev;
      ev.modality = EventModality::kImu;
      ev.imu = omnicarto_ros2::ConvertImuMsg(
          m, static_cast<uint16_t>(sys_cfg.sensors.imu.sensor_id));
      ev.timestamp_ns = ev.imu.timestamp_ns;
      sorter.Push(ev.timestamp_ns, static_cast<uint8_t>(ev.modality), std::move(ev));
    } else if (sys_cfg.sensors.wheel_odom.enabled && topic == bindings.wheel_odom_topic) {
      nav_msgs::msg::Odometry m;
      odom_ser.deserialize_message(&ser_msg, &m);
      BagSensorEvent ev;
      ev.modality = EventModality::kWheelOdom;
      ev.wheel_odom = omnicarto_ros2::ConvertOdometryToWheelOdom(
          m, static_cast<uint16_t>(sys_cfg.sensors.wheel_odom.sensor_id));
      ev.timestamp_ns = ev.wheel_odom.timestamp_ns;
      sorter.Push(ev.timestamp_ns, static_cast<uint8_t>(ev.modality), std::move(ev));
    } else if (sys_cfg.sensors.gnss.enabled && topic == bindings.gnss_topic) {
      sensor_msgs::msg::NavSatFix m;
      gnss_ser.deserialize_message(&ser_msg, &m);
      BagSensorEvent ev;
      ev.modality = EventModality::kGnss;
      ev.gnss = omnicarto_ros2::ConvertNavSatFixToGnss(
          m, static_cast<uint16_t>(sys_cfg.sensors.gnss.sensor_id));
      ev.timestamp_ns = ev.gnss.timestamp_ns;
      sorter.Push(ev.timestamp_ns, static_cast<uint8_t>(ev.modality), std::move(ev));
    } else if (topic == bindings.landmark_topic) {
      visualization_msgs::msg::MarkerArray m;
      lm_ser.deserialize_message(&ser_msg, &m);
      for (auto& lm : omnicarto_ros2::ConvertMarkerArrayToLandmarks(m)) {
        BagSensorEvent ev;
        ev.modality = EventModality::kLandmark;
        ev.timestamp_ns = lm.timestamp_ns;
        ev.landmark = std::move(lm);
        sorter.Push(ev.timestamp_ns, static_cast<uint8_t>(ev.modality), std::move(ev));
      }
    } else {
      const auto lit = lidar_topic_map.find(topic);
      if (lit != lidar_topic_map.end()) {
        BagSensorEvent ev;
        ev.modality = EventModality::kLidar;
        if (lit->second.msg_type.find("Livox") != std::string::npos ||
            lit->second.msg_type.find("Custom") != std::string::npos) {
          if (!omnicarto_ros2::ConvertLivoxCustomMsgCdrToPacket(
                  ser_msg, lit->second.sensor_id, ev.lidar_packet)) {
            continue;
          }
        } else {
          sensor_msgs::msg::PointCloud2 m;
          pc2_ser.deserialize_message(&ser_msg, &m);
          omnicarto::config::LidarPointTimeRef tref = omnicarto::config::LidarPointTimeRef::kAuto;
          const auto tit = lidar_time_ref_map.find(lit->second.sensor_id);
          if (tit != lidar_time_ref_map.end()) {
            tref = tit->second;
          }
          ev.lidar_packet =
              omnicarto_ros2::ConvertPointCloud2ToPacket(m, lit->second.sensor_id, tref);
        }
        ev.timestamp_ns = ev.lidar_packet.timestamp_ns;
        sorter.Push(ev.timestamp_ns, static_cast<uint8_t>(ev.modality), std::move(ev));
      }
    }

    sorter.DrainReady(dispatch_event);
  }

  sorter.DrainAll(dispatch_event);

  if (dispatched_events == 0) {
    std::cerr << "[offline_runner] ERROR: No matching sensor messages found in bag '"
              << bag_path << "'.\n";
    return EXIT_FAILURE;
  }

  builder.Flush();

  const double bag_duration_sec =
      std::max(1e-3, omnicarto::common::SafeDurationSeconds(
                         first_dispatched_ts_ns, last_dispatched_ts_ns));
  const auto& sstats = sorter.stats();
  if (sstats.late_dropped > 0) {
    std::cerr << "\n[offline_runner] WARNING: " << sstats.late_dropped
              << " out-of-order message(s) exceeded --sort_window_sec=" << sort_window_sec
              << "s (max lateness="
              << omnicarto::common::TimestampToSeconds(sstats.max_lateness_ns)
              << "s). Consider increasing --sort_window_sec.\n";
  }

  size_t final_submap_count = 0;
  size_t final_map_points = 0;

  // 6. Final Global Optimization & Export (.omap / .pcd / TUM / Viz MCAP)
  if (!is_localization) {
    const omnicarto::io::OmapData final_map = builder.ExportMapData(true);
    final_submap_count = final_map.submaps.size();
    final_map_points = final_map.TotalSubmapPoints();
    detected_loops = 0;
    for (const auto& edge : final_map.pose_graph.edges) {
      if (edge.is_loop_closure) {
        ++detected_loops;
      }
    }

    if (viz_mcap.is_open()) {
      viz_mcap.WritePriorOrGlobalMap(last_dispatched_ts_ns, final_map, 0.25);
    }

    const double total_wall_sec = std::max(
        1e-4,
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count());
    RenderProgressBar(1.0, bag_duration_sec / total_wall_sec, produced_frames, detected_loops,
                      rtk_fix_count, true);
    std::cout << "[offline_runner] Streamed " << sstats.released << " events spanning "
              << std::fixed << std::setprecision(2) << bag_duration_sec
              << " s (peak_window_heap=" << sstats.peak_buffered
              << ", late_dropped=" << sstats.late_dropped << ").\n";

    std::string err;
    if (!output_omap_path.empty()) {
      if (!omnicarto::io::SaveOmap(
              output_omap_path, final_map, omnicarto::io::DefaultCompressionType(), &err)) {
        std::cerr << "[offline_runner] SaveOmap failed: " << err << "\n";
        return EXIT_FAILURE;
      }
      std::cout << "[offline_runner] Saved optimized `.omap` ("
                << final_submap_count << " submaps, "
                << final_map_points << " points, "
                << detected_loops << " loops) -> " << output_omap_path << "\n";
    }

    if (!output_pcd_path.empty()) {
      const bool is_ply = output_pcd_path.size() >= 4 &&
                          output_pcd_path.substr(output_pcd_path.size() - 4) == ".ply";
      const bool ok = is_ply
                          ? omnicarto::io::ExportOmapToPly(
                                final_map, output_pcd_path,
                                omnicarto::io::CloudColorMode::kElevation, 0.0, false, &err)
                          : omnicarto::io::ExportOmapToPcd(
                                final_map, output_pcd_path,
                                omnicarto::io::CloudColorMode::kElevation, 0.0, false, &err);
      if (!ok) {
        std::cerr << "[offline_runner] Point cloud export failed: " << err << "\n";
        return EXIT_FAILURE;
      }
      std::cout << "[offline_runner] Exported colored cloud -> " << output_pcd_path << "\n";
    }

    if (!output_tum_path.empty()) {
      std::vector<omnicarto::common::StampedPose> tum_poses;
      if (!final_map.pose_graph.keyframes.empty()) {
        const auto& kfs = final_map.pose_graph.keyframes;
        tum_poses.reserve(recorded_states.size());
        size_t k_idx = 0;
        for (const auto& s : recorded_states) {
          while (k_idx + 1 < kfs.size() && kfs[k_idx + 1].timestamp_ns <= s.timestamp_ns) {
            ++k_idx;
          }
          const omnicarto::common::Pose3d T_mo_a =
              kfs[k_idx].T_world_imu * kfs[k_idx].T_odom_imu.Inverse();
          omnicarto::common::Pose3d T_mo = T_mo_a;
          if (k_idx + 1 < kfs.size() && s.timestamp_ns > kfs[k_idx].timestamp_ns) {
            const omnicarto::common::Pose3d T_mo_b =
                kfs[k_idx + 1].T_world_imu * kfs[k_idx + 1].T_odom_imu.Inverse();
            const double span = omnicarto::common::SafeDurationSeconds(
                kfs[k_idx].timestamp_ns, kfs[k_idx + 1].timestamp_ns);
            const double alpha = (span > 1e-9)
                                     ? (omnicarto::common::SafeDurationSeconds(
                                            kfs[k_idx].timestamp_ns, s.timestamp_ns) /
                                        span)
                                     : 0.0;
            T_mo = omnicarto::common::InterpolateSE3(T_mo_a, T_mo_b, alpha);
          }
          tum_poses.emplace_back(s.timestamp_ns, T_mo * s.T_odom_base);
        }
      } else {
        for (const auto& s : recorded_states) {
          tum_poses.emplace_back(s.timestamp_ns, s.T_map_base);
        }
      }

      if (!WriteTumTrajectory(output_tum_path, tum_poses)) {
        std::cerr << "[offline_runner] Failed to write TUM trajectory: " << output_tum_path << "\n";
        return EXIT_FAILURE;
      }
      std::cout << "[offline_runner] Exported TUM trajectory (" << tum_poses.size()
                << " poses) -> " << output_tum_path << "\n";
    }
  } else {
    final_submap_count = loaded_prior_omap.submaps.size();
    final_map_points = loaded_prior_omap.TotalSubmapPoints();
    const double total_wall_sec = std::max(
        1e-4,
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count());
    RenderProgressBar(1.0, bag_duration_sec / total_wall_sec, produced_frames, 0, rtk_fix_count,
                      true);
    std::cout << "[offline_runner] Streamed " << sstats.released << " events spanning "
              << std::fixed << std::setprecision(2) << bag_duration_sec
              << " s (peak_window_heap=" << sstats.peak_buffered
              << ", late_dropped=" << sstats.late_dropped << ").\n";

    if (!output_tum_path.empty()) {
      std::vector<omnicarto::common::StampedPose> tum_poses;
      for (const auto& s : recorded_states) {
        if (s.localization_tracked) {
          tum_poses.emplace_back(s.timestamp_ns, s.T_map_base);
        }
      }
      if (!WriteTumTrajectory(output_tum_path, tum_poses)) {
        std::cerr << "[offline_runner] Failed to write TUM trajectory: " << output_tum_path << "\n";
        return EXIT_FAILURE;
      }
      std::cout << "[offline_runner] Exported localized TUM trajectory (" << tum_poses.size()
                << " tracked poses) -> " << output_tum_path << "\n";
    }
  }

  if (viz_mcap.is_open()) {
    const uint64_t n_viz = viz_mcap.total_messages();
    viz_mcap.Close();
    std::cout << "[offline_runner] Exported Foxglove viz MCAP (" << n_viz
              << " messages) -> " << export_viz_mcap_path << "\n";
  }

  if (!output_stats_json_path.empty()) {
    double mean_ms = 0.0;
    double p95_ms = 0.0;
    if (!frame_durations_ms.empty()) {
      double sum = 0.0;
      for (double v : frame_durations_ms) {
        sum += v;
      }
      mean_ms = sum / static_cast<double>(frame_durations_ms.size());
      std::sort(frame_durations_ms.begin(), frame_durations_ms.end());
      const size_t p95_idx = std::min(
          frame_durations_ms.size() - 1,
          static_cast<size_t>(std::floor(0.95 * static_cast<double>(frame_durations_ms.size()))));
      p95_ms = frame_durations_ms[p95_idx];
    }
    std::ofstream jfs(output_stats_json_path, std::ios::trunc);
    if (jfs.is_open()) {
      jfs << "{\n"
          << "  \"mode\": \"" << (is_localization ? "PURE_LOCALIZATION" : "MAPPING") << "\",\n"
          << "  \"bag_duration_sec\": " << std::fixed << std::setprecision(3) << bag_duration_sec << ",\n"
          << "  \"produced_frames\": " << produced_frames << ",\n"
          << "  \"total_lidar_points\": " << total_lidar_points << ",\n"
          << "  \"map_submaps\": " << final_submap_count << ",\n"
          << "  \"map_points\": " << final_map_points << ",\n"
          << "  \"loop_closures\": " << detected_loops << ",\n"
          << "  \"rtk_fix_count\": " << rtk_fix_count << ",\n"
          << "  \"frame_time_mean_ms\": " << std::setprecision(3) << mean_ms << ",\n"
          << "  \"frame_time_p95_ms\": " << std::setprecision(3) << p95_ms << ",\n"
          << "  \"peak_sorter_heap\": " << sstats.peak_buffered << ",\n"
          << "  \"late_dropped_events\": " << sstats.late_dropped << ",\n"
          << "  \"localization_health_counts\": {\n"
          << "    \"UNINITIALIZED\": " << loc_health_counts["UNINITIALIZED"] << ",\n"
          << "    \"RELOCATING\": " << loc_health_counts["RELOCATING"] << ",\n"
          << "    \"TRACKING\": " << loc_health_counts["TRACKING"] << ",\n"
          << "    \"DEGRADED\": " << loc_health_counts["DEGRADED"] << ",\n"
          << "    \"LOST\": " << loc_health_counts["LOST"] << "\n"
          << "  }\n"
          << "}\n";
      std::cout << "[offline_runner] Exported runtime stats JSON -> " << output_stats_json_path
                << "\n";
    }
  }

  builder.StopToIdle();
  return EXIT_SUCCESS;
}
