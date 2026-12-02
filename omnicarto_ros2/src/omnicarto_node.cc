#include "omnicarto_ros2/omnicarto_node.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <thread>
#include <utility>

#include <rclcpp_components/register_node_macro.hpp>

#include "omnicarto/config/config_loader.h"
#include "omnicarto_ros2/tf_extrinsic_resolver.h"

namespace omnicarto_ros2 {

namespace {

std::string ToUpper(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return s;
}

const char* ModeToString(omnicarto::OperatingMode m) noexcept {
  switch (m) {
    case omnicarto::OperatingMode::kMapping:
      return "MAPPING";
    case omnicarto::OperatingMode::kPureLocalization:
      return "PURE_LOCALIZATION";
    default:
      return "IDLE";
  }
}

bool EndsWithIgnoreCase(const std::string& s, const std::string& suf) {
  if (s.size() < suf.size()) {
    return false;
  }
  return ToUpper(s.substr(s.size() - suf.size())) == ToUpper(suf);
}

}  // namespace

OmniCartoNode::OmniCartoNode(const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode("omnicarto_node", options) {
  declare_parameter<std::string>("config_path", "");
  declare_parameter<std::string>("platform_profile_path", "");
  declare_parameter<std::string>("sensor_rig_path", "");
  declare_parameter<std::string>("algorithm_preset_path", "");
  declare_parameter<std::string>("initial_mode", "");
  declare_parameter<std::string>("omap_path", "");
  declare_parameter<bool>("publish_odom_tf", true);
  declare_parameter<std::string>("extrinsic_source", "");
  declare_parameter<double>("tf_lookup_timeout_sec", -1.0);
}

OmniCartoNode::~OmniCartoNode() {
  ResetSensorSubscriptions();
  if (map_builder_) {
    map_builder_->StopToIdle();
  }
}

OmniCartoNode::CallbackReturn OmniCartoNode::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  const std::string config_path = get_parameter("config_path").as_string();
  const std::string plat_path = get_parameter("platform_profile_path").as_string();
  const std::string sensor_path = get_parameter("sensor_rig_path").as_string();
  const std::string preset_path = get_parameter("algorithm_preset_path").as_string();
  initial_omap_path_ = get_parameter("omap_path").as_string();

  omnicarto::config::ConfigLoadResult load_res;
  std::string primary_yaml_for_ros2;

  if (!config_path.empty()) {
    load_res = omnicarto::config::ConfigLoader::LoadFromSingleFile(config_path);
    primary_yaml_for_ros2 = config_path;
  } else if (!plat_path.empty() && !sensor_path.empty() && !preset_path.empty()) {
    load_res = omnicarto::config::ConfigLoader::LoadFromFiles(plat_path, sensor_path, preset_path);
    primary_yaml_for_ros2 = sensor_path;
  } else {
    RCLCPP_ERROR(get_logger(),
                 "Either 'config_path' OR all three of ('platform_profile_path', "
                 "'sensor_rig_path', 'algorithm_preset_path') must be specified.");
    return CallbackReturn::FAILURE;
  }

  if (!load_res.ok()) {
    RCLCPP_ERROR(get_logger(), "Configuration validation failed:\n%s",
                 load_res.validation.FormatErrors().c_str());
    return CallbackReturn::FAILURE;
  }

  sys_config_ = load_res.config;
  const std::string override_mode = ToUpper(get_parameter("initial_mode").as_string());
  if (override_mode == "MAPPING") {
    sys_config_.algorithm.mode = omnicarto::config::SlamMode::kMapping;
  } else if (override_mode == "PURE_LOCALIZATION" || override_mode == "LOCALIZATION") {
    sys_config_.algorithm.mode = omnicarto::config::SlamMode::kPureLocalization;
  }

  try {
    bindings_ = ParseRos2TopicBindings(primary_yaml_for_ros2, sys_config_);
    const std::string ext_src_param = get_parameter("extrinsic_source").as_string();
    if (!ext_src_param.empty()) {
      bindings_.extrinsic_source = ParseExtrinsicSource(ext_src_param);
    }
  } catch (const std::exception& ex) {
    RCLCPP_ERROR(get_logger(), "Failed to parse ROS 2 bindings / extrinsic_source: %s", ex.what());
    return CallbackReturn::FAILURE;
  }

  const double timeout_param = get_parameter("tf_lookup_timeout_sec").as_double();
  if (timeout_param >= 0.0) {
    bindings_.tf_lookup_timeout_sec = timeout_param;
  }
  // Allow ROS parameter `publish_odom_tf` to override if explicitly set false
  if (!get_parameter("publish_odom_tf").as_bool()) {
    bindings_.publish_odom_tf = false;
  }

  T_imu_base_ = omnicarto::common::Pose3d::Identity();
  if (bindings_.extrinsic_source != ExtrinsicSource::kYaml) {
    // Dedicated spin-thread TransformListener receives `/tf_static` even while `on_configure()` runs.
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    const auto required_pairs =
        CollectRequiredExtrinsicFramePairs(sys_config_, bindings_.base_frame);
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration<double>(std::max(0.0, bindings_.tf_lookup_timeout_sec));
    while (rclcpp::ok() && !required_pairs.empty()) {
      bool all_ready = true;
      for (const auto& [parent, child] : required_pairs) {
        if (!tf_buffer_->canTransform(parent, child, tf2::TimePointZero)) {
          all_ready = false;
          break;
        }
      }
      if (all_ready || std::chrono::steady_clock::now() >= deadline) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    try {
      const ResolvedExtrinsicsResult resolved = ResolveExtrinsicsFromTfBuffer(
          *tf_buffer_, bindings_.extrinsic_source, bindings_.base_frame,
          bindings_.max_extrinsic_translation_m, sys_config_);
      T_imu_base_ = resolved.T_imu_base;
      for (const auto& warn : resolved.warnings) {
        RCLCPP_WARN(get_logger(), "[TfExtrinsicResolver] %s", warn.c_str());
      }
      RCLCPP_INFO(get_logger(),
                  "Resolved extrinsics (source=%s): %zu from /tf_static, %zu YAML fallback(s).",
                  ExtrinsicSourceToString(bindings_.extrinsic_source),
                  resolved.resolved_from_tf, resolved.fallback_to_yaml);
    } catch (const ExtrinsicValidationError& ex) {
      RCLCPP_ERROR(get_logger(), "Extrinsic /tf_static validation failed: %s", ex.what());
      tf_listener_.reset();
      tf_buffer_.reset();
      return CallbackReturn::FAILURE;
    }
  }

  map_builder_ = std::make_unique<omnicarto::MapBuilder>(sys_config_);
  {
    std::lock_guard<std::mutex> plock(publish_mutex_);
    last_published_tf_ts_ns_ = omnicarto::common::kInvalidTimestamp;
    trajectory_path_.poses.clear();
    trajectory_path_.header.frame_id = bindings_.map_frame;
  }
  map_builder_->SetStateUpdateCallback(
      [this](const omnicarto::SystemStateSnapshot& snap) { OnStateSnapshot(snap); });

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/omnicarto/odometry", rclcpp::QoS(50));
  trajectory_pub_ =
      create_publisher<nav_msgs::msg::Path>("/omnicarto/trajectory", rclcpp::QoS(10));
  global_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/omnicarto/global_map", rclcpp::QoS(1).transient_local().reliable());
  prior_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/omnicarto/prior_map", rclcpp::QoS(1).transient_local().reliable());
  current_scan_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/omnicarto/current_scan", rclcpp::SensorDataQoS());
  health_diag_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/omnicarto/health_diagnostics", rclcpp::QoS(10));

  save_map_srv_ = create_service<srv::SaveMap>(
      "/omnicarto/save_map",
      [this](const std::shared_ptr<srv::SaveMap::Request> req,
             std::shared_ptr<srv::SaveMap::Response> resp) { HandleSaveMap(req, resp); });

  switch_mode_srv_ = create_service<srv::SwitchMode>(
      "/omnicarto/switch_mode",
      [this](const std::shared_ptr<srv::SwitchMode::Request> req,
             std::shared_ptr<srv::SwitchMode::Response> resp) { HandleSwitchMode(req, resp); });

  trigger_reloc_srv_ = create_service<srv::TriggerRelocalization>(
      "/omnicarto/trigger_relocalization",
      [this](const std::shared_ptr<srv::TriggerRelocalization::Request> req,
             std::shared_ptr<srv::TriggerRelocalization::Response> resp) {
        HandleTriggerReloc(req, resp);
      });

  RCLCPP_INFO(get_logger(),
              "OmniCartoNode configured: %zu LiDAR channel(s), mode=%s, publish_odom_tf=%s.",
              bindings_.lidar_topics.size(),
              (sys_config_.algorithm.mode == omnicarto::config::SlamMode::kPureLocalization)
                  ? "PURE_LOCALIZATION"
                  : "MAPPING",
              bindings_.publish_odom_tf ? "true" : "false");
  return CallbackReturn::SUCCESS;
}

OmniCartoNode::CallbackReturn OmniCartoNode::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  if (!map_builder_) {
    return CallbackReturn::FAILURE;
  }

  odom_pub_->on_activate();
  trajectory_pub_->on_activate();
  global_map_pub_->on_activate();
  prior_map_pub_->on_activate();
  current_scan_pub_->on_activate();
  health_diag_pub_->on_activate();

  if (sys_config_.algorithm.mode == omnicarto::config::SlamMode::kPureLocalization) {
    omnicarto::io::OmapData prior_omap;
    std::string err;
    if (!omnicarto::io::LoadOmap(initial_omap_path_, prior_omap, &err) ||
        !map_builder_->StartPureLocalization(prior_omap, &err)) {
      RCLCPP_ERROR(get_logger(), "Failed to start PURE_LOCALIZATION from '%s': %s",
                   initial_omap_path_.c_str(), err.c_str());
      return CallbackReturn::FAILURE;
    }
    cached_prior_omap_ = std::move(prior_omap);
    const auto prior_msg = MakePointCloud2FromOmap(*cached_prior_omap_, bindings_.map_frame);
    if (prior_map_pub_->is_activated()) {
      prior_map_pub_->publish(prior_msg);
    }
    if (global_map_pub_->is_activated()) {
      global_map_pub_->publish(prior_msg);
    }
  } else {
    map_builder_->StartMapping();
  }

  CreateSensorSubscriptions();

  const auto period_ms = static_cast<int64_t>(
      std::max(0.5, bindings_.global_map_publish_period_sec) * 1000.0);
  global_map_timer_ = create_wall_timer(
      std::chrono::milliseconds(period_ms),
      [this]() { PublishGlobalMapTimerCallback(); });

  RCLCPP_INFO(get_logger(), "OmniCartoNode activated in mode %s.",
              ModeToString(map_builder_->GetOperatingMode()));
  return CallbackReturn::SUCCESS;
}

OmniCartoNode::CallbackReturn OmniCartoNode::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  ResetSensorSubscriptions();
  if (map_builder_) {
    map_builder_->Flush();
  }
  if (odom_pub_) {
    odom_pub_->on_deactivate();
  }
  if (trajectory_pub_) {
    trajectory_pub_->on_deactivate();
  }
  if (global_map_pub_) {
    global_map_pub_->on_deactivate();
  }
  if (prior_map_pub_) {
    prior_map_pub_->on_deactivate();
  }
  if (current_scan_pub_) {
    current_scan_pub_->on_deactivate();
  }
  if (health_diag_pub_) {
    health_diag_pub_->on_deactivate();
  }
  RCLCPP_INFO(get_logger(), "OmniCartoNode deactivated.");
  return CallbackReturn::SUCCESS;
}

OmniCartoNode::CallbackReturn OmniCartoNode::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  ResetSensorSubscriptions();
  if (map_builder_) {
    map_builder_->StopToIdle();
    map_builder_.reset();
  }
  save_map_srv_.reset();
  switch_mode_srv_.reset();
  trigger_reloc_srv_.reset();
  odom_pub_.reset();
  trajectory_pub_.reset();
  global_map_pub_.reset();
  prior_map_pub_.reset();
  current_scan_pub_.reset();
  health_diag_pub_.reset();
  tf_broadcaster_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  T_imu_base_ = omnicarto::common::Pose3d::Identity();
  cached_prior_omap_.reset();
  {
    std::lock_guard<std::mutex> plock(publish_mutex_);
    last_published_tf_ts_ns_ = omnicarto::common::kInvalidTimestamp;
    trajectory_path_.poses.clear();
  }
  RCLCPP_INFO(get_logger(), "OmniCartoNode cleaned up.");
  return CallbackReturn::SUCCESS;
}

OmniCartoNode::CallbackReturn OmniCartoNode::on_shutdown(
    const rclcpp_lifecycle::State& previous_state) {
  return on_cleanup(previous_state);
}

void OmniCartoNode::CreateSensorSubscriptions() {
  ResetSensorSubscriptions();
  const auto sensor_qos = rclcpp::SensorDataQoS();

  // 1. Dynamically create N LiDAR subscriptions matching `sensor_rig.yaml`
  for (const auto& binding : bindings_.lidar_topics) {
    const uint16_t sid = binding.sensor_id;
    const std::string upper_type = ToUpper(binding.msg_type);
    if (upper_type.find("LIVOX") != std::string::npos ||
        upper_type.find("CUSTOM") != std::string::npos) {
      auto sub = create_generic_subscription(
          binding.topic,
          "livox_ros_driver2/msg/CustomMsg",
          sensor_qos,
          [this, sid](std::shared_ptr<rclcpp::SerializedMessage> msg) {
            if (!msg || !map_builder_) {
              return;
            }
            omnicarto::sensor::PointCloudPacket pkt;
            if (ConvertLivoxCustomMsgCdrToPacket(*msg, sid, pkt)) {
              {
                std::lock_guard<std::mutex> lock(latest_scan_mutex_);
                latest_lidar_packets_[sid] = pkt;
              }
              map_builder_->AddLidarPacket(pkt);
            }
          });
      livox_custom_subs_.push_back(std::move(sub));
      RCLCPP_INFO(get_logger(), "Subscribed Livox CustomMsg [sensor_id=%u] -> %s",
                  sid, binding.topic.c_str());
    } else {
      omnicarto::config::LidarPointTimeRef time_ref =
          omnicarto::config::LidarPointTimeRef::kAuto;
      for (const auto& lcfg : sys_config_.sensors.lidars) {
        if (static_cast<uint16_t>(lcfg.sensor_id) == sid) {
          time_ref = lcfg.point_time_reference;
          break;
        }
      }
      auto sub = create_subscription<sensor_msgs::msg::PointCloud2>(
          binding.topic,
          sensor_qos,
          [this, sid, time_ref](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            if (!msg || !map_builder_) {
              return;
            }
            auto pkt = ConvertPointCloud2ToPacket(*msg, sid, time_ref);
            {
              std::lock_guard<std::mutex> lock(latest_scan_mutex_);
              latest_lidar_packets_[sid] = pkt;
            }
            map_builder_->AddLidarPacket(pkt);
          });
      pc2_subs_.push_back(std::move(sub));
      RCLCPP_INFO(get_logger(), "Subscribed PointCloud2 [sensor_id=%u] -> %s",
                  sid, binding.topic.c_str());
    }
  }

  // 2. High-rate IMU subscription
  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      bindings_.imu_topic,
      rclcpp::SensorDataQoS().keep_last(200),
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
        if (msg && map_builder_) {
          map_builder_->AddImu(
              ConvertImuMsg(*msg, static_cast<uint16_t>(sys_config_.sensors.imu.sensor_id)));
        }
      });

  // 3. Optional Wheel / Leg Odometry subscription
  if (sys_config_.sensors.wheel_odom.enabled) {
    wheel_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        bindings_.wheel_odom_topic,
        sensor_qos,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          if (msg && map_builder_) {
            map_builder_->AddWheelOdom(ConvertOdometryToWheelOdom(
                *msg, static_cast<uint16_t>(sys_config_.sensors.wheel_odom.sensor_id)));
          }
        });
  }

  // 4. Optional RTK / GNSS subscription
  if (sys_config_.sensors.gnss.enabled) {
    gnss_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
        bindings_.gnss_topic,
        rclcpp::QoS(20),
        [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
          if (!msg || !map_builder_) {
            return;
          }
          const auto g = ConvertNavSatFixToGnss(
              *msg, static_cast<uint16_t>(sys_config_.sensors.gnss.sensor_id));
          rtk_fix_recent_.store(g.status == omnicarto::sensor::GnssStatus::kRtkFix,
                                std::memory_order_relaxed);
          map_builder_->AddGnss(g);
        });
  }

  // 5. Landmark observations & RViz2 `/initialpose` manual relocalization hint
  landmark_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      bindings_.landmark_topic,
      rclcpp::QoS(20),
      [this](const visualization_msgs::msg::MarkerArray::SharedPtr msg) {
        if (!msg || !map_builder_) {
          return;
        }
        for (const auto& lm : ConvertMarkerArrayToLandmarks(*msg)) {
          map_builder_->AddLandmark(lm);
        }
      });

  initialpose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      bindings_.initial_pose_topic,
      rclcpp::QoS(5),
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        if (msg && map_builder_) {
          map_builder_->SetInitialPoseHint(RosPoseToPose3d(msg->pose.pose));
          RCLCPP_INFO(get_logger(), "Received /initialpose hint in '%s'.",
                      msg->header.frame_id.c_str());
        }
      });
}

void OmniCartoNode::ResetSensorSubscriptions() {
  if (global_map_timer_) {
    global_map_timer_->cancel();
    global_map_timer_.reset();
  }
  pc2_subs_.clear();
  livox_custom_subs_.clear();
  imu_sub_.reset();
  wheel_odom_sub_.reset();
  gnss_sub_.reset();
  landmark_sub_.reset();
  initialpose_sub_.reset();
}

void OmniCartoNode::OnStateSnapshot(const omnicarto::SystemStateSnapshot& snap) {
  std::lock_guard<std::mutex> plock(publish_mutex_);
  if (last_published_tf_ts_ns_ != omnicarto::common::kInvalidTimestamp &&
      snap.timestamp_ns < last_published_tf_ts_ns_) {
    // Drop out-of-order concurrent callback or bag rewind so `/tf` never regresses in time.
    return;
  }
  last_published_tf_ts_ns_ = snap.timestamp_ns;

  // Convert internal IMU-frame poses to configured ROS `base_frame` via `T_imu_base_`.
  const omnicarto::common::Pose3d T_odom_base = snap.T_odom_base * T_imu_base_;
  const omnicarto::common::Pose3d T_map_base = snap.T_map_base * T_imu_base_;

  // 1. Broadcast canonical TF tree: `map -> odom` (always) and `odom -> base_link` (configurable)
  if (tf_broadcaster_) {
    std::vector<geometry_msgs::msg::TransformStamped> tfs;
    tfs.reserve(2);
    tfs.push_back(MakeTransformStamped(
        snap.timestamp_ns, bindings_.map_frame, bindings_.odom_frame, snap.T_map_odom));
    if (bindings_.publish_odom_tf) {
      tfs.push_back(MakeTransformStamped(
          snap.timestamp_ns, bindings_.odom_frame, bindings_.base_frame, T_odom_base));
    }
    tf_broadcaster_->sendTransform(tfs);
  }

  // 2. Publish `/omnicarto/odometry` and `/omnicarto/trajectory`
  if (odom_pub_ && odom_pub_->is_activated()) {
    odom_pub_->publish(
        MakeOdometryMsg(snap, bindings_.map_frame, bindings_.base_frame, T_map_base));
  }
  if (trajectory_pub_ && trajectory_pub_->is_activated()) {
    constexpr size_t kMaxTrajectoryPoses = 20000;
    geometry_msgs::msg::PoseStamped ps;
    ps.header.stamp = TimestampNsToRosTime(snap.timestamp_ns);
    ps.header.frame_id = bindings_.map_frame;
    ps.pose = Pose3dToRosPose(T_map_base);
    trajectory_path_.header = ps.header;
    if (trajectory_path_.poses.size() >= kMaxTrajectoryPoses) {
      trajectory_path_.poses.erase(trajectory_path_.poses.begin());
    }
    trajectory_path_.poses.push_back(std::move(ps));
    trajectory_pub_->publish(trajectory_path_);
  }

  // 3. Publish merged multi-LiDAR `/omnicarto/current_scan` in `base_frame` with `sensor_id` field
  if (current_scan_pub_ && current_scan_pub_->is_activated() &&
      current_scan_pub_->get_subscription_count() > 0) {
    std::vector<std::pair<omnicarto::common::Pose3d, omnicarto::sensor::PointCloudPacket>> merged;
    {
      std::lock_guard<std::mutex> lock(latest_scan_mutex_);
      merged.reserve(latest_lidar_packets_.size());
      const omnicarto::common::Pose3d T_base_imu = T_imu_base_.Inverse();
      for (const auto& [sid, pkt] : latest_lidar_packets_) {
        omnicarto::common::Pose3d T_imu_lidar = omnicarto::common::Pose3d::Identity();
        for (const auto& lcfg : sys_config_.sensors.lidars) {
          if (static_cast<uint16_t>(lcfg.sensor_id) == sid) {
            T_imu_lidar = omnicarto::common::Pose3d(lcfg.extrinsic.rotation,
                                                    lcfg.extrinsic.translation);
            break;
          }
        }
        merged.emplace_back(T_base_imu * T_imu_lidar, pkt);
      }
    }
    if (!merged.empty()) {
      current_scan_pub_->publish(
          MakeMultiLidarPointCloud2(snap.timestamp_ns, bindings_.base_frame, merged));
    }
  }

  // 4. Publish `/omnicarto/health_diagnostics` (degeneracy arrows + RTK/inlier/RMSE HUD)
  if (health_diag_pub_ && health_diag_pub_->is_activated()) {
    health_diag_pub_->publish(MakeHealthDiagnosticMarkers(
        snap, bindings_.map_frame, rtk_fix_recent_.load(std::memory_order_relaxed)));
  }
}

void OmniCartoNode::PublishGlobalMapTimerCallback() {
  if (!global_map_pub_ || !global_map_pub_->is_activated() || !map_builder_) {
    return;
  }
  if (map_builder_->GetOperatingMode() == omnicarto::OperatingMode::kMapping) {
    const omnicarto::io::OmapData omap = map_builder_->ExportMapData(false);
    if (omap.TotalSubmapPoints() > 0) {
      global_map_pub_->publish(MakePointCloud2FromOmap(omap, bindings_.map_frame, 0.40));
    }
  } else if (cached_prior_omap_.has_value()) {
    const auto prior_msg = MakePointCloud2FromOmap(*cached_prior_omap_, bindings_.map_frame, 0.40);
    if (prior_map_pub_ && prior_map_pub_->is_activated()) {
      prior_map_pub_->publish(prior_msg);
    }
    global_map_pub_->publish(prior_msg);
  }
}

void OmniCartoNode::HandleSaveMap(const std::shared_ptr<srv::SaveMap::Request> req,
                                  std::shared_ptr<srv::SaveMap::Response> resp) {
  if (!map_builder_) {
    resp->success = false;
    resp->message = "MapBuilder is not initialized.";
    return;
  }

  const omnicarto::io::OmapData omap = map_builder_->ExportMapData(req->run_final_ba);
  if (omap.submaps.empty() && omap.pose_graph.keyframes.empty()) {
    resp->success = false;
    resp->message = "No mapping data available to save.";
    return;
  }

  std::string err;
  if (!req->omap_path.empty()) {
    if (!omnicarto::io::SaveOmap(
            req->omap_path, omap, omnicarto::io::DefaultCompressionType(), &err)) {
      resp->success = false;
      resp->message = "SaveOmap failed: " + err;
      return;
    }
  }

  if (!req->pcd_path.empty()) {
    const auto cmode = (ToUpper(req->color_mode) == "INTENSITY")
                           ? omnicarto::io::CloudColorMode::kIntensity
                           : omnicarto::io::CloudColorMode::kElevation;
    const bool ok = EndsWithIgnoreCase(req->pcd_path, ".ply")
                        ? omnicarto::io::ExportOmapToPly(omap, req->pcd_path, cmode,
                                                         req->voxel_leaf_m, false, &err)
                        : omnicarto::io::ExportOmapToPcd(omap, req->pcd_path, cmode,
                                                         req->voxel_leaf_m, false, &err);
    if (!ok) {
      resp->success = false;
      resp->message = "Point cloud export failed: " + err;
      return;
    }
  }

  resp->success = true;
  resp->num_submaps = omap.submaps.size();
  resp->total_points = omap.TotalSubmapPoints();
  resp->message = "Saved map successfully.";
}

void OmniCartoNode::HandleSwitchMode(const std::shared_ptr<srv::SwitchMode::Request> req,
                                     std::shared_ptr<srv::SwitchMode::Response> resp) {
  if (!map_builder_) {
    resp->success = false;
    resp->message = "MapBuilder is not initialized.";
    return;
  }

  resp->previous_mode = ModeToString(map_builder_->GetOperatingMode());
  const std::string target = ToUpper(req->target_mode);

  if (target == "IDLE") {
    map_builder_->StopToIdle();
    resp->success = true;
    resp->current_mode = ModeToString(map_builder_->GetOperatingMode());
    resp->message = "Switched to IDLE.";
    return;
  }

  if (target == "MAPPING") {
    resp->success = map_builder_->StartMapping();
    resp->current_mode = ModeToString(map_builder_->GetOperatingMode());
    resp->message = resp->success ? "Switched to MAPPING." : "Failed to start MAPPING.";
    return;
  }

  if (target == "PURE_LOCALIZATION" || target == "LOCALIZATION") {
    omnicarto::io::OmapData prior_map;
    std::string err;
    if (!omnicarto::io::LoadOmap(req->omap_path, prior_map, &err) ||
        !map_builder_->StartPureLocalization(prior_map, &err)) {
      resp->success = false;
      resp->current_mode = ModeToString(map_builder_->GetOperatingMode());
      resp->message = "Failed to switch to PURE_LOCALIZATION: " + err;
      return;
    }
    cached_prior_omap_ = std::move(prior_map);
    {
      std::lock_guard<std::mutex> plock(publish_mutex_);
      trajectory_path_.poses.clear();
    }
    const auto prior_msg = MakePointCloud2FromOmap(*cached_prior_omap_, bindings_.map_frame);
    if (prior_map_pub_ && prior_map_pub_->is_activated()) {
      prior_map_pub_->publish(prior_msg);
    }
    if (global_map_pub_ && global_map_pub_->is_activated()) {
      global_map_pub_->publish(prior_msg);
    }
    resp->success = true;
    resp->current_mode = ModeToString(map_builder_->GetOperatingMode());
    resp->message = "Switched to PURE_LOCALIZATION.";
    return;
  }

  resp->success = false;
  resp->current_mode = resp->previous_mode;
  resp->message = "Unknown target_mode '" + req->target_mode +
                  "' (expected MAPPING, PURE_LOCALIZATION, or IDLE).";
}

void OmniCartoNode::HandleTriggerReloc(
    const std::shared_ptr<srv::TriggerRelocalization::Request> req,
    std::shared_ptr<srv::TriggerRelocalization::Response> resp) {
  if (!map_builder_) {
    resp->success = false;
    resp->message = "MapBuilder is not initialized.";
    return;
  }
  if (map_builder_->GetOperatingMode() != omnicarto::OperatingMode::kPureLocalization) {
    resp->success = false;
    resp->message = "TriggerRelocalization requires PURE_LOCALIZATION mode.";
    return;
  }
  map_builder_->TriggerRelocalization();
  if (req->use_pose_hint) {
    map_builder_->SetInitialPoseHint(RosPoseToPose3d(req->initial_pose_hint));
  }
  resp->success = true;
  resp->message = "Relocalization triggered.";
}

}  // namespace omnicarto_ros2

RCLCPP_COMPONENTS_REGISTER_NODE(omnicarto_ros2::OmniCartoNode)
