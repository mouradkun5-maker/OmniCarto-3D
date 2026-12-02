#include "omnicarto/map_builder.h"

#include <utility>

namespace omnicarto {

MapBuilder::MapBuilder(const config::SystemConfig& config) : config_(config) {}

MapBuilder::~MapBuilder() {
  StopToIdle();
}

void MapBuilder::NotifyModeTransitionUnlockedCopy(OperatingMode old_mode,
                                                  OperatingMode new_mode,
                                                  const ModeChangeCallback& cb) {
  if (cb && old_mode != new_mode) {
    cb(old_mode, new_mode);
  }
}

bool MapBuilder::StartMapping() {
  auto new_fe = std::make_shared<frontend::LioFrontend>(config_);
  auto new_be = std::make_shared<backend::PoseGraphBackend>(
      backend::PoseGraphBackendConfig::FromSystemConfig(config_));

  OperatingMode old_mode = OperatingMode::kIdle;
  ModeChangeCallback mode_cb_copy;
  std::shared_ptr<localization::PureLocalizationEngine> old_loc;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& lm6 : registered_known_6d_) {
      new_be->RegisterKnownLandmark6D(lm6.id, lm6.pose, lm6.cov);
    }
    for (const auto& lm3 : registered_known_3d_) {
      new_be->RegisterKnownLandmark3D(lm3.id, lm3.pos, lm3.cov);
    }
    if (fixed_enu_origin_lla_.has_value()) {
      new_be->SetFixedEnuOriginLla(*fixed_enu_origin_lla_);
    }

    old_mode = mode_;
    mode_cb_copy = mode_callback_;
    old_loc = std::move(localization_engine_);
    mapping_frontend_ = std::move(new_fe);
    mapping_backend_ = std::move(new_be);
    mapping_pending_gnss_.reset();
    mapping_pending_landmarks_.clear();
    mode_ = OperatingMode::kMapping;
  }

  // Destroy previous engine and fire callback outside internal mutex
  old_loc.reset();
  NotifyModeTransitionUnlockedCopy(old_mode, OperatingMode::kMapping, mode_cb_copy);
  return true;
}

bool MapBuilder::StartPureLocalization(const std::string& omap_path, std::string* error_msg) {
  io::OmapData loaded;
  if (!io::LoadOmap(omap_path, loaded, error_msg)) {
    return false;
  }
  return StartPureLocalization(loaded, error_msg);
}

bool MapBuilder::StartPureLocalization(const io::OmapData& omap_data, std::string* error_msg) {
  auto new_loc = std::make_shared<localization::PureLocalizationEngine>(
      config_, localization::PureLocalizationConfig::FromSystemConfig(config_));
  if (!new_loc->LoadPriorMap(omap_data, error_msg)) {
    return false;
  }

  OperatingMode old_mode = OperatingMode::kIdle;
  ModeChangeCallback mode_cb_copy;
  std::shared_ptr<frontend::LioFrontend> old_fe;
  std::shared_ptr<backend::PoseGraphBackend> old_be;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    old_mode = mode_;
    mode_cb_copy = mode_callback_;
    old_fe = std::move(mapping_frontend_);
    old_be = std::move(mapping_backend_);
    new_loc->SetDeterministicBackpressure(backpressure_config_.enabled);
    localization_engine_ = std::move(new_loc);
    mapping_pending_gnss_.reset();
    mapping_pending_landmarks_.clear();
    mode_ = OperatingMode::kPureLocalization;
  }

  old_fe.reset();
  // Preserve `old_be` destruction outside lock so worker thread joins without deadlock
  old_be.reset();
  NotifyModeTransitionUnlockedCopy(old_mode, OperatingMode::kPureLocalization, mode_cb_copy);
  return true;
}

void MapBuilder::StopToIdle() {
  OperatingMode old_mode = OperatingMode::kIdle;
  ModeChangeCallback mode_cb_copy;
  std::shared_ptr<frontend::LioFrontend> old_fe;
  std::shared_ptr<localization::PureLocalizationEngine> old_loc;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    old_mode = mode_;
    mode_cb_copy = mode_callback_;
    old_fe = std::move(mapping_frontend_);
    old_loc = std::move(localization_engine_);
    mapping_pending_gnss_.reset();
    mapping_pending_landmarks_.clear();
    // Note: keep `mapping_backend_` intact if transitioning from MAPPING -> IDLE so `SaveMap()`
    // can still be called cleanly after `StopToIdle()`!
    mode_ = OperatingMode::kIdle;
  }

  old_fe.reset();
  old_loc.reset();
  NotifyModeTransitionUnlockedCopy(old_mode, OperatingMode::kIdle, mode_cb_copy);
}

OperatingMode MapBuilder::GetOperatingMode() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

void MapBuilder::AddImu(const sensor::ImuData& imu) {
  OperatingMode curr_mode = OperatingMode::kIdle;
  std::shared_ptr<frontend::LioFrontend> fe;
  std::shared_ptr<localization::PureLocalizationEngine> loc;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    curr_mode = mode_;
    fe = mapping_frontend_;
    loc = localization_engine_;
  }

  if (curr_mode == OperatingMode::kMapping && fe) {
    fe->AddImu(imu);
  } else if (curr_mode == OperatingMode::kPureLocalization && loc) {
    loc->AddImu(imu);
  }
}

void MapBuilder::AddWheelOdom(const sensor::WheelOdomData& wheel_odom) {
  OperatingMode curr_mode = OperatingMode::kIdle;
  std::shared_ptr<frontend::LioFrontend> fe;
  std::shared_ptr<localization::PureLocalizationEngine> loc;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    curr_mode = mode_;
    fe = mapping_frontend_;
    loc = localization_engine_;
  }

  if (curr_mode == OperatingMode::kMapping && fe) {
    fe->AddWheelOdom(wheel_odom);
  } else if (curr_mode == OperatingMode::kPureLocalization && loc) {
    loc->AddWheelOdom(wheel_odom);
  }
}

void MapBuilder::AddGnss(const sensor::GnssData& gnss) {
  OperatingMode curr_mode = OperatingMode::kIdle;
  std::shared_ptr<localization::PureLocalizationEngine> loc;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    curr_mode = mode_;
    if (curr_mode == OperatingMode::kMapping) {
      mapping_pending_gnss_ = gnss;
      return;
    }
    loc = localization_engine_;
  }

  if (curr_mode == OperatingMode::kPureLocalization && loc) {
    loc->AddGnss(gnss);
  }
}

void MapBuilder::AddLandmark(const sensor::LandmarkObservation& landmark) {
  OperatingMode curr_mode = OperatingMode::kIdle;
  std::shared_ptr<localization::PureLocalizationEngine> loc;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    curr_mode = mode_;
    if (curr_mode == OperatingMode::kMapping) {
      mapping_pending_landmarks_.push_back(landmark);
      return;
    }
    loc = localization_engine_;
  }

  if (curr_mode == OperatingMode::kPureLocalization && loc) {
    loc->AddLandmark(landmark);
  }
}

void MapBuilder::AddLidarPacket(const sensor::PointCloudPacket& packet) {
  OperatingMode curr_mode = OperatingMode::kIdle;
  std::shared_ptr<frontend::LioFrontend> fe;
  std::shared_ptr<backend::PoseGraphBackend> be;
  std::shared_ptr<localization::PureLocalizationEngine> loc;
  StateUpdateCallback cb;

  OfflineBackpressureConfig bp_cfg;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    curr_mode = mode_;
    fe = mapping_frontend_;
    be = mapping_backend_;
    loc = localization_engine_;
    cb = state_callback_;
    bp_cfg = backpressure_config_;
  }

  if (curr_mode == OperatingMode::kMapping && fe && be) {
    std::vector<frontend::FrontendOdometryFrame> frames;
    fe->AddLidarPacket(packet, &frames);

    for (const auto& f : frames) {
      std::optional<sensor::GnssData> gnss_to_attach;
      std::vector<sensor::LandmarkObservation> lms_to_attach;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        gnss_to_attach = mapping_pending_gnss_;
        lms_to_attach = std::move(mapping_pending_landmarks_);
        mapping_pending_gnss_.reset();
        mapping_pending_landmarks_.clear();
      }

      std::vector<Eigen::Vector3d> cloud_imu;
      cloud_imu.reserve(f.deskewed_cloud.points.size());
      for (const auto& pt : f.deskewed_cloud.points) {
        cloud_imu.push_back(pt.position);
      }

      const auto kf_id = be->AddFrontendFrame(f.timestamp_ns,
                                              f.T_world_imu,
                                              f.health.pose_covariance,
                                              f.health.IsDegenerate(),
                                              cloud_imu,
                                              fe->extrinsics(),
                                              lms_to_attach,
                                              gnss_to_attach);

      if (bp_cfg.enabled &&
          (kf_id.has_value() ||
           be->PendingOptimizationCount() > bp_cfg.max_pending_backend_mutations)) {
        be->ApplyBackpressure(bp_cfg.max_pending_backend_mutations);
      }

      const common::Pose3d T_map_odom = be->MapToOdomTransform();
      SystemStateSnapshot snap;
      snap.mode = OperatingMode::kMapping;
      snap.frame_id = f.frame_id;
      snap.timestamp_ns = f.timestamp_ns;
      snap.T_odom_base = f.T_world_imu;
      snap.T_map_odom = T_map_odom;
      snap.T_map_base = T_map_odom * f.T_world_imu;
      snap.velocity_map = T_map_odom.RotateVector(f.velocity_world);
      snap.frontend_health = f.health;

      {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_state_ = snap;
      }
      if (cb) {
        cb(snap);
      }
    }
    return;
  }

  if (curr_mode == OperatingMode::kPureLocalization && loc) {
    std::vector<localization::LocalizationOutputFrame> loc_frames;
    loc->AddLidarPacket(packet, &loc_frames);

    for (const auto& lf : loc_frames) {
      SystemStateSnapshot snap;
      snap.mode = OperatingMode::kPureLocalization;
      snap.frame_id = lf.frame_id;
      snap.timestamp_ns = lf.timestamp_ns;
      snap.T_odom_base = lf.T_odom_base;
      snap.T_map_odom = lf.T_map_odom;
      snap.T_map_base = lf.T_map_base;
      snap.velocity_map = lf.velocity_map;
      snap.frontend_health = lf.frontend_health;
      snap.localization_health = lf.localization_health;

      {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_state_ = snap;
      }
      if (cb) {
        cb(snap);
      }
    }
  }
}

void MapBuilder::SetStateUpdateCallback(StateUpdateCallback callback) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_callback_ = std::move(callback);
}

void MapBuilder::SetModeChangeCallback(ModeChangeCallback callback) {
  std::lock_guard<std::mutex> lock(mutex_);
  mode_callback_ = std::move(callback);
}

void MapBuilder::SetInitialPoseHint(const common::Pose3d& T_map_base) {
  std::shared_ptr<localization::PureLocalizationEngine> loc;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    loc = localization_engine_;
  }
  if (loc) {
    loc->SetManualInitialPoseHint(T_map_base);
  }
}

void MapBuilder::TriggerRelocalization() {
  std::shared_ptr<localization::PureLocalizationEngine> loc;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    loc = localization_engine_;
  }
  if (loc) {
    loc->TriggerRelocalization();
  }
}

void MapBuilder::RegisterKnownLandmark6D(int32_t landmark_id,
                                         const common::Pose3d& T_world_landmark,
                                         const backend::Matrix6d& prior_cov) {
  std::shared_ptr<backend::PoseGraphBackend> be;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    registered_known_6d_.push_back(KnownLm6Entry{landmark_id, T_world_landmark, prior_cov});
    be = mapping_backend_;
  }
  if (be) {
    be->RegisterKnownLandmark6D(landmark_id, T_world_landmark, prior_cov);
  }
}

void MapBuilder::RegisterKnownLandmark3D(int32_t landmark_id,
                                         const Eigen::Vector3d& p_world_landmark,
                                         const Eigen::Matrix3d& prior_cov) {
  std::shared_ptr<backend::PoseGraphBackend> be;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    registered_known_3d_.push_back(KnownLm3Entry{landmark_id, p_world_landmark, prior_cov});
    be = mapping_backend_;
  }
  if (be) {
    be->RegisterKnownLandmark3D(landmark_id, p_world_landmark, prior_cov);
  }
}

void MapBuilder::SetFixedEnuOriginLla(const Eigen::Vector3d& origin_lla_deg_m) {
  std::shared_ptr<backend::PoseGraphBackend> be;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    fixed_enu_origin_lla_ = origin_lla_deg_m;
    be = mapping_backend_;
  }
  if (be) {
    be->SetFixedEnuOriginLla(origin_lla_deg_m);
  }
}

void MapBuilder::Flush() {
  std::shared_ptr<backend::PoseGraphBackend> be;
  std::shared_ptr<localization::PureLocalizationEngine> loc;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    be = mapping_backend_;
    loc = localization_engine_;
  }
  if (be) {
    be->FlushAndSync();
  }
  if (loc) {
    loc->FlushCorrectionAndWait();
  }
}

void MapBuilder::SetOfflineBackpressure(const OfflineBackpressureConfig& bp_config) {
  std::shared_ptr<localization::PureLocalizationEngine> loc;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    backpressure_config_ = bp_config;
    loc = localization_engine_;
  }
  if (loc) {
    loc->SetDeterministicBackpressure(bp_config.enabled);
  }
}

OfflineBackpressureConfig MapBuilder::GetOfflineBackpressure() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return backpressure_config_;
}

io::OmapData MapBuilder::ExportMapData(bool run_final_optimization) {
  std::shared_ptr<backend::PoseGraphBackend> be;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    be = mapping_backend_;
  }
  if (!be) {
    return io::OmapData{};
  }
  if (run_final_optimization) {
    be->RunFinalGlobalOptimization();
  } else {
    be->FlushAndSync();
  }
  return io::ExportOmapFromBackend(*be, config_.platform.type, "OmniCarto-3D MapBuilder Export");
}

bool MapBuilder::SaveMap(const std::string& omap_path,
                         bool run_final_optimization,
                         io::CompressionType compression,
                         std::string* error_msg) {
  std::shared_ptr<backend::PoseGraphBackend> be;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    be = mapping_backend_;
  }
  if (!be) {
    if (error_msg != nullptr) {
      *error_msg = "No active or completed mapping backend available to save.";
    }
    return false;
  }
  const io::OmapData data = ExportMapData(run_final_optimization);
  return io::SaveOmap(omap_path, data, compression, error_msg);
}

std::optional<SystemStateSnapshot> MapBuilder::GetLatestState() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_state_;
}

}  // namespace omnicarto
