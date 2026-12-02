#include "omnicarto/frontend/lio_frontend.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

#include "omnicarto/common/logger.h"

namespace omnicarto {
namespace frontend {

namespace {

sensor::ImuData InterpolateImuLinear(const sensor::ImuData& a,
                                     const sensor::ImuData& b,
                                     common::Timestamp t_query) {
  if (a.timestamp_ns == b.timestamp_ns) {
    sensor::ImuData out = a;
    out.timestamp_ns = t_query;
    return out;
  }
  const double span = common::SafeDurationSeconds(a.timestamp_ns, b.timestamp_ns);
  const double alpha = (span > 1e-15)
                           ? std::clamp(common::SafeDurationSeconds(a.timestamp_ns, t_query) / span,
                                        0.0, 1.0)
                           : 0.0;
  sensor::ImuData out = a;
  out.timestamp_ns = t_query;
  out.linear_acceleration =
      (1.0 - alpha) * a.linear_acceleration + alpha * b.linear_acceleration;
  out.angular_velocity = (1.0 - alpha) * a.angular_velocity + alpha * b.angular_velocity;
  return out;
}

}  // namespace

IeskfConfig LioFrontend::BuildIeskfConfig(const config::SystemConfig& sys_cfg) {
  IeskfConfig cfg;
  cfg.max_iterations = sys_cfg.algorithm.frontend.ieskf_max_iterations;
  cfg.convergence_eps = sys_cfg.algorithm.frontend.ieskf_convergence_eps;
  cfg.estimate_lidar_extrinsics = sys_cfg.algorithm.frontend.estimate_lidar_extrinsics;
  cfg.wheel_slip_chi2_threshold = sys_cfg.platform.wheel_slip_chi2_threshold;
  cfg.degeneracy =
      DegeneracyDetectorConfig::FromFrontendConfig(sys_cfg.algorithm.frontend);
  return cfg;
}

ImuNoiseModel LioFrontend::BuildImuNoiseForPlatform(const config::ImuSensorConfig& imu_cfg,
                                                    config::PlatformType platform_type) {
  ImuNoiseModel model = ImuNoiseModel::FromImuConfig(imu_cfg);
  switch (platform_type) {
    case config::PlatformType::kUav:
      model.max_imu_accel_norm_mps2 = 120.0;
      model.max_imu_gyro_norm_rps = 35.0;
      break;
    case config::PlatformType::kLegged:
      // Clamp high-frequency foot-strike IMU impact spikes on quadrupeds/humanoids
      model.max_imu_accel_norm_mps2 = 45.0;
      model.max_imu_gyro_norm_rps = 20.0;
      break;
    case config::PlatformType::kUgv:
    case config::PlatformType::kHandheld:
    case config::PlatformType::kUnknown:
      model.max_imu_accel_norm_mps2 = 80.0;
      model.max_imu_gyro_norm_rps = 25.0;
      break;
  }
  return model;
}

LioFrontend::LioFrontend(const config::SystemConfig& system_config,
                         std::unique_ptr<SpatialMapInterface> custom_map)
    : system_config_(system_config),
      platform_config_(system_config.platform),
      extrinsics_(system_config.sensors.imu.frame_id),
      slicer_(system_config),
      deskewer_(system_config),
      spatial_map_(std::move(custom_map)),
      imu_buffer_(std::make_unique<ImuRingBuffer>()),
      wheel_buffer_(std::make_unique<WheelRingBuffer>()),
      pose_history_(std::make_unique<PoseRingBuffer>()),
      ieskf_(BuildIeskfConfig(system_config),
             BuildImuNoiseForPlatform(system_config.sensors.imu, system_config.platform.type)) {
  std::string err;
  if (!system_config_.PopulateExtrinsicTree(extrinsics_, &err)) {
    OMNICARTO_LOG_WARN("[LioFrontend] PopulateExtrinsicTree warning: {}", err);
  }

  if (!spatial_map_) {
    IVoxConfig ivox_cfg;
    ivox_cfg.resolution_m = system_config_.algorithm.frontend.ivox_resolution_m;
    ivox_cfg.max_voxels = system_config_.algorithm.frontend.ivox_max_voxels;
    ivox_cfg.nearby_type = IVoxNearbyType::kNearby19;
    spatial_map_ = std::make_unique<IVoxMap>(ivox_cfg);
  }

  SetPlatformProfile(system_config_.platform);
  imu_pose_seq_workspace_.reserve(128);
  deskewed_workspace_.Reserve(32768);
  world_points_workspace_.reserve(32768);
}

void LioFrontend::SetPlatformProfile(const config::PlatformConfig& platform_config) {
  std::lock_guard<std::mutex> lock(estimator_mutex_);
  platform_config_ = platform_config;

  // Enforce platform-specific kinematic rules from architecture table (Section 2.2)
  if (platform_config_.type == config::PlatformType::kUav ||
      platform_config_.type == config::PlatformType::kHandheld) {
    platform_config_.enable_wheel_odometry = false;
    platform_config_.enable_non_holonomic_constraint = false;
    platform_config_.enable_z_damping = false;
  } else if (platform_config_.type == config::PlatformType::kLegged) {
    platform_config_.enable_non_holonomic_constraint = false;
    platform_config_.enable_z_damping = false;
  }
}

config::PlatformConfig LioFrontend::GetPlatformProfile() const {
  std::lock_guard<std::mutex> lock(estimator_mutex_);
  return platform_config_;
}

void LioFrontend::InitializeState(common::Timestamp timestamp_ns,
                                  const IeskfState& initial_state) {
  std::lock_guard<std::mutex> lock(estimator_mutex_);
  IeskfState seeded = initial_state;
  if (system_config_.algorithm.frontend.estimate_lidar_extrinsics &&
      seeded.lidar_extrinsics.empty()) {
    const auto all_lids = extrinsics_.RegisteredLidarIds();
    for (size_t i = 0; i < all_lids.size(); ++i) {
      // In multi-LiDAR rigs (M >= 2), lock primary reference LiDAR (index 0) by default so
      // auxiliary LiDAR extrinsics are observable even on planar/constant-velocity trajectories.
      if (all_lids.size() >= 2 && i == 0) {
        continue;
      }
      const uint16_t lid = all_lids[i];
      const auto ext = extrinsics_.GetLidarToImu(lid);
      if (ext.has_value()) {
        seeded.lidar_extrinsics[lid] = ext->T_target_source;
      }
    }
  }
  ieskf_.Reset(timestamp_ns, seeded);
  pose_history_->Clear();
  pose_history_->Push(common::StampedPose(timestamp_ns, seeded.Pose()));
}

void LioFrontend::Reset() {
  std::lock_guard<std::mutex> lock(estimator_mutex_);
  slicer_.Reset();
  imu_buffer_->Clear();
  wheel_buffer_->Clear();
  pose_history_->Clear();
  spatial_map_->Clear();
  output_queue_.clear();
  map_seeded_ = false;
  next_frame_id_ = 0;
}

void LioFrontend::AddImu(const sensor::ImuData& imu) {
  const double scale = system_config_.sensors.imu.EffectiveAccelScale();
  if (std::abs(scale - 1.0) > 1e-9) {
    sensor::ImuData scaled = imu;
    scaled.linear_acceleration *= scale;
    imu_buffer_->Push(scaled);
  } else {
    imu_buffer_->Push(imu);
  }
}

void LioFrontend::AddWheelOdom(const sensor::WheelOdomData& wheel_odom) {
  sensor::WheelOdomData synced = wheel_odom;
  const auto sync_ts = extrinsics_.SyncTimestampToImu(
      sensor::SensorModality::kWheelOdom, wheel_odom.sensor_id, wheel_odom.timestamp_ns);
  if (sync_ts.has_value()) {
    synced.timestamp_ns = *sync_ts;
  }
  wheel_buffer_->Push(synced);
}

bool LioFrontend::AutoInitializeFromImuUnlocked(common::Timestamp start_ts_ns,
                                                common::Timestamp end_ts_ns) {
  std::vector<sensor::ImuData> samples;
  imu_buffer_->ExtractRange(0, end_ts_ns, samples);
  if (samples.empty()) {
    return false;
  }

  Eigen::Vector3d mean_acc = Eigen::Vector3d::Zero();
  Eigen::Vector3d mean_gyro = Eigen::Vector3d::Zero();
  for (const auto& s : samples) {
    mean_acc += s.linear_acceleration;
    mean_gyro += s.angular_velocity;
  }
  const double inv_n = 1.0 / static_cast<double>(samples.size());
  mean_acc *= inv_n;
  mean_gyro *= inv_n;

  IeskfState init_state;
  const double g_norm = system_config_.sensors.imu.gravity_norm_mps2;
  const double acc_norm = mean_acc.norm();
  if (platform_config_.enable_gravity_alignment && acc_norm > 1.0) {
    // At rest, a_meas approx -R_W_I^T * g_W where g_W = [0, 0, -g_norm]^T => R_W_I * a_meas = [0, 0, +g_norm]^T
    const Eigen::Vector3d up_body = mean_acc / acc_norm;
    init_state.R_W_I = Eigen::Quaterniond::FromTwoVectors(up_body, Eigen::Vector3d::UnitZ());
    init_state.R_W_I.normalize();
  }
  init_state.g_W = Eigen::Vector3d(0.0, 0.0, -g_norm);
  init_state.b_g = Eigen::Vector3d::Zero();
  init_state.b_a = Eigen::Vector3d::Zero();

  if (system_config_.algorithm.frontend.estimate_lidar_extrinsics) {
    const auto all_lids = extrinsics_.RegisteredLidarIds();
    for (size_t i = 0; i < all_lids.size(); ++i) {
      if (all_lids.size() >= 2 && i == 0) {
        continue;
      }
      const uint16_t lid = all_lids[i];
      const auto ext = extrinsics_.GetLidarToImu(lid);
      if (ext.has_value()) {
        init_state.lidar_extrinsics[lid] = ext->T_target_source;
      }
    }
  }

  ieskf_.Reset(start_ts_ns, init_state);
  pose_history_->Clear();
  pose_history_->Push(common::StampedPose(start_ts_ns, init_state.Pose()));
  return true;
}

bool LioFrontend::PropagateImuAndBuildSequenceUnlocked(common::Timestamp slice_start_ns,
                                                       common::Timestamp slice_end_ns,
                                                       ImuPoseSequence& out_pose_seq,
                                                       Eigen::Vector3d& out_latest_gyro) {
  out_pose_seq.clear();
  const common::Timestamp filter_ts = ieskf_.timestamp_ns();
  const common::Timestamp query_start = std::min(filter_ts, slice_start_ns);

  std::vector<sensor::ImuData> imu_window;
  imu_buffer_->ExtractRange(query_start, slice_end_ns, imu_window);

  // Include bounding IMU samples at query_start and slice_end_ns if exact boundary samples don't exist
  sensor::ImuData b0;
  sensor::ImuData b1;
  if (imu_buffer_->FindBoundingPair(filter_ts, b0, b1)) {
    const sensor::ImuData start_imu = InterpolateImuLinear(b0, b1, filter_ts);
    if (imu_window.empty() || imu_window.front().timestamp_ns > filter_ts) {
      imu_window.insert(imu_window.begin(), start_imu);
    }
  }
  if (imu_buffer_->FindBoundingPair(slice_end_ns, b0, b1)) {
    const sensor::ImuData end_imu = InterpolateImuLinear(b0, b1, slice_end_ns);
    if (imu_window.empty() || imu_window.back().timestamp_ns < slice_end_ns) {
      imu_window.push_back(end_imu);
    }
  }

  if (imu_window.empty()) {
    if (slice_end_ns <= filter_ts && slice_start_ns >= filter_ts) {
      out_latest_gyro.setZero();
      out_pose_seq.emplace_back(filter_ts, ieskf_.state().Pose());
      return true;
    }
    return false;
  }
  out_latest_gyro = imu_window.back().angular_velocity;

  // Seed historical poses if slice_start_ns precedes current filter_ts
  if (slice_start_ns < filter_ts) {
    pose_history_->ExtractRange(slice_start_ns, filter_ts, out_pose_seq);
  }
  if (out_pose_seq.empty() || out_pose_seq.back().timestamp_ns < filter_ts) {
    out_pose_seq.emplace_back(filter_ts, ieskf_.state().Pose());
  }

  // Forward-propagate IESKF across (filter_ts, slice_end_ns]
  sensor::ImuData prev_imu = imu_window.front();
  for (const auto& imu : imu_window) {
    if (imu.timestamp_ns <= ieskf_.timestamp_ns()) {
      prev_imu = imu;
      continue;
    }
    ieskf_.PredictImuMidpoint(prev_imu, imu);
    const common::StampedPose stamped(ieskf_.timestamp_ns(), ieskf_.state().Pose());
    pose_history_->Push(stamped);
    if (stamped.timestamp_ns >= slice_start_ns) {
      out_pose_seq.push_back(stamped);
    }
    prev_imu = imu;
  }

  // If latest IMU arrived marginally before slice_end_ns, extrapolate up to slice_end_ns using latest IMU
  if (ieskf_.timestamp_ns() < slice_end_ns) {
    ieskf_.PredictImu(slice_end_ns, prev_imu.linear_acceleration, prev_imu.angular_velocity);
    const common::StampedPose end_pose(slice_end_ns, ieskf_.state().Pose());
    pose_history_->Push(end_pose);
    out_pose_seq.push_back(end_pose);
  }

  // Ensure exact coverage at slice_start_ns
  if (out_pose_seq.front().timestamp_ns > slice_start_ns) {
    common::StampedPose p_before;
    common::StampedPose p_after;
    if (pose_history_->FindBoundingPair(slice_start_ns, p_before, p_after)) {
      const double span =
          common::SafeDurationSeconds(p_before.timestamp_ns, p_after.timestamp_ns);
      const double alpha = (span > 1e-15)
                               ? (common::SafeDurationSeconds(p_before.timestamp_ns, slice_start_ns) / span)
                               : 0.0;
      out_pose_seq.insert(
          out_pose_seq.begin(),
          common::StampedPose(slice_start_ns,
                              common::InterpolateSE3(p_before.pose, p_after.pose, alpha)));
    } else {
      out_pose_seq.insert(out_pose_seq.begin(),
                          common::StampedPose(slice_start_ns, out_pose_seq.front().pose));
    }
  }

  return true;
}

void LioFrontend::ApplyPlatformVelocityConstraintsUnlocked(
    common::Timestamp prev_ts_ns,
    common::Timestamp curr_ts_ns,
    const Eigen::Vector3d& latest_gyro) {
  common::Pose3d T_imu_body = common::Pose3d::Identity();
  if (const auto wheel_ext = extrinsics_.GetWheelToImu(
          static_cast<uint16_t>(system_config_.sensors.wheel_odom.sensor_id))) {
    T_imu_body = wheel_ext->T_target_source;
  }

  if (platform_config_.enable_wheel_odometry) {
    std::vector<sensor::WheelOdomData> wheel_msgs;
    wheel_buffer_->ExtractRange(prev_ts_ns + 1, curr_ts_ns, wheel_msgs);
    if (!wheel_msgs.empty()) {
      const auto& latest_wheel = wheel_msgs.back();
      ieskf_.UpdateExternalVelocity(latest_wheel.linear_velocity,
                                    latest_wheel.velocity_covariance,
                                    T_imu_body,
                                    latest_gyro);
    }
  }

  if (platform_config_.enable_non_holonomic_constraint) {
    ieskf_.UpdateNonHolonomicConstraint(T_imu_body, latest_gyro);
  }

  if (platform_config_.enable_z_damping) {
    ieskf_.UpdateZVelocityDamping(0.10);
  }
}

void LioFrontend::UpdateSpatialMapWithCloudUnlocked(const DeskewedPointCloud& cloud,
                                                    const common::Pose3d& T_world_imu) {
  world_points_workspace_.clear();
  if (world_points_workspace_.capacity() < cloud.Size()) {
    world_points_workspace_.reserve(cloud.Size());
  }
  const Eigen::Matrix3d R_W_I = T_world_imu.RotationMatrix();
  const Eigen::Vector3d t_W_I = T_world_imu.translation;
  for (const auto& pt : cloud.points) {
    world_points_workspace_.push_back(R_W_I * pt.position + t_W_I);
  }
  spatial_map_->AddPoints(world_points_workspace_);
}

size_t LioFrontend::AddLidarPacket(const sensor::PointCloudPacket& packet,
                                   std::vector<FrontendOdometryFrame>* out_frames) {
  const size_t new_slices = slicer_.AddPacket(packet, extrinsics_);
  if (new_slices == 0) {
    return 0;
  }

  std::lock_guard<std::mutex> lock(estimator_mutex_);
  size_t produced = 0;

  MergedPointSlice slice;
  while (slicer_.PopNextSlice(slice)) {
    common::ScopedTimer frame_timer(timers_, "LioFrontend_ProcessSlice");

    // Preserve the nominal slice end for initial static IMU averaging, but align the
    // IESKF estimation & deskew reference timestamp to the latest actual LiDAR point
    // in the slice. Otherwise, when a LiDAR lacks per-point timestamps (all points at
    // header.stamp == slice.start_timestamp_ns) or ends before slice.end_timestamp_ns,
    // deskewing forward across an empty dead-reckoning gap injects a 1-step measurement
    // delay into UpdateLidar, which causes discrete-time harmonic oscillation.
    const common::Timestamp init_imu_end_ns = slice.end_timestamp_ns;
    if (!slice.points.empty() && slice.points.back().timestamp_ns < slice.end_timestamp_ns) {
      const common::Timestamp min_ref_ts =
          ieskf_.initialized() ? std::max(slice.start_timestamp_ns, ieskf_.timestamp_ns())
                               : slice.start_timestamp_ns;
      slice.end_timestamp_ns = std::max(min_ref_ts, slice.points.back().timestamp_ns);
    }

    if (!ieskf_.initialized()) {
      if (!AutoInitializeFromImuUnlocked(slice.start_timestamp_ns, init_imu_end_ns)) {
        continue;
      }
    }

    const common::Timestamp prev_filter_ts = ieskf_.timestamp_ns();
    Eigen::Vector3d latest_gyro = Eigen::Vector3d::Zero();
    if (!PropagateImuAndBuildSequenceUnlocked(slice.start_timestamp_ns, slice.end_timestamp_ns,
                                              imu_pose_seq_workspace_, latest_gyro)) {
      continue;
    }

    {
      common::ScopedTimer deskew_timer(timers_, "LioFrontend_Deskew");
      if (!deskewer_.Deskew(slice, imu_pose_seq_workspace_, extrinsics_, deskewed_workspace_)) {
        continue;
      }
    }

    FrontendHealthStatus health;
    health.timestamp_ns = slice.end_timestamp_ns;

    if (!map_seeded_) {
      UpdateSpatialMapWithCloudUnlocked(deskewed_workspace_, ieskf_.state().Pose());
      map_seeded_ = true;
      health.pose_covariance = ieskf_.covariance().block<6, 6>(0, 0);
    } else {
      LidarUpdateSummary update_summary;
      {
        common::ScopedTimer ieskf_timer(timers_, "LioFrontend_IESKF_Update");
        update_summary = ieskf_.UpdateLidar(deskewed_workspace_, *spatial_map_);
      }
      health = update_summary.health;

      ApplyPlatformVelocityConstraintsUnlocked(prev_filter_ts, slice.end_timestamp_ns, latest_gyro);

      if (system_config_.algorithm.frontend.estimate_lidar_extrinsics) {
        for (auto& pt : deskewed_workspace_.points) {
          const auto new_it = ieskf_.state().lidar_extrinsics.find(pt.sensor_id);
          const auto old_ext = extrinsics_.GetLidarToImu(pt.sensor_id);
          if (new_it != ieskf_.state().lidar_extrinsics.end() && old_ext.has_value()) {
            const Eigen::Vector3d p_l = pt.raw_lidar_point.cast<double>();
            const Eigen::Matrix3d R_end_i = pt.q_end_i.cast<double>().toRotationMatrix();
            pt.position +=
                R_end_i * ((new_it->second * p_l) - (old_ext->T_target_source * p_l));
          }
        }
        for (const auto& [lid, T_imu_l] : ieskf_.state().lidar_extrinsics) {
          extrinsics_.UpdateLidarToImu(lid, T_imu_l);
        }
      }

      {
        common::ScopedTimer map_timer(timers_, "LioFrontend_MapUpdate");
        UpdateSpatialMapWithCloudUnlocked(deskewed_workspace_, ieskf_.state().Pose());
      }
    }

    pose_history_->Push(common::StampedPose(slice.end_timestamp_ns, ieskf_.state().Pose()));

    FrontendOdometryFrame frame;
    frame.frame_id = next_frame_id_++;
    frame.timestamp_ns = slice.end_timestamp_ns;
    frame.T_world_imu = ieskf_.state().Pose();
    frame.velocity_world = ieskf_.state().v_W_I;
    frame.gyro_bias = ieskf_.state().b_g;
    frame.accel_bias = ieskf_.state().b_a;
    frame.health = std::move(health);
    frame.deskewed_cloud = deskewed_workspace_;

    if (out_frames != nullptr) {
      out_frames->push_back(frame);
    }
    if (output_queue_.size() >= 64) {
      output_queue_.pop_front();
    }
    output_queue_.push_back(std::move(frame));
    ++produced;
  }

  return produced;
}

std::optional<FrontendOdometryFrame> LioFrontend::PopNextOdometryFrame() {
  std::lock_guard<std::mutex> lock(estimator_mutex_);
  if (output_queue_.empty()) {
    return std::nullopt;
  }
  FrontendOdometryFrame front = std::move(output_queue_.front());
  output_queue_.pop_front();
  return front;
}

}  // namespace frontend
}  // namespace omnicarto
