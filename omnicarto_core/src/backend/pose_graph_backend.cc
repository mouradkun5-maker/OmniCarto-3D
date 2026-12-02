#include "omnicarto/backend/pose_graph_backend.h"

#include <algorithm>
#include <utility>

namespace omnicarto {
namespace backend {

PoseGraphBackend::PoseGraphBackend(
    const PoseGraphBackendConfig& config,
    std::shared_ptr<GlobalDescriptorInterface> custom_descriptor)
    : config_(config),
      submap_manager_(config.submap, std::move(custom_descriptor)),
      optimizer_(config.optimizer),
      landmark_manager_(config.landmark),
      rtk_manager_(config.rtk),
      loop_detector_(config.loop_closure) {}

PoseGraphBackend::~PoseGraphBackend() {
  optimizer_.StopAsync();
}

Matrix6d PoseGraphBackend::ComputeRelativeOdomCovariance(
    const common::Pose3d& T_odom_from,
    const Matrix6d& frontend_pose_cov_to) {
  // Frontend pose covariance is ordered [rot_in_imu(3), trans_in_odom(3)].
  // Rotate the translation covariance block into `from`'s local IMU frame I_{from} to match
  // BetweenPoseFactor's residual r_t = R_{from}^T * (p_{to} - p_{from}) - t_meas!
  const Eigen::Matrix3d R_from_T = T_odom_from.RotationMatrix().transpose();
  Matrix6d rel_cov = 0.5 * (frontend_pose_cov_to + frontend_pose_cov_to.transpose());
  rel_cov.block<3, 3>(3, 3) = R_from_T * rel_cov.block<3, 3>(3, 3) * R_from_T.transpose();
  rel_cov.block<3, 3>(0, 3) = rel_cov.block<3, 3>(0, 3) * R_from_T.transpose();
  rel_cov.block<3, 3>(3, 0) = R_from_T * rel_cov.block<3, 3>(3, 0);
  return 0.5 * (rel_cov + rel_cov.transpose());
}

void PoseGraphBackend::RegisterKnownLandmark6D(int32_t landmark_id,
                                               const common::Pose3d& T_world_landmark,
                                               const Matrix6d& survey_prior_cov) {
  landmark_manager_.RegisterKnownLandmark6D(landmark_id, T_world_landmark, survey_prior_cov);
}

void PoseGraphBackend::RegisterKnownLandmark3D(int32_t landmark_id,
                                               const Eigen::Vector3d& p_world_landmark,
                                               const Eigen::Matrix3d& survey_prior_cov) {
  landmark_manager_.RegisterKnownLandmark3D(landmark_id, p_world_landmark, survey_prior_cov);
}

void PoseGraphBackend::SetFixedEnuOriginLla(const Eigen::Vector3d& origin_lla_deg_m) {
  rtk_manager_.SetFixedEnuOriginLla(origin_lla_deg_m);
}

void PoseGraphBackend::SyncSnapshotToSubmapsUnlocked(const OptimizationSnapshot& snap) {
  if (snap.keyframe_poses.empty()) {
    return;
  }
  submap_manager_.UpdateOptimizedPoses(snap.keyframe_poses);
  if (prev_keyframe_.has_value()) {
    const auto it = snap.keyframe_poses.find(prev_keyframe_->id);
    if (it != snap.keyframe_poses.end()) {
      prev_keyframe_->T_world_imu = it->second;
      T_map_odom_ = it->second * prev_keyframe_->T_odom_imu.Inverse();
    }
  }
}

void PoseGraphBackend::RunLoopDetectionForSubmapUnlocked(const Submap& finished_submap) {
  if (!config_.enable_loop_closure) {
    return;
  }
  const auto historical = submap_manager_.GetFinishedSubmaps();
  const auto new_loops = loop_detector_.DetectForSubmap(
      finished_submap, historical, submap_manager_.descriptor_index().get());

  for (const auto& lc : new_loops) {
    optimizer_.AddLoopClosureFactor(lc.target_anchor_kf_id,
                                    lc.query_anchor_kf_id,
                                    lc.T_target_query,
                                    lc.covariance,
                                    config_.loop_closure.loop_robust_kernel);
  }
}

std::optional<uint64_t> PoseGraphBackend::AddFrontendFrame(
    common::Timestamp timestamp_ns,
    const common::Pose3d& T_odom_imu,
    const Matrix6d& frontend_degeneracy_pose_cov,
    bool is_degenerate,
    const std::vector<Eigen::Vector3d>& cloud_in_imu,
    const sensor::ExtrinsicTree& extrinsics,
    const std::vector<sensor::LandmarkObservation>& landmarks,
    const std::optional<sensor::GnssData>& gnss) {
  std::lock_guard<std::mutex> lock(backend_mutex_);

  // Opportunistically pull latest non-blocking async snapshot so T_map_odom_ tracks optimizations
  SyncSnapshotToSubmapsUnlocked(optimizer_.GetLatestSnapshot());

  const bool has_external_event =
      (config_.enable_landmark_fusion && !landmarks.empty()) ||
      (config_.enable_rtk_fusion && gnss.has_value() &&
       (gnss->status == sensor::GnssStatus::kRtkFix ||
        (config_.rtk.allow_rtk_float && gnss->status == sensor::GnssStatus::kRtkFloat)));

  const common::Pose3d initial_T_world_imu = T_map_odom_ * T_odom_imu;
  const KeyframeInsertionResult ins = submap_manager_.TryInsertFrame(
      timestamp_ns, T_odom_imu, initial_T_world_imu, frontend_degeneracy_pose_cov,
      is_degenerate, cloud_in_imu, has_external_event);

  if (!ins.keyframe_created) {
    return std::nullopt;
  }

  const Keyframe& curr_kf = ins.keyframe;
  const bool is_first_kf = !prev_keyframe_.has_value();
  optimizer_.AddKeyframeNode(curr_kf.id, curr_kf.T_world_imu, is_first_kf);

  if (!is_first_kf) {
    const common::Pose3d delta_T_odom = prev_keyframe_->T_odom_imu.Inverse() * curr_kf.T_odom_imu;
    const Matrix6d rel_cov =
        ComputeRelativeOdomCovariance(prev_keyframe_->T_odom_imu, frontend_degeneracy_pose_cov);
    optimizer_.AddOdometryFactor(prev_keyframe_->id, curr_kf.id, delta_T_odom, rel_cov);
  }

  common::Pose3d working_world_pose = curr_kf.T_world_imu;

  // Process RTK / GNSS observation (if GeoAnchor locks on this frame, sync T_map_odom_ immediately!)
  if (config_.enable_rtk_fusion && gnss.has_value()) {
    const GnssProcessStatus g_status = rtk_manager_.ProcessGnss(
        curr_kf.id, working_world_pose, T_odom_imu, *gnss, extrinsics, optimizer_);
    if (g_status == GnssProcessStatus::kInitializedGeoAnchor) {
      if (const auto T_enu_loc = rtk_manager_.GetLocalToEnuTransform()) {
        T_map_odom_ = (*T_enu_loc) * T_map_odom_;
        working_world_pose = T_map_odom_ * T_odom_imu;
      }
    }
  }

  // Process 6-DoF & 3-DoF Landmark observations
  if (config_.enable_landmark_fusion && !landmarks.empty()) {
    for (const auto& lm_obs : landmarks) {
      landmark_manager_.ProcessObservation(
          curr_kf.id, working_world_pose, lm_obs, extrinsics, optimizer_);
    }
  }

  prev_keyframe_ = curr_kf;
  prev_keyframe_->T_world_imu = working_world_pose;

  // Trigger loop-closure detection whenever a Submap transitions from ACTIVE to FINISHED
  if (ins.finished_submap.has_value()) {
    RunLoopDetectionForSubmapUnlocked(*ins.finished_submap);
  }

  return curr_kf.id;
}

OptimizationSnapshot PoseGraphBackend::FlushAndSync() {
  const OptimizationSnapshot snap = optimizer_.FlushAndWait();
  std::lock_guard<std::mutex> lock(backend_mutex_);
  SyncSnapshotToSubmapsUnlocked(snap);
  return snap;
}

uint64_t PoseGraphBackend::PendingOptimizationCount() const {
  return optimizer_.PendingMutationCount();
}

void PoseGraphBackend::ApplyBackpressure(uint64_t max_pending_mutations) {
  optimizer_.WaitUntilPendingBelow(max_pending_mutations);
  const OptimizationSnapshot snap = optimizer_.GetLatestSnapshot();
  std::lock_guard<std::mutex> lock(backend_mutex_);
  SyncSnapshotToSubmapsUnlocked(snap);
}

OptimizationSnapshot PoseGraphBackend::RunFinalGlobalOptimization() {
  {
    std::lock_guard<std::mutex> lock(backend_mutex_);
    if (const auto last_submap = submap_manager_.FinishActiveSubmap()) {
      RunLoopDetectionForSubmapUnlocked(*last_submap);
    }
  }
  const OptimizationSnapshot snap = optimizer_.OptimizeFinalBatch();
  {
    std::lock_guard<std::mutex> lock(backend_mutex_);
    SyncSnapshotToSubmapsUnlocked(snap);
  }
  return snap;
}

common::Pose3d PoseGraphBackend::MapToOdomTransform() const {
  std::lock_guard<std::mutex> lock(backend_mutex_);
  return T_map_odom_;
}

std::vector<Keyframe> PoseGraphBackend::GetOptimizedKeyframes() const {
  return submap_manager_.GetAllKeyframes();
}

std::vector<Submap> PoseGraphBackend::GetSubmaps() const {
  return submap_manager_.GetAllSubmaps();
}

}  // namespace backend
}  // namespace omnicarto
