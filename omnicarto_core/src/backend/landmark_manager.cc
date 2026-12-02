#include "omnicarto/backend/landmark_manager.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Cholesky>

namespace omnicarto {
namespace backend {

LandmarkManager::LandmarkManager(const LandmarkManagerConfig& config)
    : config_(config), next_auto_id_(config.auto_landmark_start_id) {}

void LandmarkManager::RegisterKnownLandmark6D(int32_t landmark_id,
                                              const common::Pose3d& T_world_landmark,
                                              const Matrix6d& survey_prior_cov) {
  std::lock_guard<std::mutex> lock(mutex_);
  known_6d_[landmark_id] = KnownLandmark6D{T_world_landmark, survey_prior_cov};
  tracked_6d_[landmark_id] = T_world_landmark;
}

void LandmarkManager::RegisterKnownLandmark3D(int32_t landmark_id,
                                              const Eigen::Vector3d& p_world_landmark,
                                              const Eigen::Matrix3d& survey_prior_cov) {
  std::lock_guard<std::mutex> lock(mutex_);
  known_3d_[landmark_id] = KnownLandmark3D{p_world_landmark, survey_prior_cov};
  tracked_3d_[landmark_id] = p_world_landmark;
}

double LandmarkManager::ComputeAdaptiveVariance(double sigma0,
                                                double distance_m,
                                                double incidence_angle_rad) const noexcept {
  const double safe_d = std::isfinite(distance_m) ? std::max(0.0, distance_m) : 0.0;
  const double clamped_alpha = std::isfinite(incidence_angle_rad)
                                   ? std::min(std::abs(incidence_angle_rad),
                                              config_.max_clamped_incidence_rad)
                                   : 0.0;
  const double tan_a = std::tan(clamped_alpha);
  return (sigma0 * sigma0) +
         config_.range_variance_coeff_kd * (safe_d * safe_d) +
         config_.incidence_variance_coeff_kalpha * (tan_a * tan_a);
}

common::Pose3d LandmarkManager::LookupSensorToImu(
    const sensor::LandmarkObservation& obs,
    const sensor::ExtrinsicTree& extrinsics) const {
  if (obs.source == sensor::LandmarkSource::kCameraTag) {
    const auto ext = extrinsics.GetCameraToImu(obs.sensor_id);
    if (ext.has_value()) {
      return ext->T_target_source;
    }
  } else if (obs.source == sensor::LandmarkSource::kLidarReflector) {
    const auto ext = extrinsics.GetLidarToImu(obs.sensor_id);
    if (ext.has_value()) {
      return ext->T_target_source;
    }
  }
  return common::Pose3d::Identity();
}

std::optional<int32_t> LandmarkManager::ProcessObservation(
    uint64_t kf_id,
    const common::Pose3d& current_kf_world_pose,
    const sensor::LandmarkObservation& obs,
    const sensor::ExtrinsicTree& extrinsics,
    FactorGraphOptimizer& optimizer) {
  const common::Pose3d T_imu_sensor = LookupSensorToImu(obs, extrinsics);
  const Eigen::Matrix3d R_imu_sensor = T_imu_sensor.RotationMatrix();

  // Synchronize latest optimized landmark estimates from optimizer before data association
  const OptimizationSnapshot snap = optimizer.GetLatestSnapshot();

  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& [lid, pose] : snap.landmarks_6d) {
    if (known_6d_.find(lid) == known_6d_.end()) {
      tracked_6d_[lid] = pose;
    }
  }
  for (const auto& [lid, pos] : snap.landmarks_3d) {
    if (known_3d_.find(lid) == known_3d_.end()) {
      tracked_3d_[lid] = pos;
    }
  }

  if (obs.dof == sensor::LandmarkDoF::kPose6DoF) {
    const common::Pose3d T_imu_lm = T_imu_sensor * obs.pose_6d;
    const double dist =
        (obs.observation_distance_m > 0.0) ? obs.observation_distance_m
                                           : T_imu_lm.translation.norm();

    const double pos_var =
        ComputeAdaptiveVariance(config_.base_pos_std_m, dist, obs.incidence_angle_rad);
    const double rot_var =
        ComputeAdaptiveVariance(config_.base_rot_std_rad, dist, obs.incidence_angle_rad);

    Matrix6d adaptive_cov = obs.covariance_6d;
    // Rotate sensor-frame covariance into IMU frame and add adaptive range/angle noise floor
    adaptive_cov.block<3, 3>(0, 0) =
        R_imu_sensor * adaptive_cov.block<3, 3>(0, 0) * R_imu_sensor.transpose() +
        Eigen::Matrix3d::Identity() * rot_var;
    adaptive_cov.block<3, 3>(3, 3) =
        R_imu_sensor * adaptive_cov.block<3, 3>(3, 3) * R_imu_sensor.transpose() +
        Eigen::Matrix3d::Identity() * pos_var;

    int32_t lm_id = obs.landmark_id;
    if (lm_id < 0) {
      lm_id = next_auto_id_++;
    }

    const auto known_it = known_6d_.find(lm_id);
    if (known_it != known_6d_.end()) {
      optimizer.EnsureLandmark6DNode(lm_id, known_it->second.pose, known_it->second.prior_cov);
    } else {
      if (tracked_6d_.find(lm_id) == tracked_6d_.end()) {
        tracked_6d_[lm_id] = current_kf_world_pose * T_imu_lm;
      }
      optimizer.EnsureLandmark6DNode(lm_id, tracked_6d_[lm_id], std::nullopt);
    }

    optimizer.AddLandmark6DFactor(kf_id, lm_id, T_imu_lm, adaptive_cov, config_.robust_kernel);
    return lm_id;
  }

  // 3-DoF Position Landmark (e.g. LiDAR reflective pole / UWB anchor)
  if (!obs.position_3d.allFinite()) {
    return std::nullopt;
  }

  const Eigen::Vector3d p_imu_lm = T_imu_sensor * obs.position_3d;
  const double dist =
      (obs.observation_distance_m > 0.0) ? obs.observation_distance_m : p_imu_lm.norm();
  const double pos_var =
      ComputeAdaptiveVariance(config_.base_pos_std_m, dist, obs.incidence_angle_rad);

  const Eigen::Matrix3d adaptive_cov_3d =
      R_imu_sensor * obs.covariance_3d * R_imu_sensor.transpose() +
      Eigen::Matrix3d::Identity() * pos_var;

  const Eigen::Vector3d pred_world_pos = current_kf_world_pose * p_imu_lm;
  int32_t resolved_id = obs.landmark_id;

  if (resolved_id < 0) {
    // Anonymous 3-DoF pole: associate via Mahalanobis + Euclidean gating with ambiguity check
    const Eigen::Matrix3d R_W_I = current_kf_world_pose.RotationMatrix();
    const double pose_var =
        config_.anonymous_assoc_pose_std_m * config_.anonymous_assoc_pose_std_m;
    Eigen::Matrix3d assoc_cov =
        R_W_I * adaptive_cov_3d * R_W_I.transpose() + Eigen::Matrix3d::Identity() * pose_var;
    assoc_cov = 0.5 * (assoc_cov + assoc_cov.transpose());
    Eigen::LDLT<Eigen::Matrix3d> ldlt(assoc_cov);

    int32_t best_id = -1;
    double best_euclid = std::numeric_limits<double>::infinity();
    double second_best_euclid = std::numeric_limits<double>::infinity();
    double best_mahal_sq = std::numeric_limits<double>::infinity();

    for (const auto& [cand_id, cand_pos] : tracked_3d_) {
      const Eigen::Vector3d diff = pred_world_pos - cand_pos;
      const double d_euclid = diff.norm();
      if (d_euclid < best_euclid) {
        second_best_euclid = best_euclid;
        best_euclid = d_euclid;
        best_id = cand_id;
        best_mahal_sq = (ldlt.info() == Eigen::Success) ? diff.dot(ldlt.solve(diff))
                                                        : (d_euclid * d_euclid / 0.04);
      } else if (d_euclid < second_best_euclid) {
        second_best_euclid = d_euclid;
      }
    }

    const bool unambiguous =
        !std::isfinite(second_best_euclid) ||
        (second_best_euclid >= config_.min_second_best_dist_ratio * std::max(1e-3, best_euclid));

    if (best_id >= 0 && best_euclid <= config_.anonymous_assoc_max_dist_m &&
        best_mahal_sq <= config_.anonymous_assoc_chi2_threshold && unambiguous) {
      resolved_id = best_id;
    } else {
      resolved_id = next_auto_id_++;
    }
  }

  const auto known_it = known_3d_.find(resolved_id);
  if (known_it != known_3d_.end()) {
    optimizer.EnsureLandmark3DNode(resolved_id, known_it->second.position,
                                   known_it->second.prior_cov);
  } else {
    if (tracked_3d_.find(resolved_id) == tracked_3d_.end()) {
      tracked_3d_[resolved_id] = pred_world_pos;
    }
    optimizer.EnsureLandmark3DNode(resolved_id, tracked_3d_[resolved_id], std::nullopt);
  }

  optimizer.AddLandmark3DFactor(kf_id, resolved_id, p_imu_lm, adaptive_cov_3d,
                                config_.robust_kernel);
  return resolved_id;
}

size_t LandmarkManager::KnownLandmarkCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return known_6d_.size() + known_3d_.size();
}

size_t LandmarkManager::ActiveLandmark3DCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return tracked_3d_.size();
}

size_t LandmarkManager::ActiveLandmark6DCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return tracked_6d_.size();
}

void LandmarkManager::ExportLandmarks(const OptimizationSnapshot& snap,
                                      std::vector<ExportedLandmark6D>& out_6d,
                                      std::vector<ExportedLandmark3D>& out_3d) const {
  std::lock_guard<std::mutex> lock(mutex_);
  out_6d.clear();
  out_3d.clear();

  for (const auto& [id, known] : known_6d_) {
    ExportedLandmark6D item;
    item.landmark_id = id;
    item.is_known_survey = true;
    item.source = sensor::LandmarkSource::kExternalSurvey;
    item.T_world_landmark = known.pose;
    item.covariance = known.prior_cov;
    out_6d.push_back(item);
  }
  for (const auto& [id, pose] : tracked_6d_) {
    if (known_6d_.find(id) != known_6d_.end()) {
      continue;
    }
    ExportedLandmark6D item;
    item.landmark_id = id;
    item.is_known_survey = false;
    item.source = sensor::LandmarkSource::kCameraTag;
    const auto sit = snap.landmarks_6d.find(id);
    item.T_world_landmark = (sit != snap.landmarks_6d.end()) ? sit->second : pose;
    item.covariance = Matrix6d::Identity() * 1e-4;
    out_6d.push_back(item);
  }

  for (const auto& [id, known] : known_3d_) {
    ExportedLandmark3D item;
    item.landmark_id = id;
    item.is_known_survey = true;
    item.source = sensor::LandmarkSource::kExternalSurvey;
    item.p_world_landmark = known.position;
    item.covariance = known.prior_cov;
    out_3d.push_back(item);
  }
  for (const auto& [id, pos] : tracked_3d_) {
    if (known_3d_.find(id) != known_3d_.end()) {
      continue;
    }
    ExportedLandmark3D item;
    item.landmark_id = id;
    item.is_known_survey = false;
    item.source = sensor::LandmarkSource::kLidarReflector;
    const auto sit = snap.landmarks_3d.find(id);
    item.p_world_landmark = (sit != snap.landmarks_3d.end()) ? sit->second : pos;
    item.covariance = Eigen::Matrix3d::Identity() * 1e-4;
    out_3d.push_back(item);
  }

  std::sort(out_6d.begin(), out_6d.end(),
            [](const ExportedLandmark6D& a, const ExportedLandmark6D& b) {
              return a.landmark_id < b.landmark_id;
            });
  std::sort(out_3d.begin(), out_3d.end(),
            [](const ExportedLandmark3D& a, const ExportedLandmark3D& b) {
              return a.landmark_id < b.landmark_id;
            });
}

void LandmarkManager::Clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  known_6d_.clear();
  known_3d_.clear();
  tracked_6d_.clear();
  tracked_3d_.clear();
  next_auto_id_ = config_.auto_landmark_start_id;
}

}  // namespace backend
}  // namespace omnicarto
