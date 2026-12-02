#include "omnicarto/localization/global_relocalizer.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include <Eigen/SVD>

#if OMNICARTO_HAS_TBB
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#endif

namespace omnicarto {
namespace localization {

namespace {

common::Pose3d LookupObservationExtrinsic(const sensor::LandmarkObservation& obs,
                                          const sensor::ExtrinsicTree& extrinsics) {
  if (obs.source == sensor::LandmarkSource::kCameraTag) {
    if (const auto ext = extrinsics.GetCameraToImu(obs.sensor_id)) {
      return ext->T_target_source;
    }
  } else if (obs.source == sensor::LandmarkSource::kLidarReflector) {
    if (const auto ext = extrinsics.GetLidarToImu(obs.sensor_id)) {
      return ext->T_target_source;
    }
  }
  return common::Pose3d::Identity();
}

}  // namespace

GlobalRelocalizer::GlobalRelocalizer(std::shared_ptr<const PriorMap> prior_map,
                                     const GlobalRelocalizerConfig& config)
    : prior_map_(std::move(prior_map)), config_(config) {}

bool GlobalRelocalizer::Solve6DoFKabschUmeyama(
    const std::vector<Eigen::Vector3d>& pts_in_imu,
    const std::vector<Eigen::Vector3d>& pts_in_map,
    double min_spread_sv,
    common::Pose3d& out_T_map_imu,
    double* out_rmse_m) {
  if (pts_in_imu.size() < 3 || pts_in_imu.size() != pts_in_map.size()) {
    return false;
  }

  const size_t n = pts_in_imu.size();
  Eigen::Vector3d mean_imu = Eigen::Vector3d::Zero();
  Eigen::Vector3d mean_map = Eigen::Vector3d::Zero();
  for (size_t i = 0; i < n; ++i) {
    if (!pts_in_imu[i].allFinite() || !pts_in_map[i].allFinite()) {
      return false;
    }
    mean_imu += pts_in_imu[i];
    mean_map += pts_in_map[i];
  }
  const double inv_n = 1.0 / static_cast<double>(n);
  mean_imu *= inv_n;
  mean_map *= inv_n;

  Eigen::Matrix3d cov_source = Eigen::Matrix3d::Zero();
  Eigen::Matrix3d cross_H = Eigen::Matrix3d::Zero();
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d di = pts_in_imu[i] - mean_imu;
    const Eigen::Vector3d dm = pts_in_map[i] - mean_map;
    cov_source.noalias() += di * di.transpose();
    cross_H.noalias() += di * dm.transpose();
  }
  cov_source *= inv_n;

  // Verify non-collinearity: 2nd largest singular value of centered points must exceed threshold!
  Eigen::JacobiSVD<Eigen::Matrix3d> spread_svd(cov_source);
  if (spread_svd.singularValues()(1) < (min_spread_sv * min_spread_sv)) {
    return false;
  }

  Eigen::JacobiSVD<Eigen::Matrix3d> svd(cross_H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Eigen::Matrix3d U = svd.matrixU();
  const Eigen::Matrix3d V = svd.matrixV();
  Eigen::Matrix3d S_det = Eigen::Matrix3d::Identity();
  if ((V * U.transpose()).determinant() < 0.0) {
    S_det(2, 2) = -1.0;
  }

  const Eigen::Matrix3d R_map_imu = V * S_det * U.transpose();
  const Eigen::Vector3d t_map_imu = mean_map - R_map_imu * mean_imu;
  out_T_map_imu = common::Pose3d(R_map_imu, t_map_imu);

  if (out_rmse_m != nullptr) {
    double sum_sq = 0.0;
    for (size_t i = 0; i < n; ++i) {
      sum_sq += (out_T_map_imu * pts_in_imu[i] - pts_in_map[i]).squaredNorm();
    }
    *out_rmse_m = std::sqrt(sum_sq * inv_n);
  }
  return true;
}

std::vector<ScanToMapResult> GlobalRelocalizer::EvaluateHypothesesParallel(
    const std::vector<Eigen::Vector3d>& scan_in_imu,
    const std::vector<common::Pose3d>& initial_hypotheses,
    const ScanToMapConfig& s2m_cfg) const {
  std::vector<ScanToMapResult> results(initial_hypotheses.size());
  if (!prior_map_ || initial_hypotheses.empty() || scan_in_imu.empty()) {
    return results;
  }

#if OMNICARTO_HAS_TBB
  tbb::parallel_for(tbb::blocked_range<size_t>(0, initial_hypotheses.size()),
                    [&](const tbb::blocked_range<size_t>& r) {
                      for (size_t i = r.begin(); i < r.end(); ++i) {
                        results[i] = prior_map_->AlignScanToMap(
                            scan_in_imu, initial_hypotheses[i], s2m_cfg);
                      }
                    });
#else
  for (size_t i = 0; i < initial_hypotheses.size(); ++i) {
    results[i] = prior_map_->AlignScanToMap(scan_in_imu, initial_hypotheses[i], s2m_cfg);
  }
#endif
  return results;
}

std::vector<ScanToMapResult> GlobalRelocalizer::ClusterDistinctPoses(
    const std::vector<ScanToMapResult>& candidates) const {
  std::vector<ScanToMapResult> valid;
  valid.reserve(candidates.size());
  for (const auto& c : candidates) {
    if (c.inlier_count > 0 && std::isfinite(c.quality_score) && c.quality_score > 0.0) {
      valid.push_back(c);
    }
  }
  std::sort(valid.begin(), valid.end(),
            [](const ScanToMapResult& a, const ScanToMapResult& b) {
              return a.quality_score > b.quality_score;
            });

  std::vector<ScanToMapResult> clusters;
  const double merge_d2 = config_.cluster_merge_trans_m * config_.cluster_merge_trans_m;

  for (const auto& cand : valid) {
    bool merged = false;
    for (const auto& existing : clusters) {
      const double d2 = (cand.T_map_imu.translation - existing.T_map_imu.translation).squaredNorm();
      const double drot =
          common::LogSO3(existing.T_map_imu.rotation.conjugate() * cand.T_map_imu.rotation).norm();
      if (d2 <= merge_d2 && drot <= config_.cluster_merge_rot_rad) {
        merged = true;
        break;
      }
    }
    if (!merged) {
      clusters.push_back(cand);
    }
  }
  return clusters;
}

// -----------------------------------------------------------------------------
// Stage 1: RTK GeoAnchor Coarse + Parallel 360-Deg Heading Grid Search
// -----------------------------------------------------------------------------

RelocalizationResult GlobalRelocalizer::TryRtkRelocalize(
    const sensor::GnssData& gnss,
    const std::vector<Eigen::Vector3d>& scan_in_imu,
    const sensor::ExtrinsicTree& extrinsics) const {
  RelocalizationResult out;
  if (!prior_map_ || !prior_map_->HasGeoAnchor() || scan_in_imu.size() < 20) {
    return out;
  }

  const bool status_ok =
      (gnss.status == sensor::GnssStatus::kRtkFix) ||
      (config_.allow_rtk_float_reloc && gnss.status == sensor::GnssStatus::kRtkFloat);
  if (!status_ok || !gnss.lla.allFinite() || gnss.hdop > config_.rtk_max_hdop) {
    return out;
  }

  const Eigen::Vector3d p_ant_map = prior_map_->Wgs84LlaToMapPosition(gnss.lla);
  Eigen::Vector3d lever_arm = Eigen::Vector3d::Zero();
  if (const auto l_opt = extrinsics.GetGnssLeverArmInImu(gnss.sensor_id)) {
    lever_arm = *l_opt;
  }

  std::vector<common::Pose3d> hypotheses;
  if (gnss.has_heading && std::isfinite(gnss.heading_rad)) {
    for (int k = -2; k <= 2; ++k) {
      const double yaw = gnss.heading_rad + static_cast<double>(k) * 0.12;
      const Eigen::Quaterniond q = common::ExpSO3(Eigen::Vector3d(0.0, 0.0, yaw));
      hypotheses.emplace_back(q, p_ant_map - q * lever_arm);
    }
  } else {
    const int n_yaw = std::max(8, config_.rtk_yaw_grid_steps);
    hypotheses.reserve(static_cast<size_t>(n_yaw));
    for (int i = 0; i < n_yaw; ++i) {
      const double yaw = -common::kPi +
                         (2.0 * common::kPi * static_cast<double>(i)) / static_cast<double>(n_yaw);
      const Eigen::Quaterniond q = common::ExpSO3(Eigen::Vector3d(0.0, 0.0, yaw));
      hypotheses.emplace_back(q, p_ant_map - q * lever_arm);
    }
  }

  const auto aligned = EvaluateHypothesesParallel(scan_in_imu, hypotheses, config_.scan_to_map);
  const auto clusters = ClusterDistinctPoses(aligned);
  if (clusters.empty()) {
    return out;
  }

  const ScanToMapResult& best = clusters.front();
  if (!best.converged || best.inlier_ratio < config_.min_accept_inlier_ratio ||
      best.inlier_rmse_m > config_.max_accept_rmse_m) {
    return out;
  }

  out.success = true;
  out.stage = RelocStage::kRtkGeoAnchor;
  out.T_map_imu = best.T_map_imu;
  out.pose_covariance = best.pose_covariance;
  out.inlier_ratio = best.inlier_ratio;
  out.inlier_rmse_m = best.inlier_rmse_m;
  out.significance_ratio =
      (clusters.size() >= 2) ? (best.quality_score / std::max(1e-6, clusters[1].quality_score))
                             : 99.0;
  return out;
}

// -----------------------------------------------------------------------------
// Stage 2: Analytical Prior Landmark Relocalization (6-DoF Tag / >=3 3-DoF Poles)
// -----------------------------------------------------------------------------

RelocalizationResult GlobalRelocalizer::TryLandmarkRelocalize(
    const std::vector<sensor::LandmarkObservation>& landmarks,
    const std::vector<Eigen::Vector3d>& scan_in_imu,
    const sensor::ExtrinsicTree& extrinsics) const {
  RelocalizationResult out;
  if (!prior_map_ || landmarks.empty()) {
    return out;
  }

  std::optional<common::Pose3d> analytic_pose;

  // 2a. Check for >= 1 known 6-DoF Fiducial Landmark (e.g. AprilTag)
  std::vector<common::Pose3d> tag_poses;
  for (const auto& obs : landmarks) {
    if (obs.dof != sensor::LandmarkDoF::kPose6DoF || obs.landmark_id < 0) {
      continue;
    }
    const auto* prior_lm6 = prior_map_->FindLandmark6D(obs.landmark_id);
    if (prior_lm6 == nullptr) {
      continue;
    }
    const common::Pose3d T_imu_sensor = LookupObservationExtrinsic(obs, extrinsics);
    const common::Pose3d T_imu_lm = T_imu_sensor * obs.pose_6d;
    tag_poses.push_back(prior_lm6->T_world_landmark * T_imu_lm.Inverse());
  }

  if (!tag_poses.empty()) {
    // Lie-manifold Karcher mean if multiple 6-DoF tags are observed simultaneously
    common::Pose3d mean_pose = tag_poses.front();
    if (tag_poses.size() > 1) {
      const double inv_m = 1.0 / static_cast<double>(tag_poses.size());
      for (int iter = 0; iter < 5; ++iter) {
        Eigen::Vector3d rot_sum = Eigen::Vector3d::Zero();
        Eigen::Vector3d trans_sum = Eigen::Vector3d::Zero();
        for (const auto& tp : tag_poses) {
          rot_sum += common::LogSO3(mean_pose.rotation.conjugate() * tp.rotation);
          trans_sum += (tp.translation - mean_pose.translation);
        }
        mean_pose.rotation =
            common::NormalizeQuaternionSafe(mean_pose.rotation * common::ExpSO3(inv_m * rot_sum));
        mean_pose.translation += inv_m * trans_sum;
      }
    }
    analytic_pose = mean_pose;
  }

  // 2b. Otherwise check for >= 3 3-DoF Reflective Poles (known IDs or anonymous constellation)
  if (!analytic_pose.has_value()) {
    std::vector<Eigen::Vector3d> known_imu_pts;
    std::vector<Eigen::Vector3d> known_map_pts;
    std::vector<Eigen::Vector3d> anon_imu_pts;

    for (const auto& obs : landmarks) {
      if (obs.dof != sensor::LandmarkDoF::kPosition3DoF || !obs.position_3d.allFinite()) {
        continue;
      }
      const common::Pose3d T_imu_sensor = LookupObservationExtrinsic(obs, extrinsics);
      const Eigen::Vector3d p_imu = T_imu_sensor * obs.position_3d;
      if (obs.landmark_id >= 0) {
        if (const auto* prior_lm3 = prior_map_->FindLandmark3D(obs.landmark_id)) {
          known_imu_pts.push_back(p_imu);
          known_map_pts.push_back(prior_lm3->p_world_landmark);
        }
      } else {
        anon_imu_pts.push_back(p_imu);
      }
    }

    if (known_imu_pts.size() >= 3) {
      common::Pose3d T_svd;
      double rmse = 0.0;
      if (Solve6DoFKabschUmeyama(known_imu_pts, known_map_pts,
                                 config_.min_pole_spread_singular_value, T_svd, &rmse) &&
          rmse <= config_.max_landmark_reproj_rmse_m) {
        analytic_pose = T_svd;
      }
    } else if (anon_imu_pts.size() >= 3 && prior_map_->AllLandmarks3D().size() >= 3 &&
               prior_map_->AllLandmarks3D().size() <= 40) {
      // Pairwise triangle side-length invariant matching for anonymous reflective poles
      const auto& db = prior_map_->AllLandmarks3D();
      const double d01 = (anon_imu_pts[0] - anon_imu_pts[1]).norm();
      const double d02 = (anon_imu_pts[0] - anon_imu_pts[2]).norm();
      const double d12 = (anon_imu_pts[1] - anon_imu_pts[2]).norm();
      const double tol = config_.anonymous_pole_dist_match_tol_m;

      double best_rmse = std::numeric_limits<double>::infinity();
      common::Pose3d best_T;
      bool found = false;

      const std::vector<Eigen::Vector3d> obs_tri = {
          anon_imu_pts[0], anon_imu_pts[1], anon_imu_pts[2]};

      for (size_t i = 0; i < db.size(); ++i) {
        for (size_t j = 0; j < db.size(); ++j) {
          if (j == i ||
              std::abs((db[i].p_world_landmark - db[j].p_world_landmark).norm() - d01) > tol) {
            continue;
          }
          for (size_t k = 0; k < db.size(); ++k) {
            if (k == i || k == j) {
              continue;
            }
            if (std::abs((db[i].p_world_landmark - db[k].p_world_landmark).norm() - d02) > tol ||
                std::abs((db[j].p_world_landmark - db[k].p_world_landmark).norm() - d12) > tol) {
              continue;
            }
            const std::vector<Eigen::Vector3d> map_tri = {
                db[i].p_world_landmark, db[j].p_world_landmark, db[k].p_world_landmark};
            common::Pose3d T_cand;
            double rmse = 0.0;
            if (Solve6DoFKabschUmeyama(obs_tri, map_tri,
                                       config_.min_pole_spread_singular_value, T_cand, &rmse) &&
                rmse <= config_.max_landmark_reproj_rmse_m && rmse < best_rmse) {
              best_rmse = rmse;
              best_T = T_cand;
              found = true;
            }
          }
        }
      }
      if (found) {
        analytic_pose = best_T;
      }
    }
  }

  if (!analytic_pose.has_value()) {
    return out;
  }

  // Refine against PriorMap point cloud if a LiDAR scan is available
  if (scan_in_imu.size() >= 20 && !prior_map_->Empty()) {
    const ScanToMapResult s2m =
        prior_map_->AlignScanToMap(scan_in_imu, *analytic_pose, config_.scan_to_map);
    if (s2m.converged && s2m.inlier_ratio >= config_.min_accept_inlier_ratio &&
        s2m.inlier_rmse_m <= config_.max_accept_rmse_m) {
      out.success = true;
      out.stage = RelocStage::kPriorLandmark;
      out.T_map_imu = s2m.T_map_imu;
      out.pose_covariance = s2m.pose_covariance;
      out.inlier_ratio = s2m.inlier_ratio;
      out.inlier_rmse_m = s2m.inlier_rmse_m;
      out.significance_ratio = 99.0;
      return out;
    }
  } else {
    // Landmark-only analytical initialization when no point cloud is supplied
    out.success = true;
    out.stage = RelocStage::kPriorLandmark;
    out.T_map_imu = *analytic_pose;
    out.pose_covariance = backend::Matrix6d::Identity() * 1e-3;
    out.inlier_ratio = 1.0;
    out.inlier_rmse_m = 0.01;
    out.significance_ratio = 99.0;
    return out;
  }

  return out;
}

// -----------------------------------------------------------------------------
// Stage 3: Pure Point-Cloud Global Descriptor Top-K + Parallel ICP + Significance Test
// -----------------------------------------------------------------------------

RelocalizationResult GlobalRelocalizer::TryDescriptorRelocalize(
    const std::vector<Eigen::Vector3d>& scan_in_imu) const {
  RelocalizationResult out;
  if (!prior_map_ || prior_map_->Empty() || scan_in_imu.size() < 30 ||
      prior_map_->descriptor_index().Size() == 0) {
    return out;
  }

  const auto query_desc = prior_map_->descriptor_index().Extract(scan_in_imu);
  if (!query_desc) {
    return out;
  }

  const auto matches = prior_map_->descriptor_index().QueryTopK(
      *query_desc, config_.descriptor_top_k, config_.min_descriptor_similarity);
  if (matches.empty()) {
    return out;
  }

  // Generate initial SE(3) hypotheses around each Top-K matched place descriptor
  std::vector<common::Pose3d> hypotheses;
  const double d_xy = config_.hypothesis_xy_offset_m;
  const std::vector<Eigen::Vector2d> xy_offsets = {
      {0.0, 0.0},
      {d_xy, 0.0},
      {-d_xy, 0.0},
      {0.0, d_xy},
      {0.0, -d_xy},
  };
  hypotheses.reserve(matches.size() * 3);

  for (size_t mi = 0; mi < matches.size(); ++mi) {
    const auto& m = matches[mi];
    const common::Pose3d* ref_pose = prior_map_->FindDescriptorReferencePose(m.target_id);
    if (ref_pose == nullptr) {
      continue;
    }
    const common::Pose3d T_ref_query_rot(
        common::ExpSO3(Eigen::Vector3d(0.0, 0.0, m.estimated_yaw_rad)),
        Eigen::Vector3d::Zero());
    const common::Pose3d base_pose = (*ref_pose) * T_ref_query_rot;

    hypotheses.push_back(base_pose);
    if (mi < 2) {
      for (size_t oi = 1; oi < xy_offsets.size(); ++oi) {
        common::Pose3d cand = base_pose;
        cand.translation.x() += xy_offsets[oi].x();
        cand.translation.y() += xy_offsets[oi].y();
        hypotheses.push_back(cand);
      }
    }
  }

  if (hypotheses.empty()) {
    return out;
  }

  ScanToMapConfig fast_screen_cfg = config_.scan_to_map;
  fast_screen_cfg.max_source_points = std::min<size_t>(700, config_.scan_to_map.max_source_points);
  const auto aligned = EvaluateHypothesesParallel(scan_in_imu, hypotheses, fast_screen_cfg);
  const auto clusters = ClusterDistinctPoses(aligned);
  if (clusters.empty()) {
    return out;
  }

  const ScanToMapResult& best_screen = clusters.front();
  if (!best_screen.converged || best_screen.inlier_ratio < config_.min_accept_inlier_ratio ||
      best_screen.inlier_rmse_m > config_.max_accept_rmse_m) {
    return out;
  }

  double sig_ratio = 99.0;
  if (clusters.size() >= 2) {
    sig_ratio = best_screen.quality_score / std::max(1e-6, clusters[1].quality_score);
    if (sig_ratio < config_.min_significance_ratio) {
      // Reject ambiguous relocalization (e.g. two distinct symmetric hallways)
      return out;
    }
  }

  // Final full-resolution polish on the winning hypothesis
  ScanToMapConfig polish_cfg = config_.scan_to_map;
  polish_cfg.coarse_iterations = 2;
  const ScanToMapResult best =
      prior_map_->AlignScanToMap(scan_in_imu, best_screen.T_map_imu, polish_cfg);
  if (!best.converged || best.inlier_ratio < config_.min_accept_inlier_ratio ||
      best.inlier_rmse_m > config_.max_accept_rmse_m) {
    return out;
  }

  out.success = true;
  out.stage = RelocStage::kGlobalDescriptor;
  out.T_map_imu = best.T_map_imu;
  out.pose_covariance = best.pose_covariance;
  out.inlier_ratio = best.inlier_ratio;
  out.inlier_rmse_m = best.inlier_rmse_m;
  out.significance_ratio = sig_ratio;
  return out;
}

// -----------------------------------------------------------------------------
// Stage 4: External Manual Initial Pose Hint + Local Multi-Angle Alignment
// -----------------------------------------------------------------------------

RelocalizationResult GlobalRelocalizer::TryManualPoseRelocalize(
    const common::Pose3d& manual_T_map_imu,
    const std::vector<Eigen::Vector3d>& scan_in_imu) const {
  RelocalizationResult out;
  if (!prior_map_ || prior_map_->Empty() || scan_in_imu.size() < 20) {
    return out;
  }

  std::vector<common::Pose3d> hypotheses;
  const int half_steps = std::max(0, config_.manual_yaw_perturb_steps / 2);
  hypotheses.reserve(static_cast<size_t>(2 * half_steps + 1));
  for (int k = -half_steps; k <= half_steps; ++k) {
    const double dyaw = static_cast<double>(k) * config_.manual_yaw_step_rad;
    common::Pose3d cand = manual_T_map_imu;
    cand.rotation = common::NormalizeQuaternionSafe(
        cand.rotation * common::ExpSO3(Eigen::Vector3d(0.0, 0.0, dyaw)));
    hypotheses.push_back(cand);
  }

  const auto aligned = EvaluateHypothesesParallel(scan_in_imu, hypotheses, config_.scan_to_map);
  const auto clusters = ClusterDistinctPoses(aligned);
  if (clusters.empty()) {
    return out;
  }

  const ScanToMapResult& best = clusters.front();
  if (!best.converged || best.inlier_ratio < config_.min_accept_inlier_ratio ||
      best.inlier_rmse_m > config_.max_accept_rmse_m) {
    return out;
  }

  out.success = true;
  out.stage = RelocStage::kManualInitialPose;
  out.T_map_imu = best.T_map_imu;
  out.pose_covariance = best.pose_covariance;
  out.inlier_ratio = best.inlier_ratio;
  out.inlier_rmse_m = best.inlier_rmse_m;
  out.significance_ratio =
      (clusters.size() >= 2) ? (best.quality_score / std::max(1e-6, clusters[1].quality_score))
                             : 99.0;
  return out;
}

// -----------------------------------------------------------------------------
// Priority Cascade Orchestrator
// -----------------------------------------------------------------------------

RelocalizationResult GlobalRelocalizer::Relocalize(
    const RelocalizationRequest& request,
    const sensor::ExtrinsicTree& extrinsics) const {
  // Priority 1: RTK GeoAnchor + Local Heading Grid
  if (request.gnss.has_value()) {
    const auto r1 = TryRtkRelocalize(*request.gnss, request.scan_in_imu, extrinsics);
    if (r1.success) {
      return r1;
    }
  }

  // Priority 2: Prior Landmark Analytical Solver
  if (!request.landmarks.empty()) {
    const auto r2 = TryLandmarkRelocalize(request.landmarks, request.scan_in_imu, extrinsics);
    if (r2.success) {
      return r2;
    }
  }

  // Priority 3: Pure Point-Cloud Global Descriptor Top-K + Best/Second-Best Significance Check
  if (!request.scan_in_imu.empty()) {
    const auto r3 = TryDescriptorRelocalize(request.scan_in_imu);
    if (r3.success) {
      return r3;
    }
  }

  // Priority 4: External Manual Initial Pose Hint
  if (request.manual_pose_hint.has_value()) {
    const auto r4 = TryManualPoseRelocalize(*request.manual_pose_hint, request.scan_in_imu);
    if (r4.success) {
      return r4;
    }
  }

  return RelocalizationResult{};
}

}  // namespace localization
}  // namespace omnicarto
