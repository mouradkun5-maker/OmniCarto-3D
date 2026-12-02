#include "omnicarto/backend/loop_closure_detector.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#if OMNICARTO_HAS_TBB
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#endif

#include "omnicarto/common/logger.h"
#include "omnicarto/frontend/spatial_map.h"

namespace omnicarto {
namespace backend {

namespace {

bool EstimateSurfaceNormal(const std::vector<Eigen::Vector3d>& neighbors,
                           Eigen::Vector3d& out_normal,
                           Eigen::Vector3d& out_centroid) noexcept {
  if (neighbors.size() < 4) {
    return false;
  }
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto& p : neighbors) {
    mean += p;
  }
  const double inv_n = 1.0 / static_cast<double>(neighbors.size());
  mean *= inv_n;

  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (const auto& p : neighbors) {
    const Eigen::Vector3d d = p - mean;
    cov.noalias() += d * d.transpose();
  }
  cov *= inv_n;

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig;
  eig.computeDirect(cov);
  if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < 1e-4) {
    return false;
  }
  out_normal = eig.eigenvectors().col(0);
  out_centroid = mean;
  return true;
}

void EvaluateAlignmentOverlap(const frontend::IVoxMap& target_ivox,
                              const std::vector<Eigen::Vector3d>& source_cloud,
                              const common::Pose3d& T_target_source,
                              double inlier_dist_m,
                              double& out_inlier_ratio,
                              double& out_rmse_m) {
  if (source_cloud.empty()) {
    out_inlier_ratio = 0.0;
    out_rmse_m = std::numeric_limits<double>::infinity();
    return;
  }

  const Eigen::Matrix3d R = T_target_source.RotationMatrix();
  const Eigen::Vector3d t = T_target_source.translation;
  std::vector<Eigen::Vector3d> nn;
  std::vector<double> sq_dists;
  nn.reserve(1);
  sq_dists.reserve(1);

  size_t inliers = 0;
  double sq_sum = 0.0;
  for (const auto& p_src : source_cloud) {
    const Eigen::Vector3d p_tgt = R * p_src + t;
    target_ivox.FindKNearest(p_tgt, 1, inlier_dist_m, nn, &sq_dists);
    if (!sq_dists.empty()) {
      ++inliers;
      sq_sum += sq_dists[0];
    }
  }

  out_inlier_ratio = static_cast<double>(inliers) / static_cast<double>(source_cloud.size());
  out_rmse_m = (inliers > 0) ? std::sqrt(sq_sum / static_cast<double>(inliers))
                             : std::numeric_limits<double>::infinity();
}

}  // namespace

LoopClosureDetector::LoopClosureDetector(const LoopClosureDetectorConfig& config)
    : config_(config) {}

bool LoopClosureDetector::AlignCloudsCoarseToFine(
    const std::vector<Eigen::Vector3d>& target_cloud,
    const std::vector<Eigen::Vector3d>& source_cloud,
    const common::Pose3d& initial_T_target_source,
    common::Pose3d& out_T_target_source,
    double& out_inlier_ratio,
    double& out_fitness_rmse_m) const {
  if (target_cloud.size() < 20 || source_cloud.size() < 20) {
    return false;
  }

  // Build coarse IVox (large voxel size for wide capture basin) and fine IVox on target cloud
  frontend::IVoxConfig coarse_cfg;
  coarse_cfg.resolution_m = std::max(1.5, 0.45 * config_.coarse_correspondence_dist_m);
  coarse_cfg.max_voxels = 20000;
  coarse_cfg.max_points_per_voxel = 25;
  coarse_cfg.min_intra_voxel_point_dist_m = 0.10;
  coarse_cfg.nearby_type = frontend::IVoxNearbyType::kNearby27;
  frontend::IVoxMap coarse_ivox(coarse_cfg);
  coarse_ivox.AddPoints(target_cloud);

  frontend::IVoxConfig fine_cfg;
  fine_cfg.resolution_m = 0.5;
  fine_cfg.max_voxels = 30000;
  fine_cfg.max_points_per_voxel = 25;
  fine_cfg.min_intra_voxel_point_dist_m = 0.05;
  fine_cfg.nearby_type = frontend::IVoxNearbyType::kNearby27;
  frontend::IVoxMap fine_ivox(fine_cfg);
  fine_ivox.AddPoints(target_cloud);

  common::Pose3d T_est = initial_T_target_source;
  std::vector<Eigen::Vector3d> nn;
  nn.reserve(5);

  // Stage A: Coarse Point-to-Point Huber Gauss-Newton ICP (wide convergence basin)
  for (int iter = 0; iter < config_.coarse_icp_iterations; ++iter) {
    const Eigen::Matrix3d R = T_est.RotationMatrix();
    const Eigen::Vector3d t = T_est.translation;

    Matrix6d H = Matrix6d::Zero();
    Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
    size_t count = 0;

    for (const auto& p_s : source_cloud) {
      const Eigen::Vector3d p_t = R * p_s + t;
      coarse_ivox.FindKNearest(p_t, 1, config_.coarse_correspondence_dist_m, nn);
      if (nn.empty()) {
        continue;
      }
      const Eigen::Vector3d res = p_t - nn[0];
      const double err_norm = res.norm();
      const double huber_w = (err_norm <= 1.0) ? 1.0 : (1.0 / err_norm);

      // d(R * Exp(dtheta) * p_s + t + dp)/d[dtheta, dp] = [-R * [p_s]_x, I_3]
      Eigen::Matrix<double, 3, 6> J;
      J.block<3, 3>(0, 0) = -R * common::Hat(p_s);
      J.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();

      H.noalias() += huber_w * (J.transpose() * J);
      g.noalias() -= huber_w * (J.transpose() * res);
      ++count;
    }

    if (count < 10) {
      break;
    }
    H += Matrix6d::Identity() * 1e-3;
    Eigen::LDLT<Matrix6d> ldlt(H);
    if (ldlt.info() != Eigen::Success) {
      break;
    }
    const Eigen::Matrix<double, 6, 1> dx = ldlt.solve(g);
    T_est.rotation =
        common::NormalizeQuaternionSafe(T_est.rotation * common::ExpSO3(dx.head<3>()));
    T_est.translation += dx.tail<3>();
    if (dx.norm() < 1e-4) {
      break;
    }
  }

  // Stage B: Fine Hybrid Point-to-Plane + Point-to-Point Gauss-Newton ICP
  Matrix6d last_fine_H = Matrix6d::Zero();
  for (int iter = 0; iter < config_.fine_icp_iterations; ++iter) {
    const Eigen::Matrix3d R = T_est.RotationMatrix();
    const Eigen::Vector3d t = T_est.translation;

    Matrix6d H = Matrix6d::Zero();
    Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
    size_t count = 0;

    for (const auto& p_s : source_cloud) {
      const Eigen::Vector3d p_t = R * p_s + t;
      fine_ivox.FindKNearest(p_t, 5, config_.fine_correspondence_dist_m, nn);
      if (nn.empty()) {
        continue;
      }

      Eigen::Vector3d normal;
      Eigen::Vector3d centroid;
      if (EstimateSurfaceNormal(nn, normal, centroid)) {
        const double res = normal.dot(p_t - centroid);
        if (std::abs(res) > config_.fine_correspondence_dist_m) {
          continue;
        }
        const double huber_w = (std::abs(res) <= 0.25) ? 1.0 : (0.25 / std::abs(res));
        Eigen::Matrix<double, 6, 1> J_plane;
        J_plane.head<3>() = p_s.cross(R.transpose() * normal);
        J_plane.tail<3>() = normal;

        H.noalias() += huber_w * (J_plane * J_plane.transpose());
        g.noalias() -= (huber_w * res) * J_plane;
        ++count;
      } else {
        // Fallback point-to-point term for corner/pillar features
        const Eigen::Vector3d res = p_t - nn[0];
        const double nrm = res.norm();
        if (nrm > config_.fine_correspondence_dist_m) {
          continue;
        }
        const double w = 0.25 * ((nrm <= 0.25) ? 1.0 : (0.25 / nrm));
        Eigen::Matrix<double, 3, 6> J_pt;
        J_pt.block<3, 3>(0, 0) = -R * common::Hat(p_s);
        J_pt.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
        H.noalias() += w * (J_pt.transpose() * J_pt);
        g.noalias() -= w * (J_pt.transpose() * res);
        ++count;
      }
    }

    if (count < 12) {
      break;
    }
    last_fine_H = H;
    H += Matrix6d::Identity() * 1e-4;
    Eigen::LDLT<Matrix6d> ldlt(H);
    if (ldlt.info() != Eigen::Success) {
      break;
    }
    const Eigen::Matrix<double, 6, 1> dx = ldlt.solve(g);
    T_est.rotation =
        common::NormalizeQuaternionSafe(T_est.rotation * common::ExpSO3(dx.head<3>()));
    T_est.translation += dx.tail<3>();
    if (dx.norm() < 1e-5) {
      break;
    }
  }

  // Reject geometrically degenerate alignments (e.g., matching two featureless ground patches
  // where horizontal X/Y translation eigenvalues of H_tt are near zero!)
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> trans_eig(last_fine_H.block<3, 3>(3, 3));
  if (trans_eig.info() != Eigen::Success || trans_eig.eigenvalues().minCoeff() < 5.0) {
    return false;
  }

  EvaluateAlignmentOverlap(fine_ivox, source_cloud, T_est, config_.inlier_eval_dist_m,
                           out_inlier_ratio, out_fitness_rmse_m);
  out_T_target_source = T_est;

  return (out_inlier_ratio >= config_.min_inlier_ratio) &&
         (out_fitness_rmse_m <= config_.max_fitness_rmse_m);
}

bool LoopClosureDetector::IsPairwiseConsistent(const AcceptedLoopMeta& a,
                                               const AcceptedLoopMeta& b) const noexcept {
  // 4-edge loop cycle: (T_{t_a}^{q_a})^{-1} * T_{odom, t_a}^{t_b} * T_{t_b}^{q_b} * (T_{odom, q_a}^{q_b})^{-1}
  const common::Pose3d T_odom_ta_tb = a.T_odom_target.Inverse() * b.T_odom_target;
  const common::Pose3d T_odom_qa_qb = a.T_odom_query.Inverse() * b.T_odom_query;

  const common::Pose3d T_cycle =
      a.constraint.T_target_query.Inverse() * T_odom_ta_tb *
      b.constraint.T_target_query * T_odom_qa_qb.Inverse();

  const double odom_span =
      T_odom_ta_tb.translation.norm() + T_odom_qa_qb.translation.norm();
  const double allowed_trans =
      config_.pcm_translation_thresh_m + config_.pcm_odom_drift_allowance * odom_span;
  const double trans_err = T_cycle.translation.norm();
  const double rot_err = common::LogSO3(T_cycle.rotation).norm();

  return (trans_err <= allowed_trans) && (rot_err <= config_.pcm_rotation_thresh_rad);
}

std::vector<LoopConstraint> LoopClosureDetector::DetectForSubmap(
    const Submap& query_submap,
    const std::vector<Submap>& historical_submaps,
    const GlobalDescriptorInterface* descriptor_index) {
  std::vector<LoopConstraint> accepted_new;
  if (!query_submap.local_cloud || query_submap.local_cloud->size() < 20) {
    return accepted_new;
  }

  // Index historical submaps by ID
  std::unordered_map<uint64_t, const Submap*> submap_lookup;
  for (const auto& sm : historical_submaps) {
    if (sm.state == SubmapState::kFinished &&
        sm.id + config_.min_submap_id_separation <= query_submap.id &&
        sm.local_cloud && sm.local_cloud->size() >= 20) {
      submap_lookup[sm.id] = &sm;
    }
  }
  if (submap_lookup.empty()) {
    return accepted_new;
  }

  struct CandidateSeed {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    const Submap* target{nullptr};
    std::vector<common::Pose3d> initial_guesses;
  };
  std::unordered_map<uint64_t, CandidateSeed> candidates;

  // 1a. Spatial Euclidean Radius Recall
  struct DistPair {
    double dist{0.0};
    const Submap* submap{nullptr};
  };
  std::vector<DistPair> radius_hits;
  for (const auto& [sid, sm_ptr] : submap_lookup) {
    (void)sid;
    const double d =
        (sm_ptr->T_world_submap.translation - query_submap.T_world_submap.translation).norm();
    if (d <= config_.search_radius_m) {
      radius_hits.push_back(DistPair{d, sm_ptr});
    }
  }
  std::sort(radius_hits.begin(), radius_hits.end(),
            [](const DistPair& a, const DistPair& b) { return a.dist < b.dist; });
  const size_t r_keep = std::min(radius_hits.size(), config_.max_radius_candidates);
  for (size_t i = 0; i < r_keep; ++i) {
    const Submap* tgt = radius_hits[i].submap;
    auto& seed = candidates[tgt->id];
    seed.target = tgt;
    seed.initial_guesses.push_back(tgt->T_world_submap.Inverse() * query_submap.T_world_submap);
  }

  // 1b. Global 3D Descriptor Recall (handles large >30m drift & 180-deg reverse loops!)
  if (descriptor_index != nullptr) {
    std::shared_ptr<GlobalDescriptorData> q_desc = query_submap.descriptor;
    if (!q_desc) {
      q_desc = descriptor_index->Extract(*query_submap.local_cloud);
    }
    if (q_desc) {
      const uint64_t exclude_from =
          (query_submap.id >= config_.min_submap_id_separation)
              ? (query_submap.id - config_.min_submap_id_separation + 1)
              : 0;
      const auto desc_matches = descriptor_index->QueryTopK(
          *q_desc, config_.descriptor_top_k, config_.min_descriptor_similarity, exclude_from);
      for (const auto& m : desc_matches) {
        const auto sit = submap_lookup.find(m.target_id);
        if (sit == submap_lookup.end()) {
          continue;
        }
        auto& seed = candidates[m.target_id];
        seed.target = sit->second;
        // Descriptor-centric initial hypothesis (both submaps anchored locally around robot)
        seed.initial_guesses.emplace_back(
            common::ExpSO3(Eigen::Vector3d(0.0, 0.0, m.estimated_yaw_rad)),
            Eigen::Vector3d::Zero());
        if (seed.initial_guesses.size() == 1) {
          seed.initial_guesses.push_back(
              sit->second->T_world_submap.Inverse() * query_submap.T_world_submap);
        }
      }
    }
  }

  if (candidates.empty()) {
    return accepted_new;
  }

  std::vector<CandidateSeed> cand_list;
  cand_list.reserve(candidates.size());
  for (auto& [cid, seed] : candidates) {
    (void)cid;
    cand_list.push_back(std::move(seed));
  }

  // 2. Multi-threaded Fine ICP + Overlap Verification
  std::vector<std::optional<AcceptedLoopMeta>> eval_results(cand_list.size());
  const auto verify_candidate = [&](size_t idx) {
    const CandidateSeed& seed = cand_list[idx];
    double best_inlier_ratio = 0.0;
    double best_rmse = std::numeric_limits<double>::infinity();
    common::Pose3d best_T;
    bool any_valid = false;

    for (const auto& guess : seed.initial_guesses) {
      common::Pose3d aligned_T;
      double ratio = 0.0;
      double rmse = 0.0;
      if (AlignCloudsCoarseToFine(*seed.target->local_cloud, *query_submap.local_cloud,
                                  guess, aligned_T, ratio, rmse)) {
        if (!any_valid || ratio > best_inlier_ratio ||
            (std::abs(ratio - best_inlier_ratio) < 0.05 && rmse < best_rmse)) {
          any_valid = true;
          best_inlier_ratio = ratio;
          best_rmse = rmse;
          best_T = aligned_T;
        }
      }
    }

    if (!any_valid) {
      return;
    }

    AcceptedLoopMeta meta;
    meta.constraint.target_submap_id = seed.target->id;
    meta.constraint.query_submap_id = query_submap.id;
    meta.constraint.target_anchor_kf_id = seed.target->anchor_keyframe_id;
    meta.constraint.query_anchor_kf_id = query_submap.anchor_keyframe_id;
    meta.constraint.T_target_query = best_T;
    meta.constraint.inlier_ratio = best_inlier_ratio;
    meta.constraint.fitness_rmse_m = best_rmse;

    const double pos_var = std::max(1e-4, best_rmse * best_rmse);
    const double rot_var = std::max(1e-5, 0.25 * pos_var);
    meta.constraint.covariance.setZero();
    meta.constraint.covariance.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * rot_var;
    meta.constraint.covariance.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * pos_var;

    meta.T_odom_target = seed.target->T_odom_submap;
    meta.T_odom_query = query_submap.T_odom_submap;
    eval_results[idx] = meta;
  };

#if OMNICARTO_HAS_TBB
  tbb::parallel_for(tbb::blocked_range<size_t>(0, cand_list.size()),
                    [&](const tbb::blocked_range<size_t>& r) {
                      for (size_t i = r.begin(); i != r.end(); ++i) {
                        verify_candidate(i);
                      }
                    });
#else
  for (size_t i = 0; i < cand_list.size(); ++i) {
    verify_candidate(i);
  }
#endif

  // 3. Pairwise Consistency Maximization (PCM) Verification
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<AcceptedLoopMeta> surviving;
  for (const auto& opt : eval_results) {
    if (opt.has_value()) {
      surviving.push_back(*opt);
    }
  }
  if (surviving.empty()) {
    return accepted_new;
  }

  // Combine historical accepted loops + surviving batch to check pairwise cycle consistency
  std::vector<AcceptedLoopMeta> pool = accepted_history_;
  const size_t hist_count = pool.size();
  pool.insert(pool.end(), surviving.begin(), surviving.end());

  for (size_t i = 0; i < surviving.size(); ++i) {
    const size_t pool_idx = hist_count + i;
    size_t consistent_support = 1;  // Self
    bool conflicts_with_strong_history = false;

    for (size_t j = 0; j < pool.size(); ++j) {
      if (j == pool_idx) {
        continue;
      }
      if (IsPairwiseConsistent(pool[pool_idx], pool[j])) {
        ++consistent_support;
      } else if (j < hist_count) {
        // Check if existing loop is nearby in submap neighborhood: if nearby and inconsistent, reject
        const uint64_t dq = (pool[pool_idx].constraint.query_submap_id >
                             pool[j].constraint.query_submap_id)
                                ? (pool[pool_idx].constraint.query_submap_id -
                                   pool[j].constraint.query_submap_id)
                                : (pool[j].constraint.query_submap_id -
                                   pool[pool_idx].constraint.query_submap_id);
        if (dq <= 5) {
          conflicts_with_strong_history = true;
        }
      }
    }

    if (!conflicts_with_strong_history && consistent_support >= config_.min_pcm_clique_size) {
      accepted_history_.push_back(surviving[i]);
      verified_loops_.push_back(surviving[i].constraint);
      accepted_new.push_back(surviving[i].constraint);
    }
  }

  return accepted_new;
}

void LoopClosureDetector::Clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  accepted_history_.clear();
  verified_loops_.clear();
}

}  // namespace backend
}  // namespace omnicarto
