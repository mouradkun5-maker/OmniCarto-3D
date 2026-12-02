#include "omnicarto/localization/prior_map.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#if OMNICARTO_HAS_TBB
#include <tbb/blocked_range.h>
#include <tbb/parallel_reduce.h>
#endif

namespace omnicarto {
namespace localization {

namespace {

struct NormalEqAccum6d {
  backend::Matrix6d H{backend::Matrix6d::Zero()};
  Eigen::Matrix<double, 6, 1> b{Eigen::Matrix<double, 6, 1>::Zero()};
  double total_loss{0.0};
  size_t valid_count{0};

  void operator+=(const NormalEqAccum6d& rhs) noexcept {
    H += rhs.H;
    b += rhs.b;
    total_loss += rhs.total_loss;
    valid_count += rhs.valid_count;
  }
};

// Fits a local 3D plane from K >= 4 points via closed-form 3x3 covariance eigensolver.
bool FitLocalPlane5(const std::vector<Eigen::Vector3d>& pts,
                    double max_thickness_m,
                    Eigen::Vector3d& out_centroid,
                    Eigen::Vector3d& out_normal) noexcept {
  if (pts.size() < 4) {
    return false;
  }
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto& p : pts) {
    mean += p;
  }
  const double inv_n = 1.0 / static_cast<double>(pts.size());
  mean *= inv_n;

  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for (const auto& p : pts) {
    const Eigen::Vector3d d = p - mean;
    cov.noalias() += d * d.transpose();
  }
  cov *= inv_n;

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
  if (eig.info() != Eigen::Success) {
    return false;
  }
  const Eigen::Vector3d evals = eig.eigenvalues();
  // Require thin direction (evals[0] <= max_thickness^2) and 2D spread (evals[1] > 2.5 * evals[0])
  if (evals(0) > (max_thickness_m * max_thickness_m) ||
      evals(1) <= std::max(1e-6, 2.5 * evals(0))) {
    return false;
  }

  out_centroid = mean;
  out_normal = eig.eigenvectors().col(0);
  const double n_norm = out_normal.norm();
  if (n_norm < 1e-9) {
    return false;
  }
  out_normal /= n_norm;
  return true;
}

std::vector<Eigen::Vector3d> UniformSubsampleCloud(const std::vector<Eigen::Vector3d>& cloud,
                                                   size_t max_points) {
  if (cloud.size() <= max_points || max_points == 0) {
    return cloud;
  }
  const std::vector<Eigen::Vector3d> downsampled = backend::VoxelDownsampleCloud(cloud, 0.25);
  if (downsampled.size() <= max_points) {
    return downsampled;
  }
  std::vector<Eigen::Vector3d> out;
  out.reserve(max_points);
  const double step = static_cast<double>(downsampled.size()) / static_cast<double>(max_points);
  for (size_t i = 0; i < max_points; ++i) {
    const size_t idx =
        std::min(downsampled.size() - 1, static_cast<size_t>(std::floor(i * step)));
    out.push_back(downsampled[idx]);
  }
  return out;
}

}  // namespace

PriorMap::PriorMap(const io::OmapData& omap, const PriorMapConfig& config)
    : config_(config), header_(omap.header) {
  if (!std::isfinite(config_.fine_voxel_size_m) || config_.fine_voxel_size_m <= 0.05) {
    config_.fine_voxel_size_m = 0.40;
  }
  if (!std::isfinite(config_.coarse_chunk_size_m) || config_.coarse_chunk_size_m <= 0.5) {
    config_.coarse_chunk_size_m = 4.0;
  }
  inv_fine_voxel_ = 1.0 / config_.fine_voxel_size_m;
  inv_coarse_chunk_ = 1.0 / config_.coarse_chunk_size_m;

  const double min_intra_sq = config_.min_intra_voxel_dist_m * config_.min_intra_voxel_dist_m;

  // 1. Populate frozen fine spatial hash voxels & coarse spatial chunks
  for (const auto& sm : omap.submaps) {
    if (!sm.local_cloud) {
      continue;
    }
    for (const auto& p_loc : *sm.local_cloud) {
      if (!p_loc.allFinite()) {
        continue;
      }
      const Eigen::Vector3d p_world = sm.T_world_submap * p_loc;
      if (!p_world.allFinite()) {
        continue;
      }

      const VoxelKey fkey = ToFineKey(p_world);
      auto& bucket = fine_voxels_[fkey];
      if (bucket.size() >= config_.max_points_per_voxel) {
        continue;
      }
      bool duplicate = false;
      for (const auto& existing : bucket) {
        if ((existing - p_world).squaredNorm() < min_intra_sq) {
          duplicate = true;
          break;
        }
      }
      if (!duplicate) {
        bucket.push_back(p_world);
        coarse_chunks_[ToCoarseKey(p_world)].push_back(p_world);
        ++total_points_;
      }
    }
  }

  // 2. Build ScanContext3D descriptor database (submaps + densified keyframe origins)
  descriptor_index_ = io::BuildDescriptorIndexFromOmap(omap);
  uint64_t max_desc_id = 0;
  for (const auto& sm : omap.submaps) {
    descriptor_ref_poses_[sm.id] = sm.T_world_submap;
    max_desc_id = std::max(max_desc_id, sm.id);
    if (omap.descriptor_index.entries.empty() && sm.local_cloud && !sm.local_cloud->empty()) {
      descriptor_index_->InsertCloud(sm.id, *sm.local_cloud);
    }
  }

  // Densify descriptor origins along trajectory keyframes (if spaced >= dense_descriptor_spacing_m
  // from existing origins) so arbitrary cold-start positions have a nearby place descriptor!
  if (config_.dense_descriptor_spacing_m > 0.5 && total_points_ > 0) {
    const double min_sep_sq =
        config_.dense_descriptor_spacing_m * config_.dense_descriptor_spacing_m;
    const double extract_radius = descriptor_index_->config().max_radius_m;
    uint64_t next_synthetic_id = max_desc_id + 100000ULL;

    for (const auto& kf : omap.pose_graph.keyframes) {
      bool near_existing = false;
      for (const auto& [did, ref_pose] : descriptor_ref_poses_) {
        (void)did;
        if ((ref_pose.translation - kf.T_world_imu.translation).squaredNorm() < min_sep_sq) {
          near_existing = true;
          break;
        }
      }
      if (near_existing) {
        continue;
      }

      const std::vector<Eigen::Vector3d> world_patch =
          ExtractLocalPoints(kf.T_world_imu.translation, extract_radius);
      if (world_patch.size() < 50) {
        continue;
      }
      const common::Pose3d T_imu_world = kf.T_world_imu.Inverse();
      std::vector<Eigen::Vector3d> local_patch;
      local_patch.reserve(world_patch.size());
      for (const auto& pw : world_patch) {
        local_patch.push_back(T_imu_world * pw);
      }
      const uint64_t syn_id = next_synthetic_id++;
      descriptor_index_->InsertCloud(syn_id, local_patch);
      descriptor_ref_poses_[syn_id] = kf.T_world_imu;
    }
  }

  // 3. Configure GeoAnchor WGS84 converter
  has_geo_anchor_ = omap.header.has_geo_anchor;
  map_in_enu_frame_ = omap.header.map_in_enu_frame;
  geo_origin_lla_ = omap.header.geo_anchor_lla_deg_m;
  if (has_geo_anchor_) {
    wgs84_converter_.SetOriginLla(geo_origin_lla_);
    T_map_enu_ = map_in_enu_frame_ ? common::Pose3d::Identity()
                                   : omap.header.T_enu_local.Inverse();
  }

  // 4. Index Prior Landmarks (6-DoF & 3-DoF)
  landmarks_6d_list_ = omap.landmark_database.landmarks_6d;
  landmarks_3d_list_ = omap.landmark_database.landmarks_3d;
  for (size_t i = 0; i < landmarks_6d_list_.size(); ++i) {
    landmarks_6d_by_id_[landmarks_6d_list_[i].landmark_id] = i;
  }
  for (size_t i = 0; i < landmarks_3d_list_.size(); ++i) {
    landmarks_3d_by_id_[landmarks_3d_list_[i].landmark_id] = i;
  }
}

PriorMap::VoxelKey PriorMap::ToFineKey(const Eigen::Vector3d& p) const noexcept {
  return VoxelKey(static_cast<int>(std::floor(p.x() * inv_fine_voxel_)),
                  static_cast<int>(std::floor(p.y() * inv_fine_voxel_)),
                  static_cast<int>(std::floor(p.z() * inv_fine_voxel_)));
}

PriorMap::VoxelKey PriorMap::ToCoarseKey(const Eigen::Vector3d& p) const noexcept {
  return VoxelKey(static_cast<int>(std::floor(p.x() * inv_coarse_chunk_)),
                  static_cast<int>(std::floor(p.y() * inv_coarse_chunk_)),
                  static_cast<int>(std::floor(p.z() * inv_coarse_chunk_)));
}

void PriorMap::FindKNearest(const Eigen::Vector3d& query_world,
                            size_t k,
                            double max_range_m,
                            std::vector<Eigen::Vector3d>& out_neighbors) const {
  out_neighbors.clear();
  if (k == 0 || !query_world.allFinite() || max_range_m <= 0.0 || fine_voxels_.empty()) {
    return;
  }

  constexpr size_t kMaxStackK = 16;
  const size_t cap_k = std::min(k, kMaxStackK);
  std::array<double, kMaxStackK> best_d2{};
  std::array<Eigen::Vector3d, kMaxStackK> best_pts{};
  size_t count = 0;
  const double max_d2 = max_range_m * max_range_m;

  const VoxelKey center = ToFineKey(query_world);
  const int reach =
      std::clamp(static_cast<int>(std::ceil(max_range_m * inv_fine_voxel_)), 1, 3);

  for (int dx = -reach; dx <= reach; ++dx) {
    for (int dy = -reach; dy <= reach; ++dy) {
      for (int dz = -reach; dz <= reach; ++dz) {
        const auto it =
            fine_voxels_.find(VoxelKey(center.x() + dx, center.y() + dy, center.z() + dz));
        if (it == fine_voxels_.end()) {
          continue;
        }
        for (const auto& cand : it->second) {
          const double d2 = (cand - query_world).squaredNorm();
          const double gate = (count == cap_k) ? best_d2[cap_k - 1] : max_d2;
          if (d2 >= gate) {
            continue;
          }
          size_t pos = count;
          if (count < cap_k) {
            ++count;
          } else {
            pos = cap_k - 1;
          }
          while (pos > 0 && d2 < best_d2[pos - 1]) {
            best_d2[pos] = best_d2[pos - 1];
            best_pts[pos] = best_pts[pos - 1];
            --pos;
          }
          best_d2[pos] = d2;
          best_pts[pos] = cand;
        }
      }
    }
  }

  out_neighbors.resize(count);
  for (size_t i = 0; i < count; ++i) {
    out_neighbors[i] = best_pts[i];
  }
}

std::vector<Eigen::Vector3d> PriorMap::ExtractLocalPoints(const Eigen::Vector3d& center_world,
                                                          double radius_m) const {
  std::vector<Eigen::Vector3d> out;
  if (!center_world.allFinite() || radius_m <= 0.0 || coarse_chunks_.empty()) {
    return out;
  }

  const VoxelKey c_min = ToCoarseKey(center_world.array() - radius_m);
  const VoxelKey c_max = ToCoarseKey(center_world.array() + radius_m);
  const double r2 = radius_m * radius_m;

  for (int cx = c_min.x(); cx <= c_max.x(); ++cx) {
    for (int cy = c_min.y(); cy <= c_max.y(); ++cy) {
      for (int cz = c_min.z(); cz <= c_max.z(); ++cz) {
        const auto it = coarse_chunks_.find(VoxelKey(cx, cy, cz));
        if (it == coarse_chunks_.end()) {
          continue;
        }
        for (const auto& pt : it->second) {
          if ((pt - center_world).squaredNorm() <= r2) {
            out.push_back(pt);
          }
        }
      }
    }
  }
  return out;
}

const common::Pose3d* PriorMap::FindDescriptorReferencePose(uint64_t desc_id) const noexcept {
  const auto it = descriptor_ref_poses_.find(desc_id);
  return (it != descriptor_ref_poses_.end()) ? &(it->second) : nullptr;
}

Eigen::Vector3d PriorMap::Wgs84LlaToMapPosition(const Eigen::Vector3d& lla_deg_m) const {
  if (!has_geo_anchor_) {
    return Eigen::Vector3d::Zero();
  }
  const Eigen::Vector3d p_enu = wgs84_converter_.LlaToEnu(lla_deg_m);
  return T_map_enu_ * p_enu;
}

const backend::ExportedLandmark6D* PriorMap::FindLandmark6D(
    int32_t landmark_id) const noexcept {
  const auto it = landmarks_6d_by_id_.find(landmark_id);
  return (it != landmarks_6d_by_id_.end()) ? &landmarks_6d_list_[it->second] : nullptr;
}

const backend::ExportedLandmark3D* PriorMap::FindLandmark3D(
    int32_t landmark_id) const noexcept {
  const auto it = landmarks_3d_by_id_.find(landmark_id);
  return (it != landmarks_3d_by_id_.end()) ? &landmarks_3d_list_[it->second] : nullptr;
}

ScanToMapResult PriorMap::AlignScanToMap(const std::vector<Eigen::Vector3d>& scan_in_imu,
                                         const common::Pose3d& initial_T_map_imu,
                                         const ScanToMapConfig& reg_config) const {
  ScanToMapResult result;
  result.T_map_imu = initial_T_map_imu;

  if (Empty() || scan_in_imu.size() < 15) {
    return result;
  }

  const std::vector<Eigen::Vector3d> pts =
      UniformSubsampleCloud(scan_in_imu, reg_config.max_source_points);
  if (pts.size() < 15) {
    return result;
  }

  common::Pose3d T_curr = initial_T_map_imu;

  const auto run_stage = [&](int max_iters,
                             double search_radius_m,
                             double trunc_gate_m,
                             double cauchy_scale_m,
                             bool allow_p2p_fallback,
                             backend::Matrix6d* out_hessian) {
    const double inv_c2 = 1.0 / std::max(1e-6, cauchy_scale_m * cauchy_scale_m);

    for (int iter = 0; iter < max_iters; ++iter) {
      const Eigen::Matrix3d R_curr = T_curr.RotationMatrix();

      const auto accumulate_range = [&](size_t begin_idx, size_t end_idx) -> NormalEqAccum6d {
        NormalEqAccum6d local_acc;
        std::vector<Eigen::Vector3d> nbrs;
        nbrs.reserve(8);

        for (size_t i = begin_idx; i < end_idx; ++i) {
          const Eigen::Vector3d& p_imu = pts[i];
          if (!p_imu.allFinite()) {
            continue;
          }
          const Eigen::Vector3d p_world = R_curr * p_imu + T_curr.translation;
          FindKNearest(p_world, 5, search_radius_m, nbrs);
          if (nbrs.empty()) {
            continue;
          }

          Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
          Eigen::Vector3d normal = Eigen::Vector3d::Zero();
          if (nbrs.size() >= 4 &&
              FitLocalPlane5(nbrs, reg_config.max_plane_thickness_m, centroid, normal)) {
            const double nearest_dist = std::sqrt((nbrs[0] - p_world).squaredNorm());
            const double r_plane = normal.dot(p_world - centroid);
            // Hard truncation gate: rejects dynamic objects and newly added static shelves
            if (std::abs(r_plane) > trunc_gate_m || nearest_dist > 1.8 * trunc_gate_m) {
              continue;
            }
            const double w = 1.0 / (1.0 + (r_plane * r_plane) * inv_c2);

            Eigen::Matrix<double, 1, 6> J;
            const Eigen::Vector3d n_imu = R_curr.transpose() * normal;
            J.block<1, 3>(0, 0) = p_imu.cross(n_imu).transpose();
            J.block<1, 3>(0, 3) = normal.transpose();

            local_acc.H.noalias() += w * (J.transpose() * J);
            local_acc.b.noalias() -= (w * r_plane) * J.transpose();
            local_acc.total_loss += 0.5 * (cauchy_scale_m * cauchy_scale_m) *
                                    std::log1p((r_plane * r_plane) * inv_c2);
            ++local_acc.valid_count;
          } else if (allow_p2p_fallback) {
            const Eigen::Vector3d r_vec = p_world - nbrs[0];
            const double d2 = r_vec.squaredNorm();
            if (d2 > (trunc_gate_m * trunc_gate_m)) {
              continue;
            }
            const double w = 0.35 / (1.0 + d2 * inv_c2);

            Eigen::Matrix<double, 3, 6> J3;
            J3.block<3, 3>(0, 0) = -R_curr * common::Hat(p_imu);
            J3.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();

            local_acc.H.noalias() += w * (J3.transpose() * J3);
            local_acc.b.noalias() -= w * (J3.transpose() * r_vec);
            local_acc.total_loss += 0.5 * (cauchy_scale_m * cauchy_scale_m) *
                                    std::log1p(d2 * inv_c2);
            ++local_acc.valid_count;
          }
        }
        return local_acc;
      };

#if OMNICARTO_HAS_TBB
      const NormalEqAccum6d total_acc = tbb::parallel_reduce(
          tbb::blocked_range<size_t>(0, pts.size(), 128),
          NormalEqAccum6d{},
          [&](const tbb::blocked_range<size_t>& r, NormalEqAccum6d init) {
            init += accumulate_range(r.begin(), r.end());
            return init;
          },
          [](NormalEqAccum6d lhs, const NormalEqAccum6d& rhs) {
            lhs += rhs;
            return lhs;
          });
#else
      const NormalEqAccum6d total_acc = accumulate_range(0, pts.size());
#endif

      if (out_hessian != nullptr) {
        *out_hessian = total_acc.H;
      }
      if (total_acc.valid_count < 8) {
        break;
      }

      backend::Matrix6d damped_H =
          0.5 * (total_acc.H + total_acc.H.transpose()) + backend::Matrix6d::Identity() * 1e-3;
      Eigen::LDLT<backend::Matrix6d> ldlt(damped_H);
      if (ldlt.info() != Eigen::Success || (ldlt.vectorD().array() <= 0.0).any()) {
        break;
      }

      const Eigen::Matrix<double, 6, 1> delta = ldlt.solve(total_acc.b);
      if (!delta.allFinite()) {
        break;
      }

      T_curr.rotation =
          common::NormalizeQuaternionSafe(T_curr.rotation * common::ExpSO3(delta.head<3>()));
      T_curr.translation += delta.tail<3>();

      if (delta.norm() < reg_config.convergence_step_eps) {
        break;
      }
    }
  };

  // Stage 1: Coarse pull-in (hybrid Point-to-Plane + Point-to-Point)
  if (reg_config.coarse_iterations > 0) {
    run_stage(reg_config.coarse_iterations,
              reg_config.coarse_max_corr_dist_m,
              reg_config.coarse_max_corr_dist_m,
              reg_config.coarse_cauchy_scale_m,
              true,
              nullptr);
  }

  // Stage 2: Fine precision registration (strictly truncated Point-to-Plane)
  backend::Matrix6d final_H = backend::Matrix6d::Zero();
  run_stage(reg_config.fine_iterations,
            reg_config.fine_neighbor_search_radius_m,
            reg_config.truncation_dist_m,
            reg_config.fine_cauchy_scale_m,
            false,
            &final_H);

  // Evaluate inlier ratio, directional normal coverage & inlier RMSE on the final converged pose
  const Eigen::Matrix3d R_fin = T_curr.RotationMatrix();
  size_t eval_pts = 0;
  size_t inliers = 0;
  double sum_inlier_sq = 0.0;
  Eigen::Vector3d axis_normal_accum = Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector3d> nbrs;
  nbrs.reserve(8);

  for (const auto& p_imu : pts) {
    if (!p_imu.allFinite()) {
      continue;
    }
    ++eval_pts;
    const Eigen::Vector3d p_world = R_fin * p_imu + T_curr.translation;
    FindKNearest(p_world, 5, reg_config.fine_neighbor_search_radius_m, nbrs);
    if (nbrs.empty()) {
      continue;
    }

    double surf_err = std::sqrt((nbrs[0] - p_world).squaredNorm());
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal = Eigen::Vector3d::Zero();
    bool has_plane = false;
    if (nbrs.size() >= 4 &&
        FitLocalPlane5(nbrs, reg_config.max_plane_thickness_m, centroid, normal)) {
      if (surf_err <= 1.8 * reg_config.truncation_dist_m) {
        surf_err = std::abs(normal.dot(p_world - centroid));
        has_plane = true;
      }
    }

    if (surf_err <= reg_config.truncation_dist_m) {
      ++inliers;
      sum_inlier_sq += surf_err * surf_err;
      if (has_plane) {
        axis_normal_accum += normal.cwiseAbs();
      }
    }
  }

  result.T_map_imu = T_curr;
  result.evaluated_points = eval_pts;
  result.inlier_count = inliers;
  result.inlier_ratio =
      (eval_pts > 0) ? (static_cast<double>(inliers) / static_cast<double>(eval_pts)) : 0.0;
  result.inlier_rmse_m =
      (inliers > 0) ? std::sqrt(sum_inlier_sq / static_cast<double>(inliers)) : 1e6;

  // Weight quality score by 3-axis plane normal coverage & sharp inverse-RMSE discrimination so
  // partial 2D/4-face matches (e.g. floor+ceiling+2 walls) score far below full 6-DoF matches!
  const double min_axis_cov =
      (eval_pts > 0) ? (axis_normal_accum.minCoeff() / static_cast<double>(eval_pts)) : 0.0;
  result.quality_score = (result.inlier_ratio * result.inlier_ratio) *
                         (0.25 + 4.0 * min_axis_cov) /
                         (0.015 + result.inlier_rmse_m);

  // Observability & pose covariance estimation from final Gauss-Newton Hessian
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_t(final_H.block<3, 3>(3, 3));
  if (eig_t.info() == Eigen::Success) {
    result.min_translation_eigenvalue = eig_t.eigenvalues().minCoeff();
  }

  const double sigma2 = std::max(4e-4, result.inlier_rmse_m * result.inlier_rmse_m);
  const backend::Matrix6d scaled_info =
      0.5 * (final_H + final_H.transpose()) / sigma2 + backend::Matrix6d::Identity() * 1.0;
  Eigen::LDLT<backend::Matrix6d> cov_ldlt(scaled_info);
  if (cov_ldlt.info() == Eigen::Success && (cov_ldlt.vectorD().array() > 0.0).all()) {
    result.pose_covariance = cov_ldlt.solve(backend::Matrix6d::Identity());
    result.pose_covariance = 0.5 * (result.pose_covariance + result.pose_covariance.transpose());
  }

  result.converged = (result.inlier_ratio >= reg_config.min_valid_inlier_ratio) &&
                     (result.min_translation_eigenvalue >= 3.0) &&
                     std::isfinite(result.inlier_rmse_m) &&
                     (result.inlier_rmse_m <= reg_config.truncation_dist_m);

  return result;
}

}  // namespace localization
}  // namespace omnicarto
