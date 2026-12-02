#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/backend/factor_graph_optimizer.h"
#include "omnicarto/backend/global_descriptor.h"
#include "omnicarto/backend/landmark_manager.h"
#include "omnicarto/backend/rtk_manager.h"
#include "omnicarto/common/types.h"
#include "omnicarto/io/omap_io.h"

namespace omnicarto {
namespace localization {

struct PriorMapConfig {
  double fine_voxel_size_m{0.75};
  double min_intra_voxel_dist_m{0.06};
  size_t max_points_per_voxel{32};
  double coarse_chunk_size_m{4.0};

  // Densify place-recognition descriptors along keyframe poses separated by at least this distance
  // so cold-start ScanContext3D recall works anywhere along the mapped trajectory.
  double dense_descriptor_spacing_m{4.0};
};

struct alignas(16) ScanToMapConfig {
  int coarse_iterations{12};
  double coarse_max_corr_dist_m{2.2};
  double coarse_cauchy_scale_m{0.50};

  int fine_iterations{16};
  double fine_neighbor_search_radius_m{0.85};
  double truncation_dist_m{0.30};       // Hard Trimmed-ICP outlier gate (rejects new obstacles)
  double fine_cauchy_scale_m{0.08};     // Cauchy IRLS scale inside truncation band
  double max_plane_thickness_m{0.10};   // Eigenvalue planarity gate for K=5 local plane fit
  double convergence_step_eps{1e-4};
  size_t max_source_points{1500};
  double min_valid_inlier_ratio{0.22};
};

struct alignas(16) ScanToMapResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool converged{false};
  common::Pose3d T_map_imu{};
  backend::Matrix6d pose_covariance{backend::Matrix6d::Identity() * 1e-2};
  double inlier_ratio{0.0};
  double inlier_rmse_m{1e6};
  double quality_score{0.0};
  double min_translation_eigenvalue{0.0};
  size_t inlier_count{0};
  size_t evaluated_points{0};
};

// Immutable frozen 3D prior map constructed from `.omap` data.
// Provides zero-lock concurrent O(1) K-NN surface queries, O(1) spatial chunk extraction,
// dense ScanContext3D place-recognition lookup, GeoAnchor WGS84 projection, and Landmark lookup.
//
// Thread-safety: Thread-safe (completely immutable after construction).
class PriorMap {
 public:
  explicit PriorMap(const io::OmapData& omap,
                    const PriorMapConfig& config = PriorMapConfig{});
  ~PriorMap() = default;

  PriorMap(const PriorMap&) = delete;
  PriorMap& operator=(const PriorMap&) = delete;

  bool Empty() const noexcept { return total_points_ == 0; }
  size_t TotalPoints() const noexcept { return total_points_; }
  size_t VoxelCount() const noexcept { return fine_voxels_.size(); }

  // Lock-free K-nearest neighbor search over the frozen 27-voxel spatial hash neighborhood.
  void FindKNearest(const Eigen::Vector3d& query_world,
                    size_t k,
                    double max_range_m,
                    std::vector<Eigen::Vector3d>& out_neighbors) const;

  // Extracts local reference map points within `radius_m` of `center_world` using coarse chunks.
  std::vector<Eigen::Vector3d> ExtractLocalPoints(const Eigen::Vector3d& center_world,
                                                  double radius_m) const;

  // Truncated robust Coarse-to-Fine Scan-to-Map registration on SE(3) manifold.
  ScanToMapResult AlignScanToMap(const std::vector<Eigen::Vector3d>& scan_in_imu,
                                 const common::Pose3d& initial_T_map_imu,
                                 const ScanToMapConfig& reg_config = ScanToMapConfig{}) const;

  // Place-recognition descriptor database (maps descriptor_id -> reference pose T_map_ref).
  const backend::ScanContext3D& descriptor_index() const noexcept { return *descriptor_index_; }
  const common::Pose3d* FindDescriptorReferencePose(uint64_t desc_id) const noexcept;

  // Geographic WGS84 -> Map frame projection (available when `HasGeoAnchor()` is true).
  bool HasGeoAnchor() const noexcept { return has_geo_anchor_; }
  const Eigen::Vector3d& GeoAnchorOriginLla() const noexcept { return geo_origin_lla_; }
  Eigen::Vector3d Wgs84LlaToMapPosition(const Eigen::Vector3d& lla_deg_m) const;

  // Prior Landmark lookups.
  const backend::ExportedLandmark6D* FindLandmark6D(int32_t landmark_id) const noexcept;
  const backend::ExportedLandmark3D* FindLandmark3D(int32_t landmark_id) const noexcept;
  const std::vector<backend::ExportedLandmark6D>& AllLandmarks6D() const noexcept {
    return landmarks_6d_list_;
  }
  const std::vector<backend::ExportedLandmark3D>& AllLandmarks3D() const noexcept {
    return landmarks_3d_list_;
  }

  const io::OmapHeader& header() const noexcept { return header_; }

 private:
  using VoxelKey = Eigen::Vector3i;

  struct VoxelKeyHash {
    size_t operator()(const VoxelKey& key) const noexcept {
      return (static_cast<size_t>(static_cast<uint32_t>(key.x())) * 73856093u) ^
             (static_cast<size_t>(static_cast<uint32_t>(key.y())) * 19349669u) ^
             (static_cast<size_t>(static_cast<uint32_t>(key.z())) * 83492791u);
    }
  };

  VoxelKey ToFineKey(const Eigen::Vector3d& p) const noexcept;
  VoxelKey ToCoarseKey(const Eigen::Vector3d& p) const noexcept;

  PriorMapConfig config_;
  io::OmapHeader header_{};
  double inv_fine_voxel_{2.5};
  double inv_coarse_chunk_{0.25};
  size_t total_points_{0};

  std::unordered_map<VoxelKey, std::vector<Eigen::Vector3d>, VoxelKeyHash> fine_voxels_;
  std::unordered_map<VoxelKey, std::vector<Eigen::Vector3d>, VoxelKeyHash> coarse_chunks_;

  std::shared_ptr<backend::ScanContext3D> descriptor_index_;
  std::unordered_map<uint64_t, common::Pose3d> descriptor_ref_poses_;

  bool has_geo_anchor_{false};
  bool map_in_enu_frame_{false};
  Eigen::Vector3d geo_origin_lla_{Eigen::Vector3d::Zero()};
  common::Pose3d T_map_enu_{};
  backend::Wgs84Converter wgs84_converter_;

  std::vector<backend::ExportedLandmark6D> landmarks_6d_list_;
  std::vector<backend::ExportedLandmark3D> landmarks_3d_list_;
  std::unordered_map<int32_t, size_t> landmarks_6d_by_id_;
  std::unordered_map<int32_t, size_t> landmarks_3d_by_id_;
};

}  // namespace localization
}  // namespace omnicarto
