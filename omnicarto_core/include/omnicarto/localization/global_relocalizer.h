#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto/localization/prior_map.h"
#include "omnicarto/sensor/extrinsic_tree.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {
namespace localization {

enum class RelocStage : uint8_t {
  kNone = 0,
  kRtkGeoAnchor = 1,      // Priority 1: RTK GeoAnchor coarse + 360-deg yaw grid fine registration
  kPriorLandmark = 2,     // Priority 2: Analytical 6-DoF Tag or >=3 3-DoF Reflector SVD
  kGlobalDescriptor = 3,  // Priority 3: ScanContext3D Top-K + parallel ICP + Best/Second-Best ratio
  kManualInitialPose = 4, // Priority 4: External manual pose hint + local registration
};

struct GlobalRelocalizerConfig {
  // Stage 1: RTK GeoAnchor + Local Heading Grid Search
  bool allow_rtk_float_reloc{false};
  double rtk_max_hdop{3.0};
  int rtk_yaw_grid_steps{24};  // 15-deg yaw grid across [-pi, pi)

  // Stage 2: Prior Landmark Analytical Solver
  double min_pole_spread_singular_value{0.15};  // Non-collinearity check for >=3 3D poles
  double max_landmark_reproj_rmse_m{0.35};
  double anonymous_pole_dist_match_tol_m{0.20};

  // Stage 3: Pure Point-Cloud Global Descriptor Recall + Parallel Verification
  size_t descriptor_top_k{6};
  double min_descriptor_similarity{0.30};
  double hypothesis_xy_offset_m{2.5};      // Local XY search offsets around candidate origin
  double cluster_merge_trans_m{1.5};       // SE(3) NMS merge radius before Best/Second-Best test
  double cluster_merge_rot_rad{0.30};
  double min_significance_ratio{1.20};     // Best / Second-Best distinct cluster score ratio

  // Stage 4: Manual Initial Pose Hint
  int manual_yaw_perturb_steps{5};         // e.g. {-20, -10, 0, +10, +20} deg
  double manual_yaw_step_rad{0.174533};    // 10 deg

  // Shared acceptance criteria for Scan-to-Map verification
  double min_accept_inlier_ratio{0.35};
  double max_accept_rmse_m{0.15};
  ScanToMapConfig scan_to_map{};

  static GlobalRelocalizerConfig FromSystemConfig(const config::SystemConfig& sys_cfg) {
    GlobalRelocalizerConfig cfg;
    cfg.descriptor_top_k = sys_cfg.algorithm.localization.reloc_descriptor_top_k;
    cfg.min_significance_ratio = sys_cfg.algorithm.localization.reloc_significance_ratio;
    cfg.scan_to_map.truncation_dist_m =
        sys_cfg.algorithm.localization.scan_to_map_truncation_dist_m;
    cfg.min_accept_inlier_ratio = sys_cfg.algorithm.localization.tracking_min_inlier_ratio;
    return cfg;
  }
};

struct alignas(16) RelocalizationRequest {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  std::vector<Eigen::Vector3d> scan_in_imu;
  std::optional<sensor::GnssData> gnss;
  std::vector<sensor::LandmarkObservation> landmarks;
  std::optional<common::Pose3d> manual_pose_hint;
};

struct alignas(16) RelocalizationResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool success{false};
  RelocStage stage{RelocStage::kNone};
  common::Pose3d T_map_imu{};
  backend::Matrix6d pose_covariance{backend::Matrix6d::Identity() * 1e-2};
  double inlier_ratio{0.0};
  double inlier_rmse_m{0.0};
  double significance_ratio{0.0};
};

// Four-stage cascading global relocalizer operating against a frozen `PriorMap`.
//
// Priority order:
//   1. RTK GeoAnchor coarse positioning + TBB parallel 360-deg heading grid Scan-to-Map
//   2. Prior Landmark analytical SE(3) solver (1+ 6-DoF Tag or >=3 3-DoF reflector poles via SVD)
//   3. Global 3D descriptor Top-K recall + TBB parallel fine alignment + Best/Second-Best test
//   4. Manual initial pose hint + local neighborhood Scan-to-Map alignment
//
// Thread-safety: Thread-safe (stateless query methods over immutable PriorMap).
class GlobalRelocalizer {
 public:
  explicit GlobalRelocalizer(std::shared_ptr<const PriorMap> prior_map,
                             const GlobalRelocalizerConfig& config = GlobalRelocalizerConfig{});
  ~GlobalRelocalizer() = default;

  // Executes the full 4-stage priority cascade and returns on the first verified convergence.
  RelocalizationResult Relocalize(const RelocalizationRequest& request,
                                  const sensor::ExtrinsicTree& extrinsics) const;

  // Individual stage entry points (exposed for targeted diagnostics & unit testing):
  RelocalizationResult TryRtkRelocalize(const sensor::GnssData& gnss,
                                        const std::vector<Eigen::Vector3d>& scan_in_imu,
                                        const sensor::ExtrinsicTree& extrinsics) const;

  RelocalizationResult TryLandmarkRelocalize(
      const std::vector<sensor::LandmarkObservation>& landmarks,
      const std::vector<Eigen::Vector3d>& scan_in_imu,
      const sensor::ExtrinsicTree& extrinsics) const;

  RelocalizationResult TryDescriptorRelocalize(
      const std::vector<Eigen::Vector3d>& scan_in_imu) const;

  RelocalizationResult TryManualPoseRelocalize(
      const common::Pose3d& manual_T_map_imu,
      const std::vector<Eigen::Vector3d>& scan_in_imu) const;

  // Solves exact 6-DoF rigid transform T_map_imu from >= 3 non-collinear 3D point correspondences
  // via Kabsch-Umeyama SVD on SO(3) x R^3. Returns false if collinear or < 3 points.
  static bool Solve6DoFKabschUmeyama(const std::vector<Eigen::Vector3d>& pts_in_imu,
                                     const std::vector<Eigen::Vector3d>& pts_in_map,
                                     double min_spread_sv,
                                     common::Pose3d& out_T_map_imu,
                                     double* out_rmse_m = nullptr);

  const GlobalRelocalizerConfig& config() const noexcept { return config_; }

 private:
  std::vector<ScanToMapResult> EvaluateHypothesesParallel(
      const std::vector<Eigen::Vector3d>& scan_in_imu,
      const std::vector<common::Pose3d>& initial_hypotheses,
      const ScanToMapConfig& s2m_cfg) const;

  std::vector<ScanToMapResult> ClusterDistinctPoses(
      const std::vector<ScanToMapResult>& candidates) const;

  std::shared_ptr<const PriorMap> prior_map_;
  GlobalRelocalizerConfig config_;
};

}  // namespace localization
}  // namespace omnicarto
