#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/backend/factor_graph_optimizer.h"
#include "omnicarto/backend/global_descriptor.h"
#include "omnicarto/backend/submap_manager.h"
#include "omnicarto/common/types.h"

namespace omnicarto {
namespace backend {

struct alignas(16) LoopConstraint {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  uint64_t target_submap_id{0};
  uint64_t query_submap_id{0};
  uint64_t target_anchor_kf_id{0};
  uint64_t query_anchor_kf_id{0};

  // Relative transform T_target_query (transforms points from query submap into target submap).
  common::Pose3d T_target_query{};
  Matrix6d covariance{Matrix6d::Identity() * 1e-2};

  double inlier_ratio{0.0};
  double fitness_rmse_m{0.0};
};

struct LoopClosureDetectorConfig {
  // Stage 1: Coarse Recall
  uint64_t min_submap_id_separation{3};
  double search_radius_m{35.0};
  size_t max_radius_candidates{4};
  size_t descriptor_top_k{4};
  double min_descriptor_similarity{0.45};

  // Stage 2: Coarse-to-Fine Point-to-Plane / Point-to-Point ICP Verification
  int coarse_icp_iterations{12};
  double coarse_correspondence_dist_m{4.5};
  int fine_icp_iterations{18};
  double fine_correspondence_dist_m{1.2};
  double inlier_eval_dist_m{0.60};
  double min_inlier_ratio{0.45};
  double max_fitness_rmse_m{0.35};

  // Stage 3: Pairwise Consistency Maximization (PCM) outlier loop rejection
  double pcm_translation_thresh_m{2.5};
  double pcm_rotation_thresh_rad{0.20};
  double pcm_odom_drift_allowance{0.08};
  size_t min_pcm_clique_size{1};

  RobustKernelSpec loop_robust_kernel{RobustKernelSpec::Cauchy(1.5)};
};

// Two-stage 3D loop closure detector:
//   1. Coarse Recall: combines spatial Euclidean radius search + ScanContext3D descriptor recall
//   2. Fine Verification: TBB parallel coarse-to-fine Point-to-Plane/Point-to-Point ICP + fitness
//   3. Geometric Verification: Pairwise Consistency Maximization (PCM) cycle check
//
// Thread-safety: Thread-safe.
class LoopClosureDetector {
 public:
  explicit LoopClosureDetector(
      const LoopClosureDetectorConfig& config = LoopClosureDetectorConfig{});
  ~LoopClosureDetector() = default;

  LoopClosureDetector(const LoopClosureDetector&) = delete;
  LoopClosureDetector& operator=(const LoopClosureDetector&) = delete;

  // Detects and verifies loop closures between `query_submap` and historical `candidate_submaps`
  // using `descriptor_index` for global recall. Appends accepted constraints to history and returns
  // newly verified loop constraints.
  std::vector<LoopConstraint> DetectForSubmap(
      const Submap& query_submap,
      const std::vector<Submap>& historical_submaps,
      const GlobalDescriptorInterface* descriptor_index);

  // Runs standalone coarse-to-fine ICP aligning `source_cloud` into `target_cloud` starting from
  // `initial_T_target_source`.
  bool AlignCloudsCoarseToFine(const std::vector<Eigen::Vector3d>& target_cloud,
                               const std::vector<Eigen::Vector3d>& source_cloud,
                               const common::Pose3d& initial_T_target_source,
                               common::Pose3d& out_T_target_source,
                               double& out_inlier_ratio,
                               double& out_fitness_rmse_m) const;

  const std::vector<LoopConstraint>& VerifiedLoops() const { return verified_loops_; }
  void Clear();

 private:
  struct AcceptedLoopMeta {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    LoopConstraint constraint;
    common::Pose3d T_odom_target{};
    common::Pose3d T_odom_query{};
  };

  bool IsPairwiseConsistent(const AcceptedLoopMeta& a, const AcceptedLoopMeta& b) const noexcept;

  LoopClosureDetectorConfig config_;
  mutable std::mutex mutex_;
  std::vector<AcceptedLoopMeta> accepted_history_;
  std::vector<LoopConstraint> verified_loops_;
};

}  // namespace backend
}  // namespace omnicarto
