#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/backend/factor_graph_optimizer.h"
#include "omnicarto/backend/landmark_manager.h"
#include "omnicarto/backend/loop_closure_detector.h"
#include "omnicarto/backend/rtk_manager.h"
#include "omnicarto/backend/submap_manager.h"
#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto/sensor/extrinsic_tree.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {
namespace backend {

struct PoseGraphBackendConfig {
  bool enable_loop_closure{true};
  bool enable_rtk_fusion{true};
  bool enable_landmark_fusion{true};

  SubmapManagerConfig submap{};
  FactorGraphOptimizerConfig optimizer{};
  LandmarkManagerConfig landmark{};
  RtkgpsManagerConfig rtk{};
  LoopClosureDetectorConfig loop_closure{};

  static PoseGraphBackendConfig FromSystemConfig(const config::SystemConfig& sys_cfg) {
    PoseGraphBackendConfig out;
    out.enable_loop_closure = sys_cfg.algorithm.backend.enable_loop_closure;
    out.enable_rtk_fusion = sys_cfg.algorithm.backend.enable_rtk_fusion;
    out.enable_landmark_fusion = sys_cfg.algorithm.backend.enable_landmark_fusion;
    out.submap = SubmapManagerConfig::FromBackendConfig(sys_cfg.algorithm.backend);
    out.rtk.max_hdop = sys_cfg.sensors.gnss.max_hdop;
    out.rtk.z_covariance_scale = sys_cfg.sensors.gnss.z_cov_scale;
    return out;
  }
};

// Top-level global multi-sensor pose-graph SLAM backend orchestrating:
//   - SubmapManager (keyframe selection, rigid local submaps, ScanContext3D indexing)
//   - FactorGraphOptimizer (asynchronous sparse manifold optimization with Huber/Cauchy kernels)
//   - LandmarkManager (6-DoF & 3-DoF known survey anchoring & anonymous data association)
//   - RtkgpsManager (WGS84->ENU, 4-DoF RANSAC-Umeyama GeoAnchor, lever-arm & NLOS gating)
//   - LoopClosureDetector (radius + descriptor recall, TBB coarse-to-fine ICP, PCM verification)
//
// Thread-safety: Thread-safe.
class PoseGraphBackend {
 public:
  explicit PoseGraphBackend(
      const PoseGraphBackendConfig& config = PoseGraphBackendConfig{},
      std::shared_ptr<GlobalDescriptorInterface> custom_descriptor = nullptr);
  ~PoseGraphBackend();

  PoseGraphBackend(const PoseGraphBackend&) = delete;
  PoseGraphBackend& operator=(const PoseGraphBackend&) = delete;

  // Ingests a local frontend odometry frame (carrying the real degeneracy-aware pose covariance!),
  // creates a keyframe when triggered, attaches optional co-observed Landmarks & RTK fixes, and
  // runs submap loop detection when a submap finishes. Returns created keyframe ID if created.
  std::optional<uint64_t> AddFrontendFrame(
      common::Timestamp timestamp_ns,
      const common::Pose3d& T_odom_imu,
      const Matrix6d& frontend_degeneracy_pose_cov,
      bool is_degenerate,
      const std::vector<Eigen::Vector3d>& cloud_in_imu,
      const sensor::ExtrinsicTree& extrinsics,
      const std::vector<sensor::LandmarkObservation>& landmarks = {},
      const std::optional<sensor::GnssData>& gnss = std::nullopt);

  void RegisterKnownLandmark6D(
      int32_t landmark_id,
      const common::Pose3d& T_world_landmark,
      const Matrix6d& survey_prior_cov = Matrix6d::Identity() * 1e-6);

  void RegisterKnownLandmark3D(
      int32_t landmark_id,
      const Eigen::Vector3d& p_world_landmark,
      const Eigen::Matrix3d& survey_prior_cov = Eigen::Matrix3d::Identity() * 1e-6);

  void SetFixedEnuOriginLla(const Eigen::Vector3d& origin_lla_deg_m);

  // Flushes asynchronous optimizer queue and syncs optimized poses into SubmapManager & T_map_odom.
  OptimizationSnapshot FlushAndSync();

  // Offline backpressure: blocks when queued optimizer mutations exceed `max_pending_mutations`
  // and syncs the latest optimized snapshot into SubmapManager & T_map_odom.
  uint64_t PendingOptimizationCount() const;
  void ApplyBackpressure(uint64_t max_pending_mutations);

  // Finalizes active submap, checks final loop closures, and runs full LM global refinement.
  OptimizationSnapshot RunFinalGlobalOptimization();

  common::Pose3d MapToOdomTransform() const;
  std::vector<Keyframe> GetOptimizedKeyframes() const;
  std::vector<Submap> GetSubmaps() const;

  const SubmapManager& submap_manager() const noexcept { return submap_manager_; }
  const FactorGraphOptimizer& optimizer() const noexcept { return optimizer_; }
  const LandmarkManager& landmark_manager() const noexcept { return landmark_manager_; }
  const RtkgpsManager& rtk_manager() const noexcept { return rtk_manager_; }
  const LoopClosureDetector& loop_detector() const noexcept { return loop_detector_; }

 private:
  void RunLoopDetectionForSubmapUnlocked(const Submap& finished_submap);
  void SyncSnapshotToSubmapsUnlocked(const OptimizationSnapshot& snap);

  // Converts world/odom-frame pose covariance of `to_kf` into relative pose covariance expressed
  // in `from_kf`'s local IMU frame for BetweenPoseFactor(from_kf, to_kf).
  static Matrix6d ComputeRelativeOdomCovariance(const common::Pose3d& T_odom_from,
                                                const Matrix6d& frontend_pose_cov_to);

  PoseGraphBackendConfig config_;
  SubmapManager submap_manager_;
  FactorGraphOptimizer optimizer_;
  LandmarkManager landmark_manager_;
  RtkgpsManager rtk_manager_;
  LoopClosureDetector loop_detector_;

  mutable std::mutex backend_mutex_;
  common::Pose3d T_map_odom_{};
  std::optional<Keyframe> prev_keyframe_;
};

}  // namespace backend
}  // namespace omnicarto
