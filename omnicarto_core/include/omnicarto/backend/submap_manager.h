#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <shared_mutex>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/backend/global_descriptor.h"
#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"

namespace omnicarto {
namespace backend {

enum class SubmapState : uint8_t {
  kActive = 0,
  kFinished = 1,
};

struct alignas(16) Keyframe {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  uint64_t id{0};
  uint64_t submap_id{0};
  common::Timestamp timestamp_ns{0};

  // Raw frontend odometry pose T_odom_imu (used for exact incremental odometry edges).
  common::Pose3d T_odom_imu{};

  // Globally optimized pose T_world_imu (updated by FactorGraphOptimizer).
  common::Pose3d T_world_imu{};

  // Real degeneracy-aware 6x6 pose covariance passed from frontend [rot(3), trans(3)].
  Eigen::Matrix<double, 6, 6> frontend_pose_covariance{
      Eigen::Matrix<double, 6, 6>::Identity() * 1e-3};
  bool is_degenerate{false};

  // Voxel-downsampled point cloud in the keyframe's own IMU frame I_k (zero-copy shared).
  std::shared_ptr<const std::vector<Eigen::Vector3d>> cloud_in_imu;
};

struct alignas(16) Submap {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  uint64_t id{0};
  uint64_t anchor_keyframe_id{0};
  common::Timestamp start_timestamp_ns{0};
  common::Timestamp end_timestamp_ns{0};
  SubmapState state{SubmapState::kActive};

  // Global pose of the submap origin (tracks anchor_keyframe_id's optimized pose).
  common::Pose3d T_world_submap{};
  common::Pose3d T_odom_submap{};

  std::vector<uint64_t> keyframe_ids;

  // Voxel-downsampled point cloud stored rigidly in the submap's local coordinate frame.
  std::shared_ptr<std::vector<Eigen::Vector3d>> local_cloud;
  std::shared_ptr<GlobalDescriptorData> descriptor;
};

struct SubmapManagerConfig {
  double keyframe_translation_m{0.5};
  double keyframe_rotation_rad{0.2618};  // ~15 deg
  double keyframe_max_interval_sec{2.0};
  int submap_keyframe_count{20};
  double submap_voxel_leaf_size_m{0.30};
  double keyframe_voxel_leaf_size_m{0.25};

  static SubmapManagerConfig FromBackendConfig(const config::BackendAlgorithmConfig& cfg) {
    SubmapManagerConfig out;
    out.keyframe_translation_m = cfg.keyframe_translation_m;
    out.keyframe_rotation_rad = cfg.keyframe_rotation_rad;
    out.submap_keyframe_count = cfg.submap_keyframe_count;
    return out;
  }
};

struct KeyframeInsertionResult {
  bool keyframe_created{false};
  Keyframe keyframe{};
  std::optional<Submap> finished_submap;
};

// Downsamples a 3D point cloud using single-pass spatial voxel centroid averaging.
std::vector<Eigen::Vector3d> VoxelDownsampleCloud(const std::vector<Eigen::Vector3d>& input_cloud,
                                                  double leaf_size_m);

// Manages keyframe selection, rigid local submap aggregation, global pose synchronization,
// and automatic 3D global descriptor indexing upon submap completion.
//
// Thread-safety: Thread-safe.
class SubmapManager {
 public:
  explicit SubmapManager(const SubmapManagerConfig& config = SubmapManagerConfig{},
                         std::shared_ptr<GlobalDescriptorInterface> descriptor_extractor = nullptr);
  ~SubmapManager() = default;

  SubmapManager(const SubmapManager&) = delete;
  SubmapManager& operator=(const SubmapManager&) = delete;

  // Checks keyframe trigger criteria (translation / rotation / time / external constraint event).
  bool ShouldCreateKeyframe(common::Timestamp timestamp_ns,
                            const common::Pose3d& T_odom_imu,
                            bool force_external_event = false) const;

  // Attempts to insert a frame; creates a Keyframe when trigger criteria hold, aggregates into
  // the active Submap, and finalizes + extracts descriptor when Submap reaches K keyframes.
  KeyframeInsertionResult TryInsertFrame(
      common::Timestamp timestamp_ns,
      const common::Pose3d& T_odom_imu,
      const common::Pose3d& initial_T_world_imu,
      const Eigen::Matrix<double, 6, 6>& frontend_pose_cov,
      bool is_degenerate,
      const std::vector<Eigen::Vector3d>& cloud_in_imu,
      bool force_external_event = false);

  // Synchronizes optimized global poses from FactorGraphOptimizer back into Keyframes & Submaps
  // without reconstructing any local point clouds.
  void UpdateOptimizedPoses(const std::unordered_map<uint64_t, common::Pose3d>& optimized_kf_poses);

  // Forces the currently active submap (if non-empty) to transition to kFinished (e.g. end of run).
  std::optional<Submap> FinishActiveSubmap();

  std::optional<Keyframe> GetKeyframe(uint64_t kf_id) const;
  std::optional<Keyframe> LatestKeyframe() const;
  std::vector<Keyframe> GetAllKeyframes() const;

  std::optional<Submap> GetSubmap(uint64_t submap_id) const;
  std::vector<Submap> GetFinishedSubmaps() const;
  std::vector<Submap> GetAllSubmaps() const;

  size_t KeyframeCount() const;
  size_t SubmapCount() const;

  const std::shared_ptr<GlobalDescriptorInterface>& descriptor_index() const noexcept {
    return descriptor_index_;
  }

  void Clear();

 private:
  bool ShouldCreateKeyframeUnlocked(common::Timestamp timestamp_ns,
                                    const common::Pose3d& T_odom_imu,
                                    bool force_external_event) const;

  Submap FinalizeSubmapUnlocked(Submap& submap);

  SubmapManagerConfig config_;
  std::shared_ptr<GlobalDescriptorInterface> descriptor_index_;

  mutable std::shared_mutex mutex_;
  uint64_t next_keyframe_id_{0};
  uint64_t next_submap_id_{0};

  std::unordered_map<uint64_t, Keyframe> keyframes_;
  std::vector<uint64_t> ordered_keyframe_ids_;

  std::unordered_map<uint64_t, Submap> submaps_;
  std::vector<uint64_t> ordered_submap_ids_;
  std::optional<uint64_t> active_submap_id_;
};

}  // namespace backend
}  // namespace omnicarto
