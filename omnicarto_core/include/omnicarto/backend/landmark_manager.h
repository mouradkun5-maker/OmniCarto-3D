#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <unordered_map>

#include <Eigen/Core>

#include "omnicarto/backend/factor_graph_optimizer.h"
#include "omnicarto/common/types.h"
#include "omnicarto/sensor/extrinsic_tree.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {
namespace backend {

struct LandmarkManagerConfig {
  // Adaptive observation variance: sigma^2 = sigma_0^2 + k_d * d^2 + k_alpha * tan^2(alpha)
  double base_pos_std_m{0.02};
  double base_rot_std_rad{0.015};
  double range_variance_coeff_kd{2.0e-4};
  double incidence_variance_coeff_kalpha{1.5e-3};
  double max_clamped_incidence_rad{1.48};  // ~84.8 deg safety cap against tan(pi/2)

  // Anonymous 3-DoF reflective pole data association gates
  double anonymous_assoc_max_dist_m{3.0};
  double anonymous_assoc_pose_std_m{1.2};         // Accounts for accumulated robot pose uncertainty
  double anonymous_assoc_chi2_threshold{11.345};  // 3-DoF 99% gate
  double min_second_best_dist_ratio{1.4};
  int32_t auto_landmark_start_id{10000};

  RobustKernelSpec robust_kernel{RobustKernelSpec::Huber(1.345)};
};

struct alignas(16) ExportedLandmark6D {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  int32_t landmark_id{0};
  bool is_known_survey{false};
  sensor::LandmarkSource source{sensor::LandmarkSource::kCameraTag};
  common::Pose3d T_world_landmark{};
  Matrix6d covariance{Matrix6d::Identity() * 1e-4};
};

struct ExportedLandmark3D {
  int32_t landmark_id{0};
  bool is_known_survey{false};
  sensor::LandmarkSource source{sensor::LandmarkSource::kLidarReflector};
  Eigen::Vector3d p_world_landmark{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d covariance{Eigen::Matrix3d::Identity() * 1e-4};
};

// Manages 6-DoF (fiducial AprilTag/ArUco) and 3-DoF (reflective pole / UWB) landmarks in both
// Known Surveyed Anchoring Mode and Unknown Joint-SLAM Mode (with Mahalanobis data association).
//
// Thread-safety: Thread-safe.
class LandmarkManager {
 public:
  explicit LandmarkManager(const LandmarkManagerConfig& config = LandmarkManagerConfig{});
  ~LandmarkManager() = default;

  LandmarkManager(const LandmarkManager&) = delete;
  LandmarkManager& operator=(const LandmarkManager&) = delete;

  // Imports a known ground-truth 6-DoF landmark (e.g., total-station surveyed AprilTag in CAD frame).
  void RegisterKnownLandmark6D(
      int32_t landmark_id,
      const common::Pose3d& T_world_landmark,
      const Matrix6d& survey_prior_cov = Matrix6d::Identity() * 1e-6);

  // Imports a known ground-truth 3-DoF landmark (e.g., surveyed reflective pole center in CAD frame).
  void RegisterKnownLandmark3D(
      int32_t landmark_id,
      const Eigen::Vector3d& p_world_landmark,
      const Eigen::Matrix3d& survey_prior_cov = Eigen::Matrix3d::Identity() * 1e-6);

  // Computes range & incidence-angle adaptive observation variance:
  //   sigma^2(d, alpha) = sigma_0^2 + k_d * d^2 + k_alpha * tan^2(clamp(|alpha|))
  double ComputeAdaptiveVariance(double sigma0,
                                 double distance_m,
                                 double incidence_angle_rad) const noexcept;

  // Processes a 6-DoF or 3-DoF landmark observation seen from keyframe `kf_id` (current pose
  // `T_world_imu`), converts from sensor frame to IMU frame via `extrinsics`, performs data
  // association if `obs.landmark_id < 0`, and injects node + robust factor into `optimizer`.
  // Returns the resolved landmark_id on success.
  std::optional<int32_t> ProcessObservation(uint64_t kf_id,
                                            const common::Pose3d& current_kf_world_pose,
                                            const sensor::LandmarkObservation& obs,
                                            const sensor::ExtrinsicTree& extrinsics,
                                            FactorGraphOptimizer& optimizer);

  size_t KnownLandmarkCount() const;
  size_t ActiveLandmark3DCount() const;
  size_t ActiveLandmark6DCount() const;
  void ExportLandmarks(const OptimizationSnapshot& snap,
                       std::vector<ExportedLandmark6D>& out_6d,
                       std::vector<ExportedLandmark3D>& out_3d) const;
  void Clear();

 private:
  struct KnownLandmark6D {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    common::Pose3d pose{};
    Matrix6d prior_cov{Matrix6d::Identity() * 1e-6};
  };

  struct KnownLandmark3D {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d prior_cov{Eigen::Matrix3d::Identity() * 1e-6};
  };

  common::Pose3d LookupSensorToImu(const sensor::LandmarkObservation& obs,
                                   const sensor::ExtrinsicTree& extrinsics) const;

  LandmarkManagerConfig config_;
  mutable std::mutex mutex_;

  std::unordered_map<int32_t, KnownLandmark6D> known_6d_;
  std::unordered_map<int32_t, KnownLandmark3D> known_3d_;

  std::unordered_map<int32_t, common::Pose3d> tracked_6d_;
  std::unordered_map<int32_t, Eigen::Vector3d> tracked_3d_;
  int32_t next_auto_id_{10000};
};

}  // namespace backend
}  // namespace omnicarto
