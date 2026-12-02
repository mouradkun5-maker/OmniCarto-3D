#pragma once

#include <cstddef>
#include <cstdint>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto/frontend/multi_lidar_time_slicer.h"
#include "omnicarto/sensor/extrinsic_tree.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {
namespace frontend {

// Dense IMU forward-propagated pose sequence {T_W^I(tau_j)} ordered by non-decreasing timestamp_ns.
using ImuPoseSequence = std::vector<common::StampedPose>;

struct LidarNoiseParams {
  uint16_t sensor_id{0};
  double range_noise_std_m{0.02};
  double angle_noise_std_rad{0.001};
};

struct DeskewerConfig {
  double default_range_noise_std_m{0.02};
  double default_angle_noise_std_rad{0.001};
  double boundary_tolerance_sec{0.002};  // Allowed endpoint clamping margin around ImuPoseSequence
  size_t parallel_grain_size{1024};      // TBB grain size / OpenMP minimum parallel point count
};

// Motion-compensated 3D point and its propagated 3x3 measurement covariance in the slice-end
// IMU coordinate frame I_k (timestamp = end_timestamp_ns).
// Thread-safety: Thread-compatible (value type).
struct alignas(16) DeskewedPoint {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d covariance{Eigen::Matrix3d::Identity() * 1e-4};
  Eigen::Quaternionf q_end_i{Eigen::Quaternionf::Identity()};  // R_{I_k}^{I_i} for online extrinsic Jacobian
  Eigen::Vector3f raw_lidar_point{Eigen::Vector3f::Zero()};
  float intensity{0.0f};
  uint16_t sensor_id{0};
  uint16_t ring{0};
  uint32_t flags{sensor::kPointFlagValid};

  sensor::UnifiedPoint ToUnifiedPoint(common::Timestamp reference_timestamp_ns) const noexcept {
    sensor::UnifiedPoint pt;
    pt.x = static_cast<float>(position.x());
    pt.y = static_cast<float>(position.y());
    pt.z = static_cast<float>(position.z());
    pt.intensity = intensity;
    pt.timestamp_ns = reference_timestamp_ns;
    pt.sensor_id = sensor_id;
    pt.ring = ring;
    pt.flags = flags;
    return pt;
  }
};

struct alignas(16) DeskewedPointCloud {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  uint64_t slice_id{0};
  common::Timestamp reference_timestamp_ns{0};
  common::Pose3d T_world_imu_end{};
  std::vector<DeskewedPoint> points;

  bool Empty() const noexcept { return points.empty(); }
  size_t Size() const noexcept { return points.size(); }
  void Reserve(size_t count) { points.reserve(count); }
};

// Continuous-time per-point IMU motion deskewer & heterogeneous LiDAR point-covariance estimator.
//
// Projects each point p_{L_m, i} measured at t_i to the slice-end IMU frame I_k at t_k:
//   p_{I_k, i} = (T_W^I(t_k))^{-1} * T_W^I(t_i) * T_I^{L_m} * p_{L_m, i}
// and propagates the physical range/bearing sensor noise model into Sigma_{p_i}^{I_k}.
//
// Thread-safety: Thread-safe.
//   - Noise parameter registration uses std::shared_mutex.
//   - Deskew() snapshots lightweight sensor calibration tables onto the stack before executing
//     lock-free, zero-heap-allocation parallel loops via oneTBB / OpenMP.
class ContinuousDeskewer {
 public:
  explicit ContinuousDeskewer(const DeskewerConfig& config = DeskewerConfig{});
  explicit ContinuousDeskewer(const config::SystemConfig& system_config);
  ~ContinuousDeskewer() = default;

  ContinuousDeskewer(const ContinuousDeskewer&) = delete;
  ContinuousDeskewer& operator=(const ContinuousDeskewer&) = delete;

  bool SetLidarNoiseParams(const LidarNoiseParams& params);

  // Deskews `slice` into `out_cloud` (reuses `out_cloud.points` capacity for zero steady-state
  // heap allocation). Returns false if `imu_poses` is empty, unsorted, fails to cover the slice
  // time interval, or if an active LiDAR extrinsic is missing.
  bool Deskew(const MergedPointSlice& slice,
              const ImuPoseSequence& imu_poses,
              const sensor::ExtrinsicTree& extrinsics,
              DeskewedPointCloud& out_cloud,
              std::string* error_msg = nullptr) const;

  // Computes physical 3x3 point measurement covariance in the sensor's own frame L_m:
  //   Sigma_{L_m} = sigma_r^2 * (w * w^T) + (r * sigma_theta)^2 * (I_3 - w * w^T), w = p / ||p||.
  static Eigen::Matrix3d ComputeSensorFrameCovariance(const Eigen::Vector3d& p_sensor,
                                                      double sigma_range_m,
                                                      double sigma_angle_rad) noexcept;

  // Interpolates T_W^I(t_query) from a sorted ImuPoseSequence via O(log K) binary search + SLERP.
  static common::Pose3d InterpolateImuPoseAt(const ImuPoseSequence& imu_poses,
                                             common::Timestamp t_query) noexcept;

 private:
  DeskewerConfig config_;
  common::Timestamp boundary_tolerance_ns_{2'000'000LL};

  mutable std::shared_mutex mutex_;
  std::unordered_map<uint16_t, LidarNoiseParams> lidar_noise_map_;
};

}  // namespace frontend

using frontend::ContinuousDeskewer;
using frontend::DeskewedPoint;
using frontend::DeskewedPointCloud;
using frontend::DeskewerConfig;
using frontend::ImuPoseSequence;
using frontend::LidarNoiseParams;

}  // namespace omnicarto
