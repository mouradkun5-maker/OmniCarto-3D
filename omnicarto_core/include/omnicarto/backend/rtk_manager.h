#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/backend/factor_graph_optimizer.h"
#include "omnicarto/common/types.h"
#include "omnicarto/sensor/extrinsic_tree.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {
namespace backend {

// Exact WGS84 Geodetic LLA ([lat_deg, lon_deg, alt_m]) <-> ECEF <-> Local East-North-Up (ENU).
// Thread-safety: Thread-compatible.
class Wgs84Converter {
 public:
  static constexpr double kSemiMajorAxisA = 6378137.0;
  static constexpr double kFlatteningF = 1.0 / 298.257223563;
  static constexpr double kEccentricitySq = kFlatteningF * (2.0 - kFlatteningF);

  Wgs84Converter() = default;
  explicit Wgs84Converter(const Eigen::Vector3d& origin_lla_deg_m);

  void SetOriginLla(const Eigen::Vector3d& origin_lla_deg_m);
  bool HasOrigin() const noexcept { return has_origin_; }
  const Eigen::Vector3d& OriginLla() const noexcept { return origin_lla_; }

  Eigen::Vector3d LlaToEnu(const Eigen::Vector3d& lla_deg_m) const;
  Eigen::Vector3d EnuToLla(const Eigen::Vector3d& enu_m) const;

  static Eigen::Vector3d LlaToEcef(const Eigen::Vector3d& lla_deg_m);
  static Eigen::Vector3d EcefToLla(const Eigen::Vector3d& ecef_m);

 private:
  bool has_origin_{false};
  Eigen::Vector3d origin_lla_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d origin_ecef_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d R_enu_ecef_{Eigen::Matrix3d::Identity()};
};

struct GeoAnchorConfig {
  double min_trajectory_distance_m{12.0};
  size_t min_buffered_samples{8};
  double ransac_inlier_threshold_m{1.2};
  double min_inlier_ratio{0.60};
  int ransac_iterations{120};
};

struct alignas(16) GeoAnchorResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool aligned{false};
  common::Pose3d T_enu_local{};  // 4-DoF rigid transform (x, y, z, yaw) mapping local SLAM -> ENU
  double aligned_yaw_rad{0.0};
  double inlier_rmse_m{0.0};
  double inlier_ratio{0.0};
  std::vector<size_t> inlier_indices;
};

// Buffers initial SLAM + RTK pairs and solves robust 4-DoF (x, y, z, yaw) local-to-ENU alignment
// via RANSAC + 2D SVD/Umeyama (for single-antenna RTK) or immediate alignment (for dual-antenna).
//
// Thread-safety: Thread-compatible (synchronized inside RtkgpsManager).
class GeoAnchorInitializer {
 public:
  struct BufferedPair {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    uint64_t kf_id{0};
    common::Pose3d T_local_imu{};
    Eigen::Vector3d lever_arm_in_imu{Eigen::Vector3d::Zero()};
    Eigen::Vector3d antenna_in_local{Eigen::Vector3d::Zero()};
    Eigen::Vector3d measured_enu{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d enu_covariance{Eigen::Matrix3d::Identity()};
  };

  explicit GeoAnchorInitializer(const GeoAnchorConfig& config = GeoAnchorConfig{});

  // Solves exact 4-DoF (x, y, z, yaw) rigid transform T_enu_local over given point pairs.
  static common::Pose3d Solve4DoFUmeyama(const std::vector<Eigen::Vector3d>& local_pts,
                                         const std::vector<Eigen::Vector3d>& enu_pts,
                                         double* out_yaw_rad = nullptr);

  // Dual-antenna direct static/dynamic initialization.
  GeoAnchorResult InitializeFromDualAntenna(const common::Pose3d& T_local_imu,
                                            const Eigen::Vector3d& lever_arm_in_imu,
                                            const Eigen::Vector3d& measured_enu,
                                            double measured_heading_enu_rad);

  // Appends a single-antenna RTK sample and attempts RANSAC + 4-DoF Umeyama alignment once
  // accumulated travel exceeds `min_trajectory_distance_m`.
  GeoAnchorResult AddSampleAndTryAlign(const BufferedPair& sample);

  const std::vector<BufferedPair>& buffered_samples() const noexcept { return samples_; }
  void Clear();

 private:
  GeoAnchorConfig config_;
  std::vector<BufferedPair> samples_;
  double cumulative_dist_m_{0.0};
};

struct RtkgpsManagerConfig {
  bool allow_rtk_float{false};
  double float_covariance_scale{10.0};
  double max_hdop{2.5};
  uint16_t min_satellites{6};
  double z_covariance_scale{2.0};  // Independent vertical std inflation gamma_z >= 1

  // Kinematic consistency chi^2 gate for NLOS multipath jump rejection
  double kinematic_chi2_threshold{16.266};  // 3-DoF 99.9% gate
  double expected_odom_drift_ratio{0.08};   // Allows up to ~8% local odom step drift before NLOS

  GeoAnchorConfig geo_anchor{};
  RobustKernelSpec robust_kernel{RobustKernelSpec::Cauchy(1.5)};
};

enum class GnssProcessStatus : uint8_t {
  kBufferedForAlignment = 0,
  kInitializedGeoAnchor = 1,
  kAddedFactor = 2,
  kRejectedQualityGate = 3,
  kRejectedMultipathChi2 = 4,
};

struct RtkgpsStats {
  uint64_t total_received{0};
  uint64_t rejected_quality{0};
  uint64_t rejected_multipath{0};
  uint64_t accepted_factors{0};
  bool geo_anchor_locked{false};
  double aligned_yaw_rad{0.0};
};

// End-to-end RTK/GNSS manager handling WGS84->ENU conversion, automatic 4-DoF GeoAnchor
// initialization, lever-arm compensation, Z-axis down-weighting, and NLOS multipath rejection.
//
// Thread-safety: Thread-safe.
class RtkgpsManager {
 public:
  explicit RtkgpsManager(const RtkgpsManagerConfig& config = RtkgpsManagerConfig{});
  ~RtkgpsManager() = default;

  RtkgpsManager(const RtkgpsManager&) = delete;
  RtkgpsManager& operator=(const RtkgpsManager&) = delete;

  // Optional fixed geographic ENU origin (if unset, auto-locks on first high-quality RTK Fix).
  void SetFixedEnuOriginLla(const Eigen::Vector3d& origin_lla_deg_m);

  GnssProcessStatus ProcessGnss(uint64_t kf_id,
                                const common::Pose3d& current_kf_world_pose,
                                const common::Pose3d& current_kf_odom_pose,
                                const sensor::GnssData& gnss,
                                const sensor::ExtrinsicTree& extrinsics,
                                FactorGraphOptimizer& optimizer);

  bool IsGeoAnchorLocked() const;
  std::optional<Eigen::Vector3d> GetEnuOriginLla() const;
  std::optional<common::Pose3d> GetLocalToEnuTransform() const;
  RtkgpsStats GetStats() const;
  void Clear();

 private:
  RtkgpsManagerConfig config_;
  mutable std::mutex mutex_;

  bool fixed_origin_{false};
  Wgs84Converter converter_;
  GeoAnchorInitializer initializer_;

  bool anchor_locked_{false};
  common::Pose3d T_enu_local_{};

  bool has_last_accepted_{false};
  common::Pose3d last_accepted_odom_pose_{};
  Eigen::Vector3d last_accepted_enu_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d last_accepted_cov_{Eigen::Matrix3d::Identity()};

  RtkgpsStats stats_{};
};

}  // namespace backend
}  // namespace omnicarto
