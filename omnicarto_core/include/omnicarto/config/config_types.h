#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "omnicarto/common/types.h"
#include "omnicarto/sensor/extrinsic_tree.h"

namespace omnicarto {
namespace config {

enum class PlatformType : uint8_t {
  kUnknown = 0,
  kUav = 1,
  kUgv = 2,
  kLegged = 3,
  kHandheld = 4,
};

enum class SlamMode : uint8_t {
  kUnknown = 0,
  kMapping = 1,
  kPureLocalization = 2,
};

// Reference timestamp anchor for relative per-point timestamps inside a LiDAR scan packet.
enum class LidarPointTimeRef : uint8_t {
  kAuto = 0,       // Auto-detect absolute vs relative offset directly added to header.stamp
  kScanStart = 1,  // header.stamp is the first point time; points are header.stamp + offset
  kScanEnd = 2,    // header.stamp is the last point time; positive offsets are shifted by -max_dt
};

// Raw rigid extrinsic configuration BEFORE normalization so ConfigValidator can verify
// physical unit-norm quaternion validity before normalizing to machine precision.
struct alignas(16) ExtrinsicConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  std::string parent_frame{"imu_link"};
  std::string child_frame;
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  double time_offset_sec{0.0};

  common::Pose3d ToPose3d() const {
    return common::Pose3d(common::NormalizeQuaternionSafe(rotation), translation);
  }

  common::Timestamp TimeOffsetNs() const {
    return common::SecondsToTimestamp(time_offset_sec);
  }
};

struct PlatformConfig {
  PlatformType type{PlatformType::kUgv};
  std::string base_frame_id{"base_link"};
  bool enable_non_holonomic_constraint{false};
  bool enable_wheel_odometry{false};
  bool enable_z_damping{false};
  bool enable_gravity_alignment{true};
  double wheel_slip_chi2_threshold{7.815};  // 3-DoF 95% chi-square gate
};

struct alignas(16) ImuSensorConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  int sensor_id{0};
  std::string frame_id{"imu_link"};
  double rate_hz{200.0};
  double gravity_norm_mps2{9.81};
  bool acc_unit_is_g{false};  // True for IMUs outputting acceleration in g (e.g., Livox Avia)
  bool invert_accel{false};   // True for IMUs outputting negated specific force (a_z ~ -9.81 at rest)
  double acc_scale{1.0};      // Optional explicit multiplier applied to linear_acceleration
  Eigen::Matrix3d accel_noise_cov{Eigen::Matrix3d::Identity() * 1e-3};
  Eigen::Matrix3d gyro_noise_cov{Eigen::Matrix3d::Identity() * 1e-4};
  Eigen::Matrix3d accel_bias_rw_cov{Eigen::Matrix3d::Identity() * 1e-6};
  Eigen::Matrix3d gyro_bias_rw_cov{Eigen::Matrix3d::Identity() * 1e-7};

  double EffectiveAccelScale() const noexcept {
    const double mag = acc_unit_is_g ? (acc_scale * gravity_norm_mps2) : acc_scale;
    return invert_accel ? -mag : mag;
  }
};

struct alignas(16) SelfOcclusionBoxConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool enabled{false};
  Eigen::Vector3d min_bound{-0.3, -0.3, -0.3};
  Eigen::Vector3d max_bound{0.3, 0.3, 0.3};
};

struct alignas(16) LidarSensorConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  int sensor_id{0};
  std::string name{"lidar_0"};
  std::string model{"generic_3d_lidar"};
  double scan_rate_hz{10.0};
  double min_range_m{0.3};
  double max_range_m{80.0};
  double range_noise_std_m{0.02};
  double angle_noise_std_rad{0.001};
  LidarPointTimeRef point_time_reference{LidarPointTimeRef::kAuto};
  SelfOcclusionBoxConfig self_occlusion_box{};
  ExtrinsicConfig extrinsic{};
};

struct alignas(16) WheelOdomSensorConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool enabled{false};
  int sensor_id{0};
  Eigen::Matrix3d velocity_cov{Eigen::Matrix3d::Identity() * 1e-2};
  ExtrinsicConfig extrinsic{};
};

struct alignas(16) GnssSensorConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool enabled{false};
  int sensor_id{0};
  std::string frame_id{"gnss_antenna"};
  std::string parent_frame{"imu_link"};
  Eigen::Vector3d lever_arm_in_imu{Eigen::Vector3d::Zero()};
  double time_offset_sec{0.0};
  double z_cov_scale{2.0};
  double max_hdop{2.5};
};

struct alignas(16) CameraSensorConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  int sensor_id{0};
  std::string name{"camera_0"};
  ExtrinsicConfig extrinsic{};
};

struct alignas(16) SensorRigConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuSensorConfig imu{};
  std::vector<LidarSensorConfig> lidars;
  WheelOdomSensorConfig wheel_odom{};
  GnssSensorConfig gnss{};
  std::vector<CameraSensorConfig> cameras;
};

struct FrontendAlgorithmConfig {
  double slice_period_sec{0.05};              // 20 Hz sliding window slice period
  double latency_guard_sec{0.01};             // Watermark guard for async LiDAR arrivals
  double sensor_offline_timeout_sec{0.5};     // Auxiliary LiDAR dropout fallback timeout
  int ieskf_max_iterations{5};
  double ieskf_convergence_eps{1e-4};
  bool estimate_lidar_extrinsics{false};
  double ivox_resolution_m{0.5};
  size_t ivox_max_voxels{100000};
  double degeneracy_eigenvalue_threshold{100.0};
};

struct BackendAlgorithmConfig {
  double keyframe_translation_m{0.5};
  double keyframe_rotation_rad{0.261799};  // ~15 deg
  int submap_keyframe_count{20};
  bool enable_loop_closure{true};
  bool enable_rtk_fusion{false};
  bool enable_landmark_fusion{false};
};

struct LocalizationAlgorithmConfig {
  double correction_rate_hz{4.0};                      // 2-5 Hz low-rate global correction thread
  size_t fixed_lag_window_size{10};                    // Fixed-lag smoother pose window
  double local_map_extract_radius_m{45.0};             // Radius extracted from frozen prior map
  double scan_to_map_truncation_dist_m{0.30};          // Hard outlier truncation gate
  double max_translation_correction_speed_mps{0.35};   // Max T_map_odom translation drift rate
  double max_rotation_correction_speed_radps{0.25};    // Max T_map_odom rotation drift rate
  double correction_smoothing_alpha{0.35};             // First-order smoothing gain in (0, 1]
  double tracking_min_inlier_ratio{0.35};
  double lost_inlier_ratio_threshold{0.15};
  int lost_consecutive_frames{5};
  size_t reloc_descriptor_top_k{6};
  double reloc_significance_ratio{1.20};
};

struct AlgorithmPresetConfig {
  SlamMode mode{SlamMode::kMapping};
  FrontendAlgorithmConfig frontend{};
  BackendAlgorithmConfig backend{};
  LocalizationAlgorithmConfig localization{};
};

// Complete merged & validated system configuration injected into OmniCarto-3D modules.
// Thread-safety: Thread-compatible (immutable after loading & validation).
struct alignas(16) SystemConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  PlatformConfig platform{};
  SensorRigConfig sensors{};
  AlgorithmPresetConfig algorithm{};

  void NormalizeQuaternions() {
    for (auto& lidar : sensors.lidars) {
      lidar.extrinsic.rotation = common::NormalizeQuaternionSafe(lidar.extrinsic.rotation);
    }
    if (sensors.wheel_odom.enabled) {
      sensors.wheel_odom.extrinsic.rotation =
          common::NormalizeQuaternionSafe(sensors.wheel_odom.extrinsic.rotation);
    }
    for (auto& cam : sensors.cameras) {
      cam.extrinsic.rotation = common::NormalizeQuaternionSafe(cam.extrinsic.rotation);
    }
  }

  // Populates an ExtrinsicTree from the validated sensor rig configuration.
  bool PopulateExtrinsicTree(sensor::ExtrinsicTree& tree,
                             std::string* error_msg = nullptr) const {
    tree.Clear();
    tree.SetReferenceImuFrame(sensors.imu.frame_id);

    if (!tree.RegisterSensor(sensor::SensorModality::kImu,
                             static_cast<uint16_t>(sensors.imu.sensor_id),
                             sensors.imu.frame_id,
                             sensors.imu.frame_id,
                             common::Pose3d::Identity(),
                             0,
                             error_msg)) {
      return false;
    }

    for (const auto& lidar : sensors.lidars) {
      if (!tree.RegisterLidar(static_cast<uint16_t>(lidar.sensor_id),
                              lidar.extrinsic.child_frame,
                              lidar.extrinsic.parent_frame,
                              lidar.extrinsic.ToPose3d(),
                              lidar.extrinsic.TimeOffsetNs(),
                              error_msg)) {
        return false;
      }
    }

    if (sensors.wheel_odom.enabled) {
      if (!tree.RegisterWheelOdom(static_cast<uint16_t>(sensors.wheel_odom.sensor_id),
                                  sensors.wheel_odom.extrinsic.child_frame,
                                  sensors.wheel_odom.extrinsic.parent_frame,
                                  sensors.wheel_odom.extrinsic.ToPose3d(),
                                  sensors.wheel_odom.extrinsic.TimeOffsetNs(),
                                  error_msg)) {
        return false;
      }
    }

    if (sensors.gnss.enabled) {
      if (!tree.RegisterGnssLeverArm(
              static_cast<uint16_t>(sensors.gnss.sensor_id),
              sensors.gnss.frame_id,
              sensors.gnss.parent_frame,
              sensors.gnss.lever_arm_in_imu,
              common::SecondsToTimestamp(sensors.gnss.time_offset_sec),
              error_msg)) {
        return false;
      }
    }

    for (const auto& cam : sensors.cameras) {
      if (!tree.RegisterCamera(static_cast<uint16_t>(cam.sensor_id),
                               cam.extrinsic.child_frame,
                               cam.extrinsic.parent_frame,
                               cam.extrinsic.ToPose3d(),
                               cam.extrinsic.TimeOffsetNs(),
                               error_msg)) {
        return false;
      }
    }

    return true;
  }
};

}  // namespace config
}  // namespace omnicarto
