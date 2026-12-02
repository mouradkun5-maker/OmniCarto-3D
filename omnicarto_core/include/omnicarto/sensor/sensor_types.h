#pragma once

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "omnicarto/common/types.h"

namespace omnicarto {
namespace sensor {

// Bitmask flags for per-point semantic/geometric classification in UnifiedPoint.
enum PointFlags : uint32_t {
  kPointFlagNone = 0u,
  kPointFlagValid = 1u << 0,
  kPointFlagStatic = 1u << 1,
  kPointFlagDynamic = 1u << 2,
  kPointFlagGround = 1u << 3,
  kPointFlagReflector = 1u << 4,
  kPointFlagOutlier = 1u << 5,
};

// Cache-line-friendly, 32-byte aligned point primitive unifying mechanical and solid-state LiDARs.
// Layout: 4*4B (x,y,z,intensity) + 8B (timestamp_ns) + 2B (sensor_id) + 2B (ring) + 4B (flags) = 32B.
// Thread-safety: Thread-compatible (POD-like value type).
struct alignas(32) UnifiedPoint {
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
  float intensity{0.0f};
  common::Timestamp timestamp_ns{0};
  uint16_t sensor_id{0};
  uint16_t ring{0};
  uint32_t flags{kPointFlagValid};

  Eigen::Vector3f PositionF() const noexcept { return Eigen::Vector3f(x, y, z); }

  Eigen::Vector3d Position() const noexcept {
    return Eigen::Vector3d(static_cast<double>(x),
                           static_cast<double>(y),
                           static_cast<double>(z));
  }

  bool IsFinite() const noexcept {
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) &&
           std::isfinite(intensity);
  }
};

static_assert(sizeof(UnifiedPoint) == 32,
              "UnifiedPoint must occupy exactly 32 bytes with zero wasted padding.");
static_assert(alignof(UnifiedPoint) == 32,
              "UnifiedPoint must maintain 32-byte memory alignment.");

// Raw or sliced LiDAR point packet.
// Thread-safety: Thread-compatible.
struct PointCloudPacket {
  common::Timestamp timestamp_ns{0};
  uint16_t sensor_id{0};
  std::string frame_id;
  std::vector<UnifiedPoint> points;

  bool Empty() const noexcept { return points.empty(); }
  size_t Size() const noexcept { return points.size(); }
  void Reserve(size_t count) { points.reserve(count); }
};

// Inertial Measurement Unit sample (SI units: m/s^2 and rad/s).
// Thread-safety: Thread-compatible.
struct alignas(16) ImuData {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  common::Timestamp timestamp_ns{0};
  uint16_t sensor_id{0};
  Eigen::Vector3d linear_acceleration{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
  Eigen::Matrix3d linear_acceleration_cov{Eigen::Matrix3d::Identity() * 1e-3};
  Eigen::Matrix3d angular_velocity_cov{Eigen::Matrix3d::Identity() * 1e-4};
  bool has_orientation{false};
};

// Wheel or Legged kinematic odometry velocity/pose measurement.
// Thread-safety: Thread-compatible.
struct alignas(16) WheelOdomData {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  common::Timestamp timestamp_ns{0};
  uint16_t sensor_id{0};
  Eigen::Vector3d linear_velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d velocity_covariance{Eigen::Matrix3d::Identity() * 1e-2};
  common::Pose3d pose{};
  bool has_pose{false};
};

// GNSS / RTK solution quality state.
enum class GnssStatus : uint8_t {
  kNoFix = 0,
  kSingle = 1,
  kDgnss = 2,
  kRtkFloat = 3,
  kRtkFix = 4,
  kDeadReckoning = 5,
};

// GNSS / RTK fix measurement with WGS84 Geodetic LLA and local ENU position covariance.
// Thread-safety: Thread-compatible.
struct alignas(16) GnssData {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  common::Timestamp timestamp_ns{0};
  uint16_t sensor_id{0};
  GnssStatus status{GnssStatus::kNoFix};

  // Geodetic coordinates in WGS84: [latitude_deg, longitude_deg, altitude_m].
  Eigen::Vector3d lla{Eigen::Vector3d::Zero()};

  // 3x3 position covariance in local East-North-Up (ENU) frame [m^2].
  Eigen::Matrix3d position_covariance{Eigen::Matrix3d::Identity()};

  uint16_t num_satellites{0};
  double hdop{99.9};
  double pdop{99.9};

  // Optional dual-antenna heading measurement (yaw in ENU, rad).
  bool has_heading{false};
  double heading_rad{0.0};
  double heading_std_rad{0.0};

  double latitude_deg() const noexcept { return lla.x(); }
  double longitude_deg() const noexcept { return lla.y(); }
  double altitude_m() const noexcept { return lla.z(); }
};

enum class LandmarkDoF : uint8_t {
  kPose6DoF = 0,      // Full SE(3) relative pose (e.g., visual AprilTag / ArUco)
  kPosition3DoF = 1,  // 3D relative position (e.g., LiDAR reflective pole, UWB anchor)
};

enum class LandmarkSource : uint8_t {
  kCameraTag = 0,
  kLidarReflector = 1,
  kUwbAnchor = 2,
  kExternalSurvey = 3,
};

// Unified landmark observation supporting both 6-DoF fiducial poses and 3-DoF point/pole centers.
// Thread-safety: Thread-compatible.
struct alignas(16) LandmarkObservation {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  common::Timestamp timestamp_ns{0};
  uint16_t sensor_id{0};
  int32_t landmark_id{-1};  // -1 indicates anonymous landmark requiring data association
  LandmarkDoF dof{LandmarkDoF::kPose6DoF};
  LandmarkSource source{LandmarkSource::kCameraTag};

  // Active when dof == LandmarkDoF::kPose6DoF (T_sensor_landmark; tangent order [rot(3), trans(3)]).
  common::Pose3d pose_6d{};
  Eigen::Matrix<double, 6, 6> covariance_6d{Eigen::Matrix<double, 6, 6>::Identity() * 1e-3};

  // Active when dof == LandmarkDoF::kPosition3DoF (p_sensor_landmark in sensor frame [m]).
  Eigen::Vector3d position_3d{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d covariance_3d{Eigen::Matrix3d::Identity() * 1e-3};

  // Auxiliary physical metrics for range/incidence-adaptive noise scaling.
  double observation_distance_m{0.0};
  double incidence_angle_rad{0.0};

  static LandmarkObservation Make6DoF(
      common::Timestamp timestamp_ns,
      uint16_t sensor_id,
      int32_t landmark_id,
      const common::Pose3d& T_sensor_landmark,
      const Eigen::Matrix<double, 6, 6>& cov_6d =
          Eigen::Matrix<double, 6, 6>::Identity() * 1e-3,
      LandmarkSource source = LandmarkSource::kCameraTag) {
    LandmarkObservation obs;
    obs.timestamp_ns = timestamp_ns;
    obs.sensor_id = sensor_id;
    obs.landmark_id = landmark_id;
    obs.dof = LandmarkDoF::kPose6DoF;
    obs.source = source;
    obs.pose_6d = T_sensor_landmark;
    obs.covariance_6d = cov_6d;
    obs.observation_distance_m = T_sensor_landmark.translation.norm();
    return obs;
  }

  static LandmarkObservation Make3DoF(
      common::Timestamp timestamp_ns,
      uint16_t sensor_id,
      int32_t landmark_id,
      const Eigen::Vector3d& p_sensor_landmark,
      const Eigen::Matrix3d& cov_3d = Eigen::Matrix3d::Identity() * 1e-3,
      LandmarkSource source = LandmarkSource::kLidarReflector) {
    LandmarkObservation obs;
    obs.timestamp_ns = timestamp_ns;
    obs.sensor_id = sensor_id;
    obs.landmark_id = landmark_id;
    obs.dof = LandmarkDoF::kPosition3DoF;
    obs.source = source;
    obs.position_3d = p_sensor_landmark;
    obs.covariance_3d = cov_3d;
    obs.observation_distance_m = p_sensor_landmark.norm();
    return obs;
  }
};

}  // namespace sensor
}  // namespace omnicarto
