#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/common/types.h"

namespace omnicarto {
namespace sensor {

enum class SensorModality : uint8_t {
  kImu = 0,
  kLidar = 1,
  kWheelOdom = 2,
  kGnss = 3,
  kCamera = 4,
  kBaseFrame = 5,
};

// Rigid-body spatial transform and temporal offset from `source_frame` to `target_frame`:
//   p_target = T_target_source * p_source
//   t_target = t_source + time_offset_ns
struct alignas(16) ExtrinsicCalibration {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  std::string target_frame;
  std::string source_frame;
  common::Pose3d T_target_source{};
  common::Timestamp time_offset_ns{0};

  double time_offset_sec() const noexcept {
    return common::TimestampToSeconds(time_offset_ns);
  }
};

// Unified kinematic & temporal extrinsic tree managing multiple LiDARs, IMUs, WheelOdometers,
// GNSS antenna phase centers (lever arms), Cameras, and robot base frames.
//
// Thread-safety: Thread-safe.
//   - Concurrent read queries use std::shared_lock and O(1) cached lookup for IMU-centric queries.
//   - Registration and online extrinsic refinement acquire std::unique_lock and rebuild cache.
class ExtrinsicTree {
 public:
  explicit ExtrinsicTree(std::string reference_imu_frame = "imu_link");
  ~ExtrinsicTree() = default;

  ExtrinsicTree(const ExtrinsicTree&) = delete;
  ExtrinsicTree& operator=(const ExtrinsicTree&) = delete;

  std::string ReferenceImuFrame() const;
  void SetReferenceImuFrame(const std::string& imu_frame);

  void Clear();

  // Registers or updates a directed rigid transform edge T_parent_child and temporal offset
  // t_parent = t_child + time_offset_ns. Rejects empty frame names, self-loops, or graph cycles.
  bool SetTransform(const std::string& parent_frame,
                    const std::string& child_frame,
                    const common::Pose3d& T_parent_child,
                    common::Timestamp time_offset_ns = 0,
                    std::string* error_msg = nullptr);

  // Registers a typed sensor by ID and connects `sensor_frame` to `parent_frame`.
  bool RegisterSensor(SensorModality modality,
                      uint16_t sensor_id,
                      const std::string& sensor_frame,
                      const std::string& parent_frame,
                      const common::Pose3d& T_parent_sensor,
                      common::Timestamp time_offset_ns = 0,
                      std::string* error_msg = nullptr);

  // Convenience typed registration helpers
  bool RegisterLidar(uint16_t lidar_id,
                     const std::string& lidar_frame,
                     const std::string& parent_frame,
                     const common::Pose3d& T_parent_lidar,
                     common::Timestamp time_offset_ns = 0,
                     std::string* error_msg = nullptr);

  bool RegisterWheelOdom(uint16_t wheel_id,
                         const std::string& wheel_frame,
                         const std::string& parent_frame,
                         const common::Pose3d& T_parent_wheel,
                         common::Timestamp time_offset_ns = 0,
                         std::string* error_msg = nullptr);

  bool RegisterCamera(uint16_t camera_id,
                      const std::string& camera_frame,
                      const std::string& parent_frame,
                      const common::Pose3d& T_parent_camera,
                      common::Timestamp time_offset_ns = 0,
                      std::string* error_msg = nullptr);

  bool RegisterGnssLeverArm(uint16_t gnss_id,
                            const std::string& gnss_frame,
                            const std::string& parent_frame,
                            const Eigen::Vector3d& lever_arm_in_parent,
                            common::Timestamp time_offset_ns = 0,
                            std::string* error_msg = nullptr);

  // Updates an online-refined LiDAR-to-IMU extrinsic (preserves existing time_offset_ns).
  bool UpdateLidarToImu(uint16_t lidar_id, const common::Pose3d& T_imu_lidar);

  // Resolves arbitrary multi-hop transform T_target_source and additive time offset across the tree.
  std::optional<ExtrinsicCalibration> LookupExtrinsic(const std::string& target_frame,
                                                      const std::string& source_frame) const;

  bool HasFrame(const std::string& frame_id) const;

  // Fast O(1) cached queries relative to ReferenceImuFrame() for hot-path frontends/backends:
  std::optional<ExtrinsicCalibration> GetSensorToImu(SensorModality modality,
                                                     uint16_t sensor_id) const;

  std::optional<ExtrinsicCalibration> GetLidarToImu(uint16_t lidar_id) const;
  std::optional<ExtrinsicCalibration> GetWheelToImu(uint16_t wheel_id) const;
  std::optional<ExtrinsicCalibration> GetCameraToImu(uint16_t camera_id) const;
  std::optional<Eigen::Vector3d> GetGnssLeverArmInImu(uint16_t gnss_id) const;

  // Applies soft time-offset synchronization: t_sync = raw_timestamp_ns + t_d (overflow-safe).
  std::optional<common::Timestamp> SyncTimestampToImu(SensorModality modality,
                                                      uint16_t sensor_id,
                                                      common::Timestamp raw_timestamp_ns) const;

  std::vector<uint16_t> RegisteredLidarIds() const;

 private:
  struct SensorKey {
    SensorModality modality{SensorModality::kLidar};
    uint16_t sensor_id{0};

    bool operator==(const SensorKey& other) const noexcept {
      return modality == other.modality && sensor_id == other.sensor_id;
    }
  };

  struct SensorKeyHash {
    size_t operator()(const SensorKey& key) const noexcept {
      return (static_cast<size_t>(key.modality) << 16) ^ static_cast<size_t>(key.sensor_id);
    }
  };

  struct DirectedEdge {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    std::string neighbor_frame;
    common::Pose3d T_current_neighbor{};  // Transforms point from neighbor_frame into current_frame
    common::Timestamp time_offset_ns{0};  // t_current = t_neighbor + time_offset_ns
  };

  std::optional<ExtrinsicCalibration> LookupExtrinsicUnlocked(
      const std::string& target_frame, const std::string& source_frame) const;

  void RebuildImuCacheUnlocked();

  mutable std::shared_mutex mutex_;
  std::string reference_imu_frame_;
  std::unordered_map<std::string, std::vector<DirectedEdge>> adjacency_;
  std::unordered_map<SensorKey, std::string, SensorKeyHash> sensor_frames_;
  std::unordered_map<SensorKey, ExtrinsicCalibration, SensorKeyHash> cached_sensor_to_imu_;
};

}  // namespace sensor
}  // namespace omnicarto
