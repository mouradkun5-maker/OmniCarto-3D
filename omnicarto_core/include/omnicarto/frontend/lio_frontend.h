#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/common/ring_buffer.h"
#include "omnicarto/common/timer.h"
#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto/frontend/continuous_deskewer.h"
#include "omnicarto/frontend/degeneracy_detector.h"
#include "omnicarto/frontend/ieskf.h"
#include "omnicarto/frontend/multi_lidar_time_slicer.h"
#include "omnicarto/frontend/spatial_map.h"
#include "omnicarto/sensor/extrinsic_tree.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {
namespace frontend {

struct alignas(16) FrontendOdometryFrame {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  uint64_t frame_id{0};
  common::Timestamp timestamp_ns{0};
  common::Pose3d T_world_imu{};
  Eigen::Vector3d velocity_world{Eigen::Vector3d::Zero()};
  Eigen::Vector3d gyro_bias{Eigen::Vector3d::Zero()};
  Eigen::Vector3d accel_bias{Eigen::Vector3d::Zero()};
  FrontendHealthStatus health{};
  DeskewedPointCloud deskewed_cloud{};
};

// End-to-end tightly-coupled multi-LiDAR inertial-kinematic odometry frontend pipeline:
//   MultiLidarTimeSlicer -> IMU Propagation -> ContinuousDeskewer -> GeneralizedIESKF -> IVoxMap.
//
// Supports runtime PlatformProfile switching (UAV / UGV / LEGGED / HANDHELD) and pluggable
// SpatialMapInterface backends (defaults to IVoxMap).
//
// Thread-safety: Thread-safe for sensor ingestion (AddImu, AddWheelOdom, AddLidarPacket).
class LioFrontend {
 public:
  static constexpr size_t kImuBufferCapacity = 4096;
  static constexpr size_t kWheelBufferCapacity = 1024;
  static constexpr size_t kPoseHistoryCapacity = 1024;

  explicit LioFrontend(const config::SystemConfig& system_config,
                       std::unique_ptr<SpatialMapInterface> custom_map = nullptr);
  ~LioFrontend() = default;

  LioFrontend(const LioFrontend&) = delete;
  LioFrontend& operator=(const LioFrontend&) = delete;

  // Dynamically switches kinematic platform profile (UAV, UGV, LEGGED, HANDHELD).
  void SetPlatformProfile(const config::PlatformConfig& platform_config);
  config::PlatformConfig GetPlatformProfile() const;

  // Explicit initial state seeding (e.g., from static alignment, RTK anchor, or relocalizer).
  void InitializeState(common::Timestamp timestamp_ns, const IeskfState& initial_state);

  void Reset();

  // Thread-safe high-rate IMU ingestion.
  void AddImu(const sensor::ImuData& imu);

  // Thread-safe wheel / legged kinematic velocity odometry ingestion.
  void AddWheelOdom(const sensor::WheelOdomData& wheel_odom);

  // Ingests raw LiDAR packet, triggers ready time slices, runs full LIO estimation & map update,
  // and appends resulting odometry frames to `out_frames` (if non-null). Returns count produced.
  size_t AddLidarPacket(const sensor::PointCloudPacket& packet,
                        std::vector<FrontendOdometryFrame>* out_frames = nullptr);

  std::optional<FrontendOdometryFrame> PopNextOdometryFrame();

  const sensor::ExtrinsicTree& extrinsics() const noexcept { return extrinsics_; }
  sensor::ExtrinsicTree& mutable_extrinsics() noexcept { return extrinsics_; }
  const SpatialMapInterface& spatial_map() const noexcept { return *spatial_map_; }
  const common::TimerCollector& timers() const noexcept { return timers_; }

 private:
  bool AutoInitializeFromImuUnlocked(common::Timestamp start_ts_ns,
                                     common::Timestamp end_ts_ns);

  bool PropagateImuAndBuildSequenceUnlocked(common::Timestamp slice_start_ns,
                                            common::Timestamp slice_end_ns,
                                            ImuPoseSequence& out_pose_seq,
                                            Eigen::Vector3d& out_latest_gyro);

  void ApplyPlatformVelocityConstraintsUnlocked(common::Timestamp prev_ts_ns,
                                                common::Timestamp curr_ts_ns,
                                                const Eigen::Vector3d& latest_gyro);

  void UpdateSpatialMapWithCloudUnlocked(const DeskewedPointCloud& cloud,
                                         const common::Pose3d& T_world_imu);

  static IeskfConfig BuildIeskfConfig(const config::SystemConfig& sys_cfg);
  static ImuNoiseModel BuildImuNoiseForPlatform(const config::ImuSensorConfig& imu_cfg,
                                                config::PlatformType platform_type);

  config::SystemConfig system_config_;
  config::PlatformConfig platform_config_;

  sensor::ExtrinsicTree extrinsics_;
  MultiLidarTimeSlicer slicer_;
  ContinuousDeskewer deskewer_;
  std::unique_ptr<SpatialMapInterface> spatial_map_;

  using ImuRingBuffer = common::RingBuffer<sensor::ImuData, kImuBufferCapacity>;
  using WheelRingBuffer = common::RingBuffer<sensor::WheelOdomData, kWheelBufferCapacity>;
  using PoseRingBuffer = common::RingBuffer<common::StampedPose, kPoseHistoryCapacity>;

  std::unique_ptr<ImuRingBuffer> imu_buffer_;
  std::unique_ptr<WheelRingBuffer> wheel_buffer_;
  std::unique_ptr<PoseRingBuffer> pose_history_;

  mutable std::mutex estimator_mutex_;
  GeneralizedIESKF ieskf_;
  bool map_seeded_{false};
  uint64_t next_frame_id_{0};

  // Pre-allocated workspace buffers to eliminate steady-state heap allocations
  ImuPoseSequence imu_pose_seq_workspace_;
  DeskewedPointCloud deskewed_workspace_;
  std::vector<Eigen::Vector3d> world_points_workspace_;
  std::deque<FrontendOdometryFrame> output_queue_;

  common::TimerCollector timers_;
};

}  // namespace frontend

using frontend::FrontendOdometryFrame;
using frontend::LioFrontend;

}  // namespace omnicarto
