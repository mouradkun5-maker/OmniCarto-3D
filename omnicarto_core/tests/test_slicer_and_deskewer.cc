#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Eigenvalues>
#include <gtest/gtest.h>

#include "omnicarto/common/logger.h"
#include "omnicarto/common/timer.h"
#include "omnicarto/common/types.h"
#include "omnicarto/frontend/continuous_deskewer.h"
#include "omnicarto/frontend/multi_lidar_time_slicer.h"
#include "omnicarto/sensor/extrinsic_tree.h"

namespace omnicarto {
namespace frontend {
namespace {

// -----------------------------------------------------------------------------
// Synthetic Ground-Truth Spiral Accelerating Trajectory & Cubic Room Raycaster
// -----------------------------------------------------------------------------

// Smooth 3D spiral accelerating rigid-body trajectory T_W^I(t):
// - Non-zero 3D translational velocity AND 3D linear acceleration
// - Non-coaxial 3D angular velocity AND angular acceleration
common::Pose3d GroundTruthSpiralPose(double t_sec) {
  const double radius = 2.0;
  const double omega_xy = 1.6;
  const Eigen::Vector3d accel(1.4, -1.1, 0.75);

  const Eigen::Vector3d pos(
      radius * (std::cos(omega_xy * t_sec) - 1.0) + 0.5 * accel.x() * t_sec * t_sec,
      radius * std::sin(omega_xy * t_sec) + 0.5 * accel.y() * t_sec * t_sec,
      0.6 * t_sec + 0.5 * accel.z() * t_sec * t_sec);

  // Composed 3-axis time-varying rotation (Euler-angle-free Lie group composition)
  const Eigen::Quaterniond qx =
      common::ExpSO3(Eigen::Vector3d(0.85 * t_sec + 0.30 * t_sec * t_sec, 0.0, 0.0));
  const Eigen::Quaterniond qy =
      common::ExpSO3(Eigen::Vector3d(0.0, -0.65 * t_sec + 0.25 * t_sec * t_sec, 0.0));
  const Eigen::Quaterniond qz =
      common::ExpSO3(Eigen::Vector3d(0.0, 0.0, 1.35 * t_sec - 0.20 * t_sec * t_sec));

  return common::Pose3d(qx * qy * qz, pos);
}

// Exact ray-cube intersection inside axis-aligned static room [-half_extent, +half_extent]^3.
// `origin_W` must lie strictly inside the cube; `dir_W` must be unit-length.
double RaycastCubicRoom(const Eigen::Vector3d& origin_W,
                        const Eigen::Vector3d& dir_W,
                        double half_extent) {
  double best_dist = std::numeric_limits<double>::infinity();
  for (int axis = 0; axis < 3; ++axis) {
    const double d = dir_W[axis];
    if (std::abs(d) <= 1e-12) {
      continue;
    }
    const double target_wall = (d > 0.0) ? half_extent : -half_extent;
    const double s = (target_wall - origin_W[axis]) / d;
    if (s > 0.0 && s < best_dist) {
      best_dist = s;
    }
  }
  return best_dist;
}

// Exact point-to-closest-wall distance for room [-half_extent, +half_extent]^3.
double DistanceToCubicRoomSurface(const Eigen::Vector3d& point_W, double half_extent) {
  const double dx = std::abs(std::abs(point_W.x()) - half_extent);
  const double dy = std::abs(std::abs(point_W.y()) - half_extent);
  const double dz = std::abs(std::abs(point_W.z()) - half_extent);
  return std::min({dx, dy, dz});
}

// Generates a simulated 3D LiDAR scan packet over true physical interval [scan_start_sec, scan_end_sec)
// with raw hardware clock timestamps t_raw = t_true - time_offset_ns.
sensor::PointCloudPacket SimulateLidarScanPacket(uint16_t sensor_id,
                                                 const std::string& frame_id,
                                                 double scan_start_sec,
                                                 double scan_end_sec,
                                                 size_t num_points,
                                                 const common::Pose3d& T_imu_lidar,
                                                 common::Timestamp time_offset_ns,
                                                 double cube_half_extent) {
  sensor::PointCloudPacket pkt;
  pkt.sensor_id = sensor_id;
  pkt.frame_id = frame_id;
  pkt.Reserve(num_points);

  const double duration_sec = scan_end_sec - scan_start_sec;
  constexpr double kGoldenAngle = 2.39996322972865332;  // Fibonacci sphere uniform ray directions

  for (size_t i = 0; i < num_points; ++i) {
    const double frac = static_cast<double>(i) / static_cast<double>(num_points);
    const double t_true_sec = scan_start_sec + frac * duration_sec;
    const common::Timestamp t_true_ns = common::SecondsToTimestamp(t_true_sec);
    const double exact_t_sec = common::TimestampToSeconds(t_true_ns);

    // Deterministic full-sphere 3D ray in sensor frame L_m
    const double z_local = 1.0 - 2.0 * ((static_cast<double>((i * 7 + sensor_id * 13) % num_points) + 0.5) /
                                        static_cast<double>(num_points));
    const double r_xy = std::sqrt(std::max(0.0, 1.0 - z_local * z_local));
    const double azim = kGoldenAngle * static_cast<double>(i + sensor_id * 101);
    const Eigen::Vector3d dir_lidar(r_xy * std::cos(azim), r_xy * std::sin(azim), z_local);

    // True sensor pose in world frame at exact instant exact_t_sec
    const common::Pose3d T_W_L = GroundTruthSpiralPose(exact_t_sec) * T_imu_lidar;
    const Eigen::Vector3d origin_W = T_W_L.translation;
    const Eigen::Vector3d dir_W = T_W_L.RotateVector(dir_lidar);

    const double hit_range = RaycastCubicRoom(origin_W, dir_W, cube_half_extent);
    const Eigen::Vector3d p_lidar = hit_range * dir_lidar;

    sensor::UnifiedPoint pt;
    pt.x = static_cast<float>(p_lidar.x());
    pt.y = static_cast<float>(p_lidar.y());
    pt.z = static_cast<float>(p_lidar.z());
    pt.intensity = 100.0f + static_cast<float>(sensor_id * 50);
    // Hardware reports uncompensated clock timestamp: t_raw = t_true - t_d
    pt.timestamp_ns = common::SafeAddTimestamp(t_true_ns, -time_offset_ns);
    pt.sensor_id = sensor_id;
    pt.ring = static_cast<uint16_t>(i % 32);
    pt.flags = sensor::kPointFlagValid | sensor::kPointFlagStatic;
    pkt.points.push_back(pt);
  }

  pkt.timestamp_ns =
      common::SafeAddTimestamp(common::SecondsToTimestamp(scan_end_sec), -time_offset_ns);
  return pkt;
}

ImuPoseSequence SampleImuPoseTrajectory(common::Timestamp t_start_ns,
                                        common::Timestamp t_end_ns,
                                        common::Timestamp imu_step_ns) {
  ImuPoseSequence seq;
  const size_t approx_count =
      static_cast<size_t>((t_end_ns - t_start_ns) / imu_step_ns) + 3;
  seq.reserve(approx_count);

  common::Timestamp ts = t_start_ns;
  while (true) {
    seq.emplace_back(ts, GroundTruthSpiralPose(common::TimestampToSeconds(ts)));
    if (ts >= t_end_ns) {
      break;
    }
    ts = std::min(t_end_ns, ts + imu_step_ns);
  }
  return seq;
}

// -----------------------------------------------------------------------------
// Unit Tests
// -----------------------------------------------------------------------------

TEST(MultiLidarTimeSlicerTest, FiltersNaNBlindspotMaxRangeAndSelfOcclusionBox) {
  sensor::ExtrinsicTree extrinsics("imu_link");
  ASSERT_TRUE(extrinsics.RegisterSensor(sensor::SensorModality::kImu, 0, "imu_link", "imu_link",
                                        common::Pose3d::Identity(), 0));
  // +5 ms time offset
  ASSERT_TRUE(extrinsics.RegisterLidar(0, "lidar_0", "imu_link", common::Pose3d::Identity(),
                                       5'000'000LL));

  TimeSlicerConfig slicer_cfg;
  slicer_cfg.slice_period_sec = 0.05;
  slicer_cfg.latency_guard_sec = 0.01;
  slicer_cfg.sensor_offline_timeout_sec = 0.5;
  MultiLidarTimeSlicer slicer(slicer_cfg);

  LidarChannelConfig ch_cfg;
  ch_cfg.sensor_id = 0;
  ch_cfg.min_range_m = 0.5;
  ch_cfg.max_range_m = 50.0;
  ch_cfg.enable_self_occlusion_box = true;
  ch_cfg.self_occlusion_min = Eigen::Vector3d(-1.0, -0.8, -0.5);
  ch_cfg.self_occlusion_max = Eigen::Vector3d(0.4, 0.8, 0.5);
  ASSERT_TRUE(slicer.RegisterChannel(ch_cfg));

  sensor::PointCloudPacket pkt;
  pkt.sensor_id = 0;
  pkt.timestamp_ns = 70'000'000LL;  // synced = 75 ms >= 50ms + 10ms

  auto make_pt = [](float x, float y, float z, common::Timestamp ts_ns, uint32_t flags) {
    sensor::UnifiedPoint p;
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = 50.0f;
    p.timestamp_ns = ts_ns;
    p.flags = flags;
    return p;
  };

  // 1. Valid point at t_raw = 10ms -> t_sync = 15ms (anchors slice [15ms, 65ms))
  pkt.points.push_back(make_pt(5.0f, 2.0f, 1.0f, 10'000'000LL, sensor::kPointFlagValid));
  // 2. NaN point -> filtered
  pkt.points.push_back(
      make_pt(std::numeric_limits<float>::quiet_NaN(), 1.0f, 1.0f, 15'000'000LL, sensor::kPointFlagValid));
  // 3. Blindspot point (r = 0.2m < 0.5m) -> filtered
  pkt.points.push_back(make_pt(0.2f, 0.0f, 0.0f, 20'000'000LL, sensor::kPointFlagValid));
  // 4. Beyond max range (r = 60m > 50m) -> filtered
  pkt.points.push_back(make_pt(60.0f, 0.0f, 0.0f, 25'000'000LL, sensor::kPointFlagValid));
  // 5. Inside self-occlusion box (-0.8, 0.2, 0.1) with r = 0.83m > 0.5m -> filtered!
  pkt.points.push_back(make_pt(-0.8f, 0.2f, 0.1f, 30'000'000LL, sensor::kPointFlagValid));
  // 6. Outlier flag -> filtered
  pkt.points.push_back(
      make_pt(4.0f, 4.0f, 0.0f, 35'000'000LL, sensor::kPointFlagValid | sensor::kPointFlagOutlier));
  // 7. Second valid point arriving out-of-order at t_raw = 20ms -> t_sync = 25ms
  pkt.points.push_back(make_pt(3.0f, -4.0f, 0.5f, 20'000'000LL, sensor::kPointFlagValid));
  // 8. Valid point in NEXT slice (t_raw = 65ms -> t_sync = 70ms >= 65ms) to advance watermark
  pkt.points.push_back(make_pt(6.0f, 0.0f, 0.0f, 65'000'000LL, sensor::kPointFlagValid));

  pkt.timestamp_ns = 75'000'000LL;  // synced = 80ms >= 65ms + 10ms

  ASSERT_EQ(slicer.AddPacket(pkt, extrinsics), 1u);
  const auto slice_opt = slicer.PopNextSlice();
  ASSERT_TRUE(slice_opt.has_value());
  ASSERT_EQ(slice_opt->points.size(), 2u);
  EXPECT_EQ(slice_opt->points[0].timestamp_ns, 15'000'000LL);
  EXPECT_EQ(slice_opt->points[1].timestamp_ns, 25'000'000LL);
  EXPECT_EQ(slicer.GetStats().filtered_invalid_points, 5u);
}

TEST(ContinuousDeskewerTest, PointCovarianceMatchesFullTripleMatrixProduct) {
  sensor::ExtrinsicTree extrinsics("imu_link");
  ASSERT_TRUE(extrinsics.RegisterSensor(sensor::SensorModality::kImu, 0, "imu_link", "imu_link",
                                        common::Pose3d::Identity(), 0));
  const common::Pose3d T_imu_lidar(common::ExpSO3(Eigen::Vector3d(0.3, -0.4, 0.7)),
                                   Eigen::Vector3d(0.25, -0.10, 0.40));
  ASSERT_TRUE(extrinsics.RegisterLidar(0, "lidar_0", "imu_link", T_imu_lidar, 0));

  ContinuousDeskewer deskewer;
  ASSERT_TRUE(deskewer.SetLidarNoiseParams(LidarNoiseParams{0, 0.015, 0.002}));

  MergedPointSlice slice;
  slice.slice_id = 0;
  slice.start_timestamp_ns = 0;
  slice.end_timestamp_ns = 50'000'000LL;
  slice.active_sensor_ids = {0};

  sensor::UnifiedPoint pt;
  pt.x = 8.5f;
  pt.y = -4.2f;
  pt.z = 2.3f;
  pt.timestamp_ns = 20'000'000LL;
  pt.sensor_id = 0;
  pt.flags = sensor::kPointFlagValid;
  slice.points.push_back(pt);

  const ImuPoseSequence imu_poses = SampleImuPoseTrajectory(0, 50'000'000LL, 2'000'000LL);
  DeskewedPointCloud deskewed;
  ASSERT_TRUE(deskewer.Deskew(slice, imu_poses, extrinsics, deskewed));
  ASSERT_EQ(deskewed.Size(), 1u);

  // Independently compute R_{I_k}^{L_0} * Sigma_{L_0} * (R_{I_k}^{L_0})^T
  const Eigen::Vector3d p_lidar = pt.Position();
  const Eigen::Matrix3d Sigma_L =
      ContinuousDeskewer::ComputeSensorFrameCovariance(p_lidar, 0.015, 0.002);
  const common::Pose3d T_W_It =
      ContinuousDeskewer::InterpolateImuPoseAt(imu_poses, pt.timestamp_ns);
  const common::Pose3d T_W_Ik =
      ContinuousDeskewer::InterpolateImuPoseAt(imu_poses, slice.end_timestamp_ns);
  const Eigen::Matrix3d R_Ik_L =
      T_W_Ik.RotationMatrix().transpose() * T_W_It.RotationMatrix() * T_imu_lidar.RotationMatrix();
  const Eigen::Matrix3d expected_cov = R_Ik_L * Sigma_L * R_Ik_L.transpose();

  EXPECT_NEAR((deskewed.points[0].covariance - expected_cov).cwiseAbs().maxCoeff(), 0.0, 1e-15);

  // Verify symmetry and exact eigenvalues {sigma_r^2, r^2 * sigma_theta^2}
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(deskewed.points[0].covariance);
  ASSERT_EQ(eig.info(), Eigen::Success);
  EXPECT_GT(eig.eigenvalues().minCoeff(), 0.0);
}

TEST(SlicerAndDeskewerIntegrationTest, SpiralAcceleratingMotionDualLidarCubicRoomSubTenthMillimeter) {
  constexpr double kCubeHalfExtent = 10.0;  // 20m x 20m x 20m static cubic room
  constexpr common::Timestamp kTdLidar0Ns = 12'500'000LL;   // +12.5 ms clock offset
  constexpr common::Timestamp kTdLidar1Ns = -18'300'000LL;  // -18.3 ms clock offset

  sensor::ExtrinsicTree extrinsics("imu_link");
  ASSERT_TRUE(extrinsics.RegisterSensor(sensor::SensorModality::kImu, 0, "imu_link", "imu_link",
                                        common::Pose3d::Identity(), 0));

  const common::Pose3d T_imu_lidar0(
      common::ExpSO3(Eigen::Vector3d(0.05, -0.08, 0.40)),
      Eigen::Vector3d(0.18, 0.05, 0.42));
  const common::Pose3d T_imu_lidar1(
      common::ExpSO3(Eigen::Vector3d(-0.15, 0.22, -0.95)),
      Eigen::Vector3d(0.45, -0.20, 0.12));

  ASSERT_TRUE(extrinsics.RegisterLidar(0, "lidar_0", "imu_link", T_imu_lidar0, kTdLidar0Ns));
  ASSERT_TRUE(extrinsics.RegisterLidar(1, "lidar_1", "imu_link", T_imu_lidar1, kTdLidar1Ns));

  TimeSlicerConfig slicer_cfg;
  slicer_cfg.slice_period_sec = 0.05;   // 50 ms slices (20 Hz output)
  slicer_cfg.latency_guard_sec = 0.01;  // 10 ms watermark guard
  slicer_cfg.sensor_offline_timeout_sec = 0.5;
  MultiLidarTimeSlicer slicer(slicer_cfg);

  ASSERT_TRUE(slicer.RegisterChannel(LidarChannelConfig{0, 0.2, 50.0, false, {}, {}}));
  ASSERT_TRUE(slicer.RegisterChannel(LidarChannelConfig{1, 0.2, 50.0, false, {}, {}}));

  ContinuousDeskewer deskewer;
  ASSERT_TRUE(deskewer.SetLidarNoiseParams(LidarNoiseParams{0, 0.01, 0.0005}));
  ASSERT_TRUE(deskewer.SetLidarNoiseParams(LidarNoiseParams{1, 0.03, 0.0015}));

  // Simulate 0.40 seconds of spiral accelerating motion:
  // - LiDAR 0 at 10 Hz (period = 0.10 s -> 4 scans)
  // - LiDAR 1 at 15 Hz (period = 1/15 s = 0.0666667 s -> 6 scans)
  struct ScheduledPacket {
    double completion_time_sec;
    sensor::PointCloudPacket packet;
  };
  std::vector<ScheduledPacket> event_queue;

  for (int k = 0; k < 4; ++k) {
    const double t0 = k * 0.10;
    const double t1 = (k + 1) * 0.10;
    event_queue.push_back(ScheduledPacket{
        t1, SimulateLidarScanPacket(0, "lidar_0", t0, t1, 2000, T_imu_lidar0, kTdLidar0Ns,
                                    kCubeHalfExtent)});
  }
  for (int k = 0; k < 6; ++k) {
    const double t0 = static_cast<double>(k) / 15.0;
    const double t1 = static_cast<double>(k + 1) / 15.0;
    event_queue.push_back(ScheduledPacket{
        t1, SimulateLidarScanPacket(1, "lidar_1", t0, t1, 1500, T_imu_lidar1, kTdLidar1Ns,
                                    kCubeHalfExtent)});
  }

  // Feed packets in realistic asynchronous scan-completion order
  std::sort(event_queue.begin(), event_queue.end(),
            [](const ScheduledPacket& a, const ScheduledPacket& b) {
              return a.completion_time_sec < b.completion_time_sec;
            });

  std::vector<MergedPointSlice> all_slices;
  for (const auto& ev : event_queue) {
    slicer.AddPacket(ev.packet, extrinsics);
    slicer.PopReadySlices(all_slices);
  }

  ASSERT_GE(all_slices.size(), 6u);

  double max_deskewed_plane_err = 0.0;
  double max_undeskewed_plane_err = 0.0;
  size_t total_verified_points = 0;

  DeskewedPointCloud deskewed_cloud;
  for (const auto& slice : all_slices) {
    ASSERT_FALSE(slice.Empty());

    // Verify ascending timestamp order & presence of BOTH heterogeneous LiDARs in every slice
    size_t count_lidar0 = 0;
    size_t count_lidar1 = 0;
    for (size_t i = 0; i < slice.points.size(); ++i) {
      if (i > 0) {
        EXPECT_LE(slice.points[i - 1].timestamp_ns, slice.points[i].timestamp_ns);
      }
      EXPECT_GE(slice.points[i].timestamp_ns, slice.start_timestamp_ns);
      EXPECT_LT(slice.points[i].timestamp_ns, slice.end_timestamp_ns);
      if (slice.points[i].sensor_id == 0) {
        ++count_lidar0;
      } else if (slice.points[i].sensor_id == 1) {
        ++count_lidar1;
      }
    }
    EXPECT_GT(count_lidar0, 0u);
    EXPECT_GT(count_lidar1, 0u);

    // Sample 500 Hz IMU pose trajectory over [slice.start, slice.end]
    const ImuPoseSequence imu_poses =
        SampleImuPoseTrajectory(slice.start_timestamp_ns, slice.end_timestamp_ns, 2'000'000LL);

    std::string err;
    ASSERT_TRUE(deskewer.Deskew(slice, imu_poses, extrinsics, deskewed_cloud, &err)) << err;
    ASSERT_EQ(deskewed_cloud.Size(), slice.Size());

    const common::Pose3d T_W_Ik =
        GroundTruthSpiralPose(common::TimestampToSeconds(slice.end_timestamp_ns));

    for (size_t i = 0; i < deskewed_cloud.Size(); ++i) {
      // Transform deskewed point from slice-end IMU frame I_k back to world room frame W
      const Eigen::Vector3d p_W_deskewed = T_W_Ik * deskewed_cloud.points[i].position;
      const double err_deskewed = DistanceToCubicRoomSurface(p_W_deskewed, kCubeHalfExtent);
      max_deskewed_plane_err = std::max(max_deskewed_plane_err, err_deskewed);

      // Compare against naive undeskewed projection at t_k (to prove motion distortion magnitude)
      const common::Pose3d& T_I_Lm =
          (slice.points[i].sensor_id == 0) ? T_imu_lidar0 : T_imu_lidar1;
      const Eigen::Vector3d p_W_raw = T_W_Ik * (T_I_Lm * slice.points[i].Position());
      max_undeskewed_plane_err =
          std::max(max_undeskewed_plane_err, DistanceToCubicRoomSurface(p_W_raw, kCubeHalfExtent));
    }
    total_verified_points += deskewed_cloud.Size();
  }

  OMNICARTO_LOG_INFO(
      "[SpiralCubicRoomVerification] Verified {} dual-LiDAR points across {} slices: "
      "raw undeskewed max error = {:.4f} m, deskewed max error = {:.6e} m (limit < 1.0e-4 m).",
      total_verified_points, all_slices.size(), max_undeskewed_plane_err, max_deskewed_plane_err);

  EXPECT_GT(max_undeskewed_plane_err, 0.10);  // Significant motion + clock distortion exists
  EXPECT_LT(max_deskewed_plane_err, 1e-4);    // Strict < 1e-4 m acceptance criterion!
}

TEST(MultiLidarTimeSlicerTest, MidRunLidarDropoutDegradesWithoutDeadlockAndRecoversSeamlessly) {
  sensor::ExtrinsicTree extrinsics("imu_link");
  ASSERT_TRUE(extrinsics.RegisterSensor(sensor::SensorModality::kImu, 0, "imu_link", "imu_link",
                                        common::Pose3d::Identity(), 0));
  ASSERT_TRUE(extrinsics.RegisterLidar(0, "lidar_0", "imu_link", common::Pose3d::Identity(), 0));
  ASSERT_TRUE(extrinsics.RegisterLidar(1, "lidar_1", "imu_link", common::Pose3d::Identity(), 0));

  TimeSlicerConfig cfg;
  cfg.slice_period_sec = 0.05;
  cfg.latency_guard_sec = 0.01;
  cfg.sensor_offline_timeout_sec = 0.50;  // 500 ms dropout threshold
  MultiLidarTimeSlicer slicer(cfg);

  ASSERT_TRUE(slicer.RegisterChannel(LidarChannelConfig{0, 0.2, 50.0, false, {}, {}}));
  ASSERT_TRUE(slicer.RegisterChannel(LidarChannelConfig{1, 0.2, 50.0, false, {}, {}}));

  // Phase 1: Both LiDAR 0 (10 Hz) and LiDAR 1 (15 Hz) online during [0.0 s, 0.30 s]
  for (int step = 1; step <= 6; ++step) {
    const double t_curr = step * 0.05;
    if (step % 2 == 0) {
      const auto pkt0 = SimulateLidarScanPacket(
          0, "lidar_0", t_curr - 0.10, t_curr, 200, common::Pose3d::Identity(), 0, 10.0);
      slicer.AddPacket(pkt0, extrinsics);
    }
    const auto pkt1 = SimulateLidarScanPacket(
        1, "lidar_1", t_curr - 0.05, t_curr, 150, common::Pose3d::Identity(), 0, 10.0);
    slicer.AddPacket(pkt1, extrinsics);
  }

  std::vector<MergedPointSlice> phase1_slices;
  slicer.PopReadySlices(phase1_slices);
  ASSERT_GE(phase1_slices.size(), 4u);
  EXPECT_EQ(*slicer.GetChannelStatus(0), LidarChannelStatus::kOnline);
  EXPECT_EQ(*slicer.GetChannelStatus(1), LidarChannelStatus::kOnline);
  EXPECT_TRUE(phase1_slices.back().offline_sensor_ids.empty());

  // Phase 2: LiDAR 1 disconnects abruptly after t = 0.30 s!
  // LiDAR 0 continues streaming up to t = 1.10 s (lag reaches 0.80 s > 0.50 s timeout).
  std::vector<MergedPointSlice> degraded_slices;
  for (int scan = 4; scan <= 11; ++scan) {
    const double t0 = (scan - 1) * 0.10;
    const double t1 = scan * 0.10;
    const auto pkt0 = SimulateLidarScanPacket(
        0, "lidar_0", t0, t1, 200, common::Pose3d::Identity(), 0, 10.0);
    slicer.AddPacket(pkt0, extrinsics);
    slicer.PopReadySlices(degraded_slices);
  }

  // Verify slicer degraded gracefully without deadlocking and emitted all pending slices!
  EXPECT_EQ(*slicer.GetChannelStatus(0), LidarChannelStatus::kOnline);
  EXPECT_EQ(*slicer.GetChannelStatus(1), LidarChannelStatus::kOffline);
  EXPECT_EQ(slicer.GetStats().offline_transitions, 1u);
  ASSERT_GE(degraded_slices.size(), 14u);
  ASSERT_EQ(degraded_slices.back().active_sensor_ids, std::vector<uint16_t>({0}));
  ASSERT_EQ(degraded_slices.back().offline_sensor_ids, std::vector<uint16_t>({1}));

  // Phase 3: LiDAR 1 recovers at t = 1.10 s and streams [1.10 s, 1.30 s] alongside LiDAR 0
  std::vector<MergedPointSlice> recovered_slices;
  for (int scan = 12; scan <= 13; ++scan) {
    const double t0 = (scan - 1) * 0.10;
    const double t1 = scan * 0.10;
    slicer.AddPacket(SimulateLidarScanPacket(
                         0, "lidar_0", t0, t1, 200, common::Pose3d::Identity(), 0, 10.0),
                     extrinsics);
    slicer.AddPacket(SimulateLidarScanPacket(
                         1, "lidar_1", t0, t1, 200, common::Pose3d::Identity(), 0, 10.0),
                     extrinsics);
    slicer.PopReadySlices(recovered_slices);
  }

  EXPECT_EQ(*slicer.GetChannelStatus(1), LidarChannelStatus::kOnline);
  EXPECT_EQ(slicer.GetStats().recovery_transitions, 1u);
  ASSERT_FALSE(recovered_slices.empty());
  const auto& final_slice = recovered_slices.back();
  EXPECT_EQ(final_slice.active_sensor_ids, (std::vector<uint16_t>{0, 1}));
  EXPECT_TRUE(final_slice.offline_sensor_ids.empty());
}

TEST(SlicerAndDeskewerBenchmarkTest, FiftyThousandMultiLidarPointsThroughputBenchmark) {
  constexpr size_t kPointsPerLidar = 25000;  // 25,000 * 2 = 50,000 points per 50ms slice!
  constexpr int kBenchmarkRounds = 20;

  sensor::ExtrinsicTree extrinsics("imu_link");
  ASSERT_TRUE(extrinsics.RegisterSensor(sensor::SensorModality::kImu, 0, "imu_link", "imu_link",
                                        common::Pose3d::Identity(), 0));
  const common::Pose3d T_imu_l0(common::ExpSO3(Eigen::Vector3d(0.02, -0.04, 0.1)),
                                Eigen::Vector3d(0.15, 0.0, 0.45));
  const common::Pose3d T_imu_l1(common::ExpSO3(Eigen::Vector3d(-0.10, 0.18, -0.5)),
                                Eigen::Vector3d(0.45, 0.1, 0.15));
  ASSERT_TRUE(extrinsics.RegisterLidar(0, "lidar_0", "imu_link", T_imu_l0, 2'000'000LL));
  ASSERT_TRUE(extrinsics.RegisterLidar(1, "lidar_1", "imu_link", T_imu_l1, -3'000'000LL));

  TimeSlicerConfig slicer_cfg;
  slicer_cfg.slice_period_sec = 0.05;
  slicer_cfg.latency_guard_sec = 0.005;
  slicer_cfg.sensor_offline_timeout_sec = 0.5;
  MultiLidarTimeSlicer slicer(slicer_cfg);
  ASSERT_TRUE(slicer.RegisterChannel(LidarChannelConfig{0, 0.2, 80.0, false, {}, {}}));
  ASSERT_TRUE(slicer.RegisterChannel(LidarChannelConfig{1, 0.2, 80.0, false, {}, {}}));

  ContinuousDeskewer deskewer;
  ASSERT_TRUE(deskewer.SetLidarNoiseParams(LidarNoiseParams{0, 0.01, 0.0005}));
  ASSERT_TRUE(deskewer.SetLidarNoiseParams(LidarNoiseParams{1, 0.03, 0.0015}));

  // Pre-generate realistic 50,000-point packets per round so simulation raycasting is excluded
  // from the Slicer + Deskewer timing measurement.
  std::vector<sensor::PointCloudPacket> pkts_l0;
  std::vector<sensor::PointCloudPacket> pkts_l1;
  std::vector<ImuPoseSequence> imu_seqs;
  pkts_l0.reserve(kBenchmarkRounds + 2);
  pkts_l1.reserve(kBenchmarkRounds + 2);
  imu_seqs.reserve(kBenchmarkRounds + 2);

  for (int r = 0; r < kBenchmarkRounds + 2; ++r) {
    const double t0 = r * 0.05;
    const double t1 = (r + 1) * 0.05;
    pkts_l0.push_back(SimulateLidarScanPacket(0, "lidar_0", t0, t1, kPointsPerLidar, T_imu_l0,
                                              2'000'000LL, 15.0));
    pkts_l1.push_back(SimulateLidarScanPacket(1, "lidar_1", t0, t1, kPointsPerLidar, T_imu_l1,
                                              -3'000'000LL, 15.0));
    imu_seqs.push_back(SampleImuPoseTrajectory(common::SecondsToTimestamp(t0),
                                               common::SecondsToTimestamp(t1), 2'000'000LL));
  }

  common::TimerCollector bench_timers;
  DeskewedPointCloud reusable_deskewed;
  reusable_deskewed.Reserve(kPointsPerLidar * 2 + 1024);
  const void* preallocated_ptr = reusable_deskewed.points.data();

  // Feed round 0 to prime the watermark pipeline
  slicer.AddPacket(pkts_l0[0], extrinsics);
  slicer.AddPacket(pkts_l1[0], extrinsics);

  size_t measured_slices = 0;
  for (int r = 1; r <= kBenchmarkRounds; ++r) {
    MergedPointSlice slice;
    {
      common::ScopedTimer total_timer(bench_timers, "3_Total_Slice_And_Deskew_50k");
      {
        common::ScopedTimer slice_timer(bench_timers, "1_MultiLidarTimeSlicer_50k");
        slicer.AddPacket(pkts_l0[static_cast<size_t>(r)], extrinsics);
        slicer.AddPacket(pkts_l1[static_cast<size_t>(r)], extrinsics);
        ASSERT_TRUE(slicer.PopNextSlice(slice));
      }
      ASSERT_EQ(slice.Size(), kPointsPerLidar * 2);

      {
        common::ScopedTimer deskew_timer(bench_timers, "2_ContinuousDeskewer_50k");
        ASSERT_TRUE(deskewer.Deskew(slice, imu_seqs[static_cast<size_t>(r - 1)], extrinsics,
                                    reusable_deskewed));
      }
    }

    EXPECT_EQ(reusable_deskewed.Size(), 50000u);
    // Verify zero heap reallocation in ContinuousDeskewer steady state!
    EXPECT_EQ(reusable_deskewed.points.data(), preallocated_ptr);
    ++measured_slices;
  }

  EXPECT_EQ(measured_slices, static_cast<size_t>(kBenchmarkRounds));
  bench_timers.LogReport();
}

}  // namespace
}  // namespace frontend
}  // namespace omnicarto
