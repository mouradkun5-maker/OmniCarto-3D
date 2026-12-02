#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "omnicarto/sensor/extrinsic_tree.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {
namespace sensor {
namespace {

TEST(SensorTypesTest, AlignmentAndUnifiedDataStructures) {
  EXPECT_EQ(sizeof(UnifiedPoint), 32u);
  EXPECT_EQ(alignof(UnifiedPoint), 32u);

  PointCloudPacket packet;
  packet.timestamp_ns = 1'000'000'000LL;
  packet.sensor_id = 1;
  packet.frame_id = "lidar_front";
  packet.Reserve(16);
  for (int i = 0; i < 16; ++i) {
    UnifiedPoint pt;
    pt.x = static_cast<float>(i);
    pt.y = 2.0f;
    pt.z = -0.5f;
    pt.intensity = 120.0f;
    pt.timestamp_ns = packet.timestamp_ns + i * 1000LL;
    pt.sensor_id = 1;
    pt.ring = static_cast<uint16_t>(i % 16);
    pt.flags = kPointFlagValid | kPointFlagStatic;
    packet.points.push_back(pt);
  }
  // Verify heap buffer in std::vector honors 32-byte alignment in C++17
  EXPECT_EQ(reinterpret_cast<uintptr_t>(packet.points.data()) % 32u, 0u);
  EXPECT_TRUE(packet.points[0].IsFinite());

  // GNSS data
  GnssData gnss;
  gnss.timestamp_ns = 2'000'000'000LL;
  gnss.status = GnssStatus::kRtkFix;
  gnss.lla = Eigen::Vector3d(31.2304, 121.4737, 15.2);
  EXPECT_DOUBLE_EQ(gnss.latitude_deg(), 31.2304);
  EXPECT_DOUBLE_EQ(gnss.longitude_deg(), 121.4737);
  EXPECT_DOUBLE_EQ(gnss.altitude_m(), 15.2);

  // LandmarkObservation: 6-DoF & 3-DoF
  const common::Pose3d tag_pose(common::ExpSO3(Eigen::Vector3d(0.0, 0.0, 0.2)),
                                Eigen::Vector3d(2.0, 0.5, 0.0));
  const auto lm_6d = LandmarkObservation::Make6DoF(1000LL, 0, 42, tag_pose);
  EXPECT_EQ(lm_6d.dof, LandmarkDoF::kPose6DoF);
  EXPECT_EQ(lm_6d.landmark_id, 42);
  EXPECT_TRUE(lm_6d.pose_6d.IsApprox(tag_pose));

  const Eigen::Vector3d pole_pos(4.0, -3.0, 0.0);
  const auto lm_3d = LandmarkObservation::Make3DoF(2000LL, 1, -1, pole_pos);
  EXPECT_EQ(lm_3d.dof, LandmarkDoF::kPosition3DoF);
  EXPECT_EQ(lm_3d.landmark_id, -1);
  EXPECT_NEAR(lm_3d.observation_distance_m, 5.0, 1e-12);
}

TEST(ExtrinsicTreeTest, MultiHopTransformsTimeOffsetsAndCycleGuard) {
  ExtrinsicTree tree("imu_link");

  // Primary IMU
  ASSERT_TRUE(tree.RegisterSensor(SensorModality::kImu, 0, "imu_link", "imu_link",
                                  common::Pose3d::Identity(), 0));

  // LiDAR 0 -> imu_link
  const common::Pose3d T_imu_lidar0(common::ExpSO3(Eigen::Vector3d(0.0, 0.0, common::kPi / 2.0)),
                                    Eigen::Vector3d(0.2, 0.0, 0.4));
  ASSERT_TRUE(tree.RegisterLidar(0, "lidar_0", "imu_link", T_imu_lidar0, 2'000'000LL));

  // Base link -> imu_link, and LiDAR 1 -> base_link (2-hop to IMU!)
  const common::Pose3d T_imu_base(Eigen::Quaterniond::Identity(), Eigen::Vector3d(-0.1, 0.0, -0.3));
  ASSERT_TRUE(tree.RegisterWheelOdom(0, "base_link", "imu_link", T_imu_base, -500'000LL));

  const common::Pose3d T_base_lidar1(common::ExpSO3(Eigen::Vector3d(0.1, 0.0, 0.0)),
                                     Eigen::Vector3d(0.5, 0.2, 0.1));
  ASSERT_TRUE(tree.RegisterLidar(1, "lidar_1", "base_link", T_base_lidar1, 1'500'000LL));

  // Camera 0 -> lidar_0 (2-hop to IMU!)
  const common::Pose3d T_lidar0_cam0(common::ExpSO3(Eigen::Vector3d(-0.2, 0.3, 0.0)),
                                     Eigen::Vector3d(0.05, -0.04, -0.08));
  ASSERT_TRUE(tree.RegisterCamera(0, "camera_0", "lidar_0", T_lidar0_cam0, 1'000'000LL));

  // GNSS lever arm -> imu_link
  const Eigen::Vector3d lever_arm(-0.25, 0.10, 0.55);
  ASSERT_TRUE(tree.RegisterGnssLeverArm(0, "gnss_0", "imu_link", lever_arm, 0));

  // Verify O(1) cached multi-hop LiDAR 1 -> IMU: T_imu_lidar1 = T_imu_base * T_base_lidar1
  const auto l1_to_imu = tree.GetLidarToImu(1);
  ASSERT_TRUE(l1_to_imu.has_value());
  EXPECT_TRUE(l1_to_imu->T_target_source.IsApprox(T_imu_base * T_base_lidar1, 1e-12));
  EXPECT_EQ(l1_to_imu->time_offset_ns, 1'000'000LL);  // -0.5ms + 1.5ms = +1.0ms

  // Verify Camera 0 -> IMU: T_imu_cam0 = T_imu_lidar0 * T_lidar0_cam0, td = 2ms + 1ms = 3ms
  const auto cam_to_imu = tree.GetCameraToImu(0);
  ASSERT_TRUE(cam_to_imu.has_value());
  EXPECT_TRUE(cam_to_imu->T_target_source.IsApprox(T_imu_lidar0 * T_lidar0_cam0, 1e-12));
  EXPECT_EQ(cam_to_imu->time_offset_ns, 3'000'000LL);

  // Verify arbitrary cross-branch lookup: lidar_1 -> camera_0
  const auto cam0_in_l1 = tree.LookupExtrinsic("lidar_1", "camera_0");
  ASSERT_TRUE(cam0_in_l1.has_value());
  const common::Pose3d expected_l1_cam0 =
      (T_imu_base * T_base_lidar1).Inverse() * (T_imu_lidar0 * T_lidar0_cam0);
  EXPECT_TRUE(cam0_in_l1->T_target_source.IsApprox(expected_l1_cam0, 1e-12));
  // t_lidar1 - t_cam0 = (t_lidar1 - t_imu) + (t_imu - t_cam0) = -1ms + 3ms = +2ms
  EXPECT_EQ(cam0_in_l1->time_offset_ns, 2'000'000LL);

  // Verify GNSS lever arm & timestamp synchronization
  const auto gnss_arm = tree.GetGnssLeverArmInImu(0);
  ASSERT_TRUE(gnss_arm.has_value());
  EXPECT_NEAR((*gnss_arm - lever_arm).norm(), 0.0, 1e-14);

  const auto synced_ts = tree.SyncTimestampToImu(SensorModality::kLidar, 0, 100'000'000LL);
  ASSERT_TRUE(synced_ts.has_value());
  EXPECT_EQ(*synced_ts, 102'000'000LL);

  // Reject kinematic cycle (connecting camera_0 directly to lidar_1 when already in same tree)
  std::string err;
  EXPECT_FALSE(tree.SetTransform("lidar_1", "camera_0", common::Pose3d::Identity(), 0, &err));
  EXPECT_NE(err.find("Cycle"), std::string::npos);

  // Online extrinsic refinement for chained LiDAR 1
  const common::Pose3d refined_T_imu_lidar1(common::ExpSO3(Eigen::Vector3d(0.05, -0.02, 0.01)),
                                            Eigen::Vector3d(0.42, 0.19, -0.18));
  ASSERT_TRUE(tree.UpdateLidarToImu(1, refined_T_imu_lidar1));
  const auto updated_l1 = tree.GetLidarToImu(1);
  ASSERT_TRUE(updated_l1.has_value());
  EXPECT_TRUE(updated_l1->T_target_source.IsApprox(refined_T_imu_lidar1, 1e-12));
  EXPECT_EQ(updated_l1->time_offset_ns, 1'000'000LL);
}

}  // namespace
}  // namespace sensor
}  // namespace omnicarto
