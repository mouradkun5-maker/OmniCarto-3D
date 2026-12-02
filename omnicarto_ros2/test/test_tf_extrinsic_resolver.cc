#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/buffer_core.h>

#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto_ros2/ros_conversions.h"
#include "omnicarto_ros2/tf_extrinsic_resolver.h"

namespace omnicarto_ros2 {
namespace {

geometry_msgs::msg::TransformStamped MakeStaticTf(const std::string& parent,
                                                  const std::string& child,
                                                  const Eigen::Vector3d& t,
                                                  const Eigen::Quaterniond& q) {
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = parent;
  tf.child_frame_id = child;
  tf.transform.translation.x = t.x();
  tf.transform.translation.y = t.y();
  tf.transform.translation.z = t.z();
  tf.transform.rotation.w = q.w();
  tf.transform.rotation.x = q.x();
  tf.transform.rotation.y = q.y();
  tf.transform.rotation.z = q.z();
  return tf;
}

omnicarto::config::SystemConfig MakeBaseSystemConfig() {
  omnicarto::config::SystemConfig cfg;
  cfg.platform.type = omnicarto::config::PlatformType::kUgv;
  cfg.platform.base_frame_id = "base_link";
  cfg.platform.enable_wheel_odometry = true;
  cfg.platform.enable_non_holonomic_constraint = true;

  cfg.sensors.imu.frame_id = "imu_link";
  cfg.sensors.imu.rate_hz = 100.0;

  omnicarto::config::LidarSensorConfig lidar;
  lidar.sensor_id = 0;
  lidar.name = "main_lidar";
  lidar.scan_rate_hz = 10.0;
  lidar.extrinsic.parent_frame = "imu_link";
  lidar.extrinsic.child_frame = "rslidar";
  lidar.extrinsic.translation = Eigen::Vector3d(0.0, 0.0, 0.10);
  lidar.extrinsic.time_offset_sec = 0.012;
  cfg.sensors.lidars.push_back(lidar);

  cfg.sensors.wheel_odom.enabled = true;
  cfg.sensors.wheel_odom.extrinsic.parent_frame = "imu_link";
  cfg.sensors.wheel_odom.extrinsic.child_frame = "wheel_base";
  cfg.sensors.wheel_odom.extrinsic.translation = Eigen::Vector3d(0.0, 0.0, -0.20);

  cfg.sensors.gnss.enabled = true;
  cfg.sensors.gnss.frame_id = "gnss_antenna";
  cfg.sensors.gnss.parent_frame = "imu_link";
  cfg.sensors.gnss.lever_arm_in_imu = Eigen::Vector3d(0.0, 0.0, 0.30);
  return cfg;
}

TEST(TfExtrinsicResolverTest, ParseExtrinsicSourceModes) {
  EXPECT_EQ(ParseExtrinsicSource("yaml"), ExtrinsicSource::kYaml);
  EXPECT_EQ(ParseExtrinsicSource(""), ExtrinsicSource::kYaml);
  EXPECT_EQ(ParseExtrinsicSource("auto"), ExtrinsicSource::kAuto);
  EXPECT_EQ(ParseExtrinsicSource("AUTO"), ExtrinsicSource::kAuto);
  EXPECT_EQ(ParseExtrinsicSource("tf_static"), ExtrinsicSource::kTfStatic);
  EXPECT_EQ(ParseExtrinsicSource("TF_STATIC"), ExtrinsicSource::kTfStatic);
  EXPECT_THROW(ParseExtrinsicSource("invalid_mode"), std::invalid_argument);
}

TEST(TfExtrinsicResolverTest, ValidateTransformRejectsInvalidValues) {
  const auto valid_tf =
      MakeStaticTf("imu_link", "rslidar", Eigen::Vector3d(0.1, -0.2, 0.3),
                   Eigen::Quaterniond(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ())));
  const auto pose = ValidateAndConvertTransform(valid_tf, 20.0);
  EXPECT_NEAR((pose.translation - Eigen::Vector3d(0.1, -0.2, 0.3)).norm(), 0.0, 1e-12);

  // NaN translation
  auto nan_t = valid_tf;
  nan_t.transform.translation.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(ValidateAndConvertTransform(nan_t, 20.0), ExtrinsicValidationError);

  // Zero quaternion
  auto zero_q = valid_tf;
  zero_q.transform.rotation.w = 0.0;
  zero_q.transform.rotation.x = 0.0;
  zero_q.transform.rotation.y = 0.0;
  zero_q.transform.rotation.z = 0.0;
  EXPECT_THROW(ValidateAndConvertTransform(zero_q, 20.0), ExtrinsicValidationError);

  // Unnormalized quaternion outside [0.99, 1.01]
  auto bad_q = valid_tf;
  bad_q.transform.rotation.w *= 1.25;
  bad_q.transform.rotation.z *= 1.25;
  EXPECT_THROW(ValidateAndConvertTransform(bad_q, 20.0), ExtrinsicValidationError);

  // Excessive translation (> 20 m)
  auto huge_t = valid_tf;
  huge_t.transform.translation.x = 25.0;
  EXPECT_THROW(ValidateAndConvertTransform(huge_t, 20.0), ExtrinsicValidationError);
}

TEST(TfExtrinsicResolverTest, StrictTfStaticResolvesChainedTreeAndPreservesTimeOffset) {
  auto cfg = MakeBaseSystemConfig();
  tf2::BufferCore tf_buffer;

  // Populate URDF-style tree rooted at `base_link`:
  //   base_link -> imu_link: t = (0.2, 0.0, 0.4), q = I
  //   base_link -> rslidar : t = (0.3, 0.0, 0.9), q = yaw(90 deg)
  //   base_link -> wheel_base: t = (0.0, 0.0, 0.0), q = I
  //   base_link -> gnss_antenna: t = (-0.1, 0.05, 1.1), q = I
  const Eigen::Quaterniond q_yaw90(Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()));
  ASSERT_TRUE(tf_buffer.setTransform(
      MakeStaticTf("base_link", "imu_link", Eigen::Vector3d(0.2, 0.0, 0.4),
                   Eigen::Quaterniond::Identity()),
      "test", true));
  ASSERT_TRUE(tf_buffer.setTransform(
      MakeStaticTf("base_link", "rslidar", Eigen::Vector3d(0.3, 0.0, 0.9), q_yaw90),
      "test", true));
  ASSERT_TRUE(tf_buffer.setTransform(
      MakeStaticTf("base_link", "wheel_base", Eigen::Vector3d(0.0, 0.0, 0.0),
                   Eigen::Quaterniond::Identity()),
      "test", true));
  ASSERT_TRUE(tf_buffer.setTransform(
      MakeStaticTf("base_link", "gnss_antenna", Eigen::Vector3d(-0.1, 0.05, 1.1),
                   Eigen::Quaterniond::Identity()),
      "test", true));

  const auto res = ResolveExtrinsicsFromTfBuffer(
      tf_buffer, ExtrinsicSource::kTfStatic, "base_link", 20.0, cfg);

  EXPECT_EQ(res.resolved_from_tf, 4u);
  EXPECT_EQ(res.fallback_to_yaml, 0u);
  EXPECT_TRUE(res.warnings.empty());

  // imu_link -> rslidar = (0.1, 0.0, 0.5), yaw = 90 deg, time_offset_sec preserved!
  EXPECT_NEAR((cfg.sensors.lidars[0].extrinsic.translation - Eigen::Vector3d(0.1, 0.0, 0.5)).norm(),
              0.0, 1e-9);
  EXPECT_NEAR(cfg.sensors.lidars[0].extrinsic.rotation.angularDistance(q_yaw90), 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(cfg.sensors.lidars[0].extrinsic.time_offset_sec, 0.012);

  // imu_link -> wheel_base = (-0.2, 0.0, -0.4)
  EXPECT_NEAR(
      (cfg.sensors.wheel_odom.extrinsic.translation - Eigen::Vector3d(-0.2, 0.0, -0.4)).norm(),
      0.0, 1e-9);

  // imu_link -> gnss_antenna = (-0.3, 0.05, 0.7)
  EXPECT_NEAR((cfg.sensors.gnss.lever_arm_in_imu - Eigen::Vector3d(-0.3, 0.05, 0.7)).norm(),
              0.0, 1e-9);

  // imu_link -> base_link = (-0.2, 0.0, -0.4)
  EXPECT_NEAR((res.T_imu_base.translation - Eigen::Vector3d(-0.2, 0.0, -0.4)).norm(), 0.0, 1e-9);
}

TEST(TfExtrinsicResolverTest, StrictTfStaticThrowsWhenMissing) {
  auto cfg = MakeBaseSystemConfig();
  tf2::BufferCore tf_buffer;
  // Only provide LiDAR TF; wheel/gnss/base_link are missing -> must throw!
  ASSERT_TRUE(tf_buffer.setTransform(
      MakeStaticTf("imu_link", "rslidar", Eigen::Vector3d(0.0, 0.0, 0.5),
                   Eigen::Quaterniond::Identity()),
      "test", true));

  EXPECT_THROW(
      ResolveExtrinsicsFromTfBuffer(tf_buffer, ExtrinsicSource::kTfStatic, "base_link", 20.0, cfg),
      ExtrinsicValidationError);
}

TEST(TfExtrinsicResolverTest, AutoModeFallsBackWhenMissingButThrowsWhenCorrupt) {
  auto cfg = MakeBaseSystemConfig();
  tf2::BufferCore tf_buffer;

  // Provide only valid LiDAR TF; wheel/gnss/base_link missing -> auto falls back with warnings
  ASSERT_TRUE(tf_buffer.setTransform(
      MakeStaticTf("imu_link", "rslidar", Eigen::Vector3d(0.15, 0.0, 0.35),
                   Eigen::Quaterniond::Identity()),
      "test", true));

  const auto res =
      ResolveExtrinsicsFromTfBuffer(tf_buffer, ExtrinsicSource::kAuto, "base_link", 20.0, cfg);
  EXPECT_EQ(res.resolved_from_tf, 1u);
  EXPECT_EQ(res.fallback_to_yaml, 3u);
  EXPECT_EQ(res.warnings.size(), 3u);
  EXPECT_NEAR((cfg.sensors.lidars[0].extrinsic.translation - Eigen::Vector3d(0.15, 0.0, 0.35)).norm(),
              0.0, 1e-9);
  // YAML fallback preserved for wheel & gnss
  EXPECT_NEAR((cfg.sensors.wheel_odom.extrinsic.translation - Eigen::Vector3d(0.0, 0.0, -0.20)).norm(),
              0.0, 1e-9);
  EXPECT_NEAR((cfg.sensors.gnss.lever_arm_in_imu - Eigen::Vector3d(0.0, 0.0, 0.30)).norm(),
              0.0, 1e-9);

  // Now inject a CORRUPT static TF (unnormalized quaternion / huge translation) -> MUST throw even in kAuto!
  tf2::BufferCore bad_buffer;
  ASSERT_TRUE(bad_buffer.setTransform(
      MakeStaticTf("imu_link", "rslidar", Eigen::Vector3d(50.0, 0.0, 0.0),
                   Eigen::Quaterniond::Identity()),
      "test", true));
  EXPECT_THROW(
      ResolveExtrinsicsFromTfBuffer(bad_buffer, ExtrinsicSource::kAuto, "base_link", 20.0, cfg),
      ExtrinsicValidationError);
}

TEST(TfExtrinsicResolverTest, YamlModeIgnoresTfBufferCompletely) {
  auto cfg = MakeBaseSystemConfig();
  tf2::BufferCore tf_buffer;
  // Even with a huge/invalid transform in TF buffer, kYaml mode ignores TF completely
  ASSERT_TRUE(tf_buffer.setTransform(
      MakeStaticTf("imu_link", "rslidar", Eigen::Vector3d(99.0, 0.0, 0.0),
                   Eigen::Quaterniond::Identity()),
      "test", true));

  const auto res =
      ResolveExtrinsicsFromTfBuffer(tf_buffer, ExtrinsicSource::kYaml, "base_link", 20.0, cfg);
  EXPECT_EQ(res.resolved_from_tf, 0u);
  EXPECT_EQ(res.fallback_to_yaml, 0u);
  EXPECT_NEAR((cfg.sensors.lidars[0].extrinsic.translation - Eigen::Vector3d(0.0, 0.0, 0.10)).norm(),
              0.0, 1e-9);
}

}  // namespace
}  // namespace omnicarto_ros2
