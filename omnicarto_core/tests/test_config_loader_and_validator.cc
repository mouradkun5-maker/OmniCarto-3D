#include <string>

#include <gtest/gtest.h>

#include "omnicarto/config/config_loader.h"
#include "omnicarto/config/config_validator.h"

namespace omnicarto {
namespace config {
namespace {

const char* kValidPlatformYaml = R"yaml(
platform:
  type: "UGV"
  base_frame_id: "base_link"
  enable_non_holonomic_constraint: true
  enable_wheel_odometry: true
  enable_z_damping: true
  wheel_slip_chi2_threshold: 7.815
algorithm:
  mode: "MAPPING"
  frontend:
    slice_period_sec: 0.05
    latency_guard_sec: 0.012
    ieskf_max_iterations: 4
)yaml";

const char* kValidSensorRigYaml = R"yaml(
sensors:
  imu:
    sensor_id: 0
    frame_id: "imu_link"
    rate_hz: 200.0
    accel_noise_cov: [1.0e-3, 0.0, 0.0, 0.0, 1.0e-3, 0.0, 0.0, 0.0, 1.0e-3]
    gyro_noise_cov: [1.0e-4, 0.0, 0.0, 0.0, 1.0e-4, 0.0, 0.0, 0.0, 1.0e-4]
  lidars:
    - sensor_id: 0
      name: "main_lidar"
      scan_rate_hz: 10.0
      min_range_m: 0.4
      max_range_m: 80.0
      range_noise_std_m: 0.01
      angle_noise_std_rad: 0.001
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar_main"
        rotation: {w: 1.0, x: 0.0, y: 0.0, z: 0.0}
        translation: [0.1, 0.0, 0.3]
        time_offset_sec: 0.0
    - sensor_id: 1
      name: "aux_lidar"
      scan_rate_hz: 15.0
      min_range_m: 0.2
      max_range_m: 30.0
      range_noise_std_m: 0.03
      angle_noise_std_rad: 0.002
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar_aux"
        rotation: [0.70710678, 0.0, 0.0, 0.70710678]
        translation: [0.4, 0.2, 0.1]
        time_offset_sec: 0.002
)yaml";

const char* kValidAlgorithmPresetYaml = R"yaml(
algorithm:
  mode: "MAPPING"
  frontend:
    slice_period_sec: 0.025
    ieskf_max_iterations: 6
  backend:
    keyframe_translation_m: 0.4
    enable_loop_closure: true
)yaml";

TEST(ConfigLoaderAndValidatorTest, ValidThreeLayerMergeFromFilesAndExtrinsicTreeBuild) {
  const std::string root_dir = OMNICARTO_SOURCE_DIR;
  const auto load_res = ConfigLoader::LoadFromFiles(
      root_dir + "/config/platforms/platform_profile.yaml",
      root_dir + "/config/sensors/sensor_rig.yaml",
      root_dir + "/config/presets/algorithm_preset.yaml");

  ASSERT_TRUE(load_res.ok()) << load_res.validation.FormatErrors();
  EXPECT_EQ(load_res.config.platform.type, PlatformType::kUgv);
  EXPECT_EQ(load_res.config.sensors.lidars.size(), 2u);
  // Layer 3 (algorithm_preset.yaml) overrides slice_period_sec (0.05 -> 0.04)
  EXPECT_DOUBLE_EQ(load_res.config.algorithm.frontend.slice_period_sec, 0.04);
  // Layer 1 (platform_profile.yaml) value preserved when untouched by Layer 2 & 3
  EXPECT_DOUBLE_EQ(load_res.config.algorithm.frontend.latency_guard_sec, 0.01);

  sensor::ExtrinsicTree tree;
  std::string err;
  ASSERT_TRUE(load_res.config.PopulateExtrinsicTree(tree, &err)) << err;
  EXPECT_TRUE(tree.GetLidarToImu(0).has_value());
  EXPECT_TRUE(tree.GetLidarToImu(1).has_value());
  EXPECT_TRUE(tree.GetCameraToImu(0).has_value());
  EXPECT_TRUE(tree.GetGnssLeverArmInImu(0).has_value());
}

TEST(ConfigLoaderAndValidatorTest, LayerPrecedenceInStringLoader) {
  const auto res = ConfigLoader::LoadFromYamlStrings(
      kValidPlatformYaml, kValidSensorRigYaml, kValidAlgorithmPresetYaml);
  ASSERT_TRUE(res.ok()) << res.validation.FormatErrors();
  EXPECT_TRUE(res.config.platform.enable_non_holonomic_constraint);
  EXPECT_DOUBLE_EQ(res.config.algorithm.frontend.slice_period_sec, 0.025);
  EXPECT_DOUBLE_EQ(res.config.algorithm.frontend.latency_guard_sec, 0.012);
  EXPECT_EQ(res.config.algorithm.frontend.ieskf_max_iterations, 6);
}

TEST(ConfigLoaderAndValidatorTest, RejectsUnnormalizedAndZeroQuaternionsWithExactFieldPath) {
  const std::string bad_quat_sensor_yaml = R"yaml(
sensors:
  imu:
    sensor_id: 0
    frame_id: "imu_link"
  lidars:
    - sensor_id: 0
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar_0"
        rotation: {w: 2.0, x: 0.0, y: 0.0, z: 0.0}
        translation: [0.0, 0.0, 0.0]
    - sensor_id: 1
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar_1"
        rotation: [0.0, 0.0, 0.0, 0.0]
        translation: [0.1, 0.0, 0.0]
)yaml";

  const auto res = ConfigLoader::LoadFromYamlStrings(
      kValidPlatformYaml, bad_quat_sensor_yaml, kValidAlgorithmPresetYaml);
  EXPECT_FALSE(res.ok());
  EXPECT_TRUE(res.validation.HasErrorOnField("sensors.lidars[0].extrinsic.rotation"))
      << res.validation.FormatErrors();
  EXPECT_TRUE(res.validation.HasErrorOnField("sensors.lidars[1].extrinsic.rotation"))
      << res.validation.FormatErrors();
}

TEST(ConfigLoaderAndValidatorTest, RejectsNonPositiveDefiniteAndAsymmetricCovariances) {
  const std::string bad_cov_sensor_yaml = R"yaml(
sensors:
  imu:
    sensor_id: 0
    frame_id: "imu_link"
    # Negative eigenvalue (-1e-3) -> not positive definite
    accel_noise_cov: [1.0e-3, 0.0, 0.0, 0.0, -1.0e-3, 0.0, 0.0, 0.0, 1.0e-3]
    # Asymmetric off-diagonal (0.05 != 0.0) -> not symmetric
    gyro_noise_cov: [1.0e-3, 0.05, 0.0, 0.0, 1.0e-3, 0.0, 0.0, 0.0, 1.0e-3]
  lidars:
    - sensor_id: 0
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar_0"
        rotation: [1.0, 0.0, 0.0, 0.0]
        translation: [0.0, 0.0, 0.0]
  wheel_odom:
    enabled: true
    sensor_id: 0
    # Rank-deficient (zero eigenvalue) -> semidefinite, not strictly positive definite
    velocity_cov: [1.0e-2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0e-2]
    extrinsic:
      parent_frame: "imu_link"
      child_frame: "base_link"
      rotation: [1.0, 0.0, 0.0, 0.0]
      translation: [0.0, 0.0, 0.0]
)yaml";

  const auto res = ConfigLoader::LoadFromYamlStrings(
      kValidPlatformYaml, bad_cov_sensor_yaml, kValidAlgorithmPresetYaml);
  EXPECT_FALSE(res.ok());
  EXPECT_TRUE(res.validation.HasErrorOnField("sensors.imu.accel_noise_cov"))
      << res.validation.FormatErrors();
  EXPECT_TRUE(res.validation.HasErrorOnField("sensors.imu.gyro_noise_cov"))
      << res.validation.FormatErrors();
  EXPECT_TRUE(res.validation.HasErrorOnField("sensors.wheel_odom.velocity_cov"))
      << res.validation.FormatErrors();
}

TEST(ConfigLoaderAndValidatorTest, RejectsDuplicateLidarIdsAndNonPositiveSlicePeriod) {
  const std::string dup_lidar_yaml = R"yaml(
sensors:
  imu:
    sensor_id: 0
    frame_id: "imu_link"
  lidars:
    - sensor_id: 7
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar_a"
        rotation: [1.0, 0.0, 0.0, 0.0]
        translation: [0.0, 0.0, 0.0]
    - sensor_id: 7
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar_b"
        rotation: [1.0, 0.0, 0.0, 0.0]
        translation: [0.2, 0.0, 0.0]
)yaml";

  const std::string bad_preset_yaml = R"yaml(
algorithm:
  mode: "MAPPING"
  frontend:
    slice_period_sec: 0.0
)yaml";

  const auto res = ConfigLoader::LoadFromYamlStrings(
      kValidPlatformYaml, dup_lidar_yaml, bad_preset_yaml);
  EXPECT_FALSE(res.ok());
  EXPECT_TRUE(res.validation.HasErrorOnField("sensors.lidars[1].sensor_id"))
      << res.validation.FormatErrors();
  EXPECT_TRUE(res.validation.HasErrorOnField("algorithm.frontend.slice_period_sec"))
      << res.validation.FormatErrors();
}

TEST(ConfigLoaderAndValidatorTest, RejectsDisconnectedSensorFrameInExtrinsicTree) {
  const std::string disconnected_yaml = R"yaml(
sensors:
  imu:
    sensor_id: 0
    frame_id: "imu_link"
  lidars:
    - sensor_id: 0
      extrinsic:
        parent_frame: "orphan_frame"
        child_frame: "lidar_0"
        rotation: [1.0, 0.0, 0.0, 0.0]
        translation: [0.0, 0.0, 0.0]
)yaml";

  const auto res = ConfigLoader::LoadFromYamlStrings(
      kValidPlatformYaml, disconnected_yaml, kValidAlgorithmPresetYaml);
  EXPECT_FALSE(res.ok());
  EXPECT_TRUE(res.validation.HasErrorOnField("sensors.lidars[0].extrinsic.parent_frame"))
      << res.validation.FormatErrors();
}

TEST(ConfigLoaderAndValidatorTest, ParsesImuAccUnitIsGAndLidarPointTimeReference) {
  const std::string custom_yaml = R"yaml(
sensors:
  imu:
    sensor_id: 0
    frame_id: "imu_link"
    rate_hz: 200.0
    gravity_norm_mps2: 9.81
    imu_acc_unit_is_g: true
    acc_scale: 1.0
  lidars:
    - sensor_id: 0
      name: "lidar_end_ref"
      point_time_reference: "end"
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar_0"
        rotation: [1.0, 0.0, 0.0, 0.0]
        translation: [0.0, 0.0, 0.0]
)yaml";

  const auto res = ConfigLoader::LoadFromYamlStrings(
      kValidPlatformYaml, custom_yaml, kValidAlgorithmPresetYaml);
  ASSERT_TRUE(res.ok()) << res.validation.FormatErrors();
  EXPECT_TRUE(res.config.sensors.imu.acc_unit_is_g);
  EXPECT_NEAR(res.config.sensors.imu.EffectiveAccelScale(), 9.81, 1e-9);
  EXPECT_EQ(res.config.sensors.lidars[0].point_time_reference, LidarPointTimeRef::kScanEnd);

  // Reject invalid acc_scale and unknown point_time_reference
  const std::string bad_yaml = R"yaml(
sensors:
  imu:
    sensor_id: 0
    frame_id: "imu_link"
    acc_scale: -1.0
  lidars:
    - sensor_id: 0
      point_time_reference: "middle"
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar_0"
        rotation: [1.0, 0.0, 0.0, 0.0]
        translation: [0.0, 0.0, 0.0]
)yaml";
  const auto bad_res = ConfigLoader::LoadFromYamlStrings(
      kValidPlatformYaml, bad_yaml, kValidAlgorithmPresetYaml);
  EXPECT_FALSE(bad_res.ok());
  EXPECT_TRUE(bad_res.validation.HasErrorOnField("sensors.imu.acc_scale"));
  EXPECT_TRUE(bad_res.validation.HasErrorOnField("sensors.lidars[0].point_time_reference"));
}

TEST(ConfigLoaderAndValidatorTest, AllFourPlatformYamlTemplatesPassValidation) {
  const std::string base = std::string(OMNICARTO_SOURCE_DIR) + "/config/";
  for (const char* fname : {"uav.yaml", "ugv_diff.yaml", "legged.yaml", "handheld_rtk.yaml"}) {
    const auto res = ConfigLoader::LoadFromSingleFile(base + fname);
    EXPECT_TRUE(res.ok()) << "Template " << fname << " failed validation:\n"
                          << res.validation.FormatErrors();
  }
  for (const char* fname : {"datasets/m2dgr.yaml", "datasets/m2dgr_plus.yaml",
                            "datasets/livox_avia_fastlio.yaml"}) {
    const auto res = ConfigLoader::LoadFromSingleFile(base + fname);
    EXPECT_TRUE(res.ok()) << "Dataset template " << fname << " failed validation:\n"
                          << res.validation.FormatErrors();
  }
}

}  // namespace
}  // namespace config
}  // namespace omnicarto
