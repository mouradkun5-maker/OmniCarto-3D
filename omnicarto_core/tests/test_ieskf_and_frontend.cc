#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "omnicarto/common/logger.h"
#include "omnicarto/common/timer.h"
#include "omnicarto/common/types.h"
#include "omnicarto/config/config_loader.h"
#include "omnicarto/frontend/degeneracy_detector.h"
#include "omnicarto/frontend/ieskf.h"
#include "omnicarto/frontend/lio_frontend.h"
#include "omnicarto/frontend/spatial_map.h"

namespace omnicarto {
namespace frontend {
namespace {

// -----------------------------------------------------------------------------
// Synthetic Scene Builders
// -----------------------------------------------------------------------------

// Builds an infinitely smooth rectangular corridor along the World X-axis:
//   Walls at y = +/- half_width (2.5m), floor/ceiling at z = +/- half_height (2.0m),
//   completely featureless along X!
void PopulateSmoothXCorridorMap(IVoxMap& map,
                                double x_min,
                                double x_max,
                                double half_width,
                                double half_height,
                                double step = 0.20) {
  std::vector<Eigen::Vector3d> pts;
  for (double x = x_min; x <= x_max; x += step) {
    for (double y = -half_width; y <= half_width; y += step) {
      pts.emplace_back(x, y, -half_height);  // Floor
      pts.emplace_back(x, y, half_height);   // Ceiling
    }
    for (double z = -half_height; z <= half_height; z += step) {
      pts.emplace_back(x, -half_width, z);   // Right wall
      pts.emplace_back(x, half_width, z);    // Left wall
    }
  }
  map.AddPoints(pts);
}

// Raycasts a 4-wall open X-axis tunnel (y = +/- half_width, z = +/- half_height; open along +/-X).
bool RaycastOpenXCorridor(const Eigen::Vector3d& origin_W,
                          const Eigen::Vector3d& dir_W,
                          double half_width,
                          double half_height,
                          double max_range,
                          double& out_dist) {
  double best = std::numeric_limits<double>::infinity();
  if (std::abs(dir_W.y()) > 1e-9) {
    const double wall_y = (dir_W.y() > 0.0) ? half_width : -half_width;
    const double s = (wall_y - origin_W.y()) / dir_W.y();
    if (s > 0.2 && s < best) {
      const double hit_z = origin_W.z() + s * dir_W.z();
      if (std::abs(hit_z) <= half_height) {
        best = s;
      }
    }
  }
  if (std::abs(dir_W.z()) > 1e-9) {
    const double wall_z = (dir_W.z() > 0.0) ? half_height : -half_height;
    const double s = (wall_z - origin_W.z()) / dir_W.z();
    if (s > 0.2 && s < best) {
      const double hit_y = origin_W.y() + s * dir_W.y();
      if (std::abs(hit_y) <= half_width) {
        best = s;
      }
    }
  }
  if (best <= max_range && std::isfinite(best)) {
    out_dist = best;
    return true;
  }
  return false;
}

// Populates a closed 3D cubic room [-half_extent, +half_extent]^3 into IVoxMap.
void PopulateCubicRoomMap(IVoxMap& map, double half_extent, double step = 0.25) {
  std::vector<Eigen::Vector3d> pts;
  for (double u = -half_extent; u <= half_extent; u += step) {
    for (double v = -half_extent; v <= half_extent; v += step) {
      pts.emplace_back(half_extent, u, v);
      pts.emplace_back(-half_extent, u, v);
      pts.emplace_back(u, half_extent, v);
      pts.emplace_back(u, -half_extent, v);
      pts.emplace_back(u, v, half_extent);
      pts.emplace_back(u, v, -half_extent);
    }
  }
  map.AddPoints(pts);
}

double RaycastClosedCube(const Eigen::Vector3d& origin_W,
                         const Eigen::Vector3d& dir_W,
                         double half_extent) {
  double best = std::numeric_limits<double>::infinity();
  for (int axis = 0; axis < 3; ++axis) {
    if (std::abs(dir_W[axis]) <= 1e-12) {
      continue;
    }
    const double wall = (dir_W[axis] > 0.0) ? half_extent : -half_extent;
    const double s = (wall - origin_W[axis]) / dir_W[axis];
    if (s > 0.0 && s < best) {
      best = s;
    }
  }
  return best;
}

// -----------------------------------------------------------------------------
// Test 1: Smooth X-Axis Pipe Degeneracy Detection & Wheel Odometry Convergence
// -----------------------------------------------------------------------------

TEST(IeskfDegeneracyAndWheelTest, SmoothXPipeDegeneracyRemappingAndWheelOdometryConvergence) {
  constexpr double kHalfWidth = 2.5;
  constexpr double kHalfHeight = 2.0;

  IVoxConfig ivox_cfg;
  ivox_cfg.resolution_m = 0.5;
  ivox_cfg.max_voxels = 50000;
  ivox_cfg.max_points_per_voxel = 25;
  ivox_cfg.min_intra_voxel_point_dist_m = 0.05;
  ivox_cfg.nearby_type = IVoxNearbyType::kNearby19;
  IVoxMap corridor_map(ivox_cfg);
  PopulateSmoothXCorridorMap(corridor_map, -10.0, 35.0, kHalfWidth, kHalfHeight, 0.20);

  // Add a few slight surface bumps on the walls to simulate noisy micro-roughness that would
  // corrupt X if degeneracy solution-remapping were not active!
  corridor_map.AddPoints({Eigen::Vector3d(2.1, 2.46, 0.2), Eigen::Vector3d(4.3, -2.45, -0.3)});

  auto run_corridor_trial = [&](bool enable_remapping,
                                bool use_wheel_odom,
                                double& out_final_x_err,
                                double& out_yz_rmse,
                                size_t& out_degen_detected_frames,
                                uint64_t& out_slip_rejections) {
    IeskfConfig cfg;
    cfg.max_iterations = 5;
    cfg.enable_point_level_weighting = true;
    cfg.wheel_slip_chi2_threshold = 9.348;  // 3-DoF 97.5% chi^2 gate
    cfg.degeneracy.translation_eigenvalue_threshold = 80.0;
    cfg.degeneracy.rotation_eigenvalue_threshold = 50.0;
    cfg.degeneracy.enable_solution_remapping = enable_remapping;

    ImuNoiseModel imu_noise;
    imu_noise.accel_cov = Eigen::Matrix3d::Identity() * 2.5e-2;
    imu_noise.gyro_cov = Eigen::Matrix3d::Identity() * 1e-4;
    imu_noise.accel_bias_rw_cov = Eigen::Matrix3d::Identity() * 1e-4;

    GeneralizedIESKF ieskf(cfg, imu_noise);

    // True motion: constant forward velocity v_x = 2.0 m/s along +X for 5.0 seconds (100 slices)
    IeskfState init_state;
    init_state.v_W_I = Eigen::Vector3d(2.0, 0.0, 0.0);
    ieskf.Reset(0, init_state);

    std::mt19937 rng(2026);
    std::normal_distribution<double> lidar_noise(0.0, 0.01);
    std::normal_distribution<double> wheel_noise(0.0, 0.02);

    // Uncalibrated IMU biases (+0.40 m/s^2 along X -> 0.5 * 0.40 * 5^2 = 5.0 m pure IMU X drift!)
    const Eigen::Vector3d true_ba_err(0.40, -0.18, 0.15);
    const Eigen::Vector3d true_bg_err(0.008, -0.006, 0.010);

    constexpr int kNumSlices = 80;
    constexpr double kSliceDt = 0.05;  // 4.0 seconds -> 8.0 m forward travel
    double yz_sq_err_sum = 0.0;
    out_degen_detected_frames = 0;

    for (int step = 1; step <= kNumSlices; ++step) {
      const double t_prev = (step - 1) * kSliceDt;
      const double t_curr = step * kSliceDt;

      // 10 IMU sub-steps (200 Hz)
      for (int sub = 1; sub <= 10; ++sub) {
        const common::Timestamp ts_imu =
            common::SecondsToTimestamp(t_prev + sub * (kSliceDt / 10.0));
        const Eigen::Vector3d meas_acc = Eigen::Vector3d(0.0, 0.0, 9.81) + true_ba_err;
        const Eigen::Vector3d meas_gyro = true_bg_err;
        ieskf.PredictImu(ts_imu, meas_acc, meas_gyro);
      }

      // Simulate 600 LiDAR points hitting the smooth X-corridor at true pose p_true = [2*t_curr, 0, 0]
      const Eigen::Vector3d true_pos(2.0 * t_curr, 0.0, 0.0);
      DeskewedPointCloud scan;
      scan.reference_timestamp_ns = common::SecondsToTimestamp(t_curr);
      scan.Reserve(600);

      for (int i = 0; i < 700; ++i) {
        const double az = 2.39996323 * i;
        const double el = -0.6 + 1.2 * ((i % 25) / 24.0);
        const Eigen::Vector3d dir(std::cos(el) * std::cos(az),
                                  std::cos(el) * std::sin(az),
                                  std::sin(el));
        // Avoid rays nearly parallel to X that travel > 20m down the open pipe
        double hit_s = 0.0;
        if (RaycastOpenXCorridor(true_pos, dir, kHalfWidth, kHalfHeight, 12.0, hit_s)) {
          DeskewedPoint dp;
          dp.position = (hit_s + lidar_noise(rng)) * dir;
          dp.covariance =
              ContinuousDeskewer::ComputeSensorFrameCovariance(dp.position, 0.015, 0.001);
          dp.sensor_id = 0;
          scan.points.push_back(dp);
        }
      }

      const LidarUpdateSummary summary = ieskf.UpdateLidar(scan, corridor_map);
      if (summary.health.is_translation_degenerate) {
        ++out_degen_detected_frames;
        ASSERT_FALSE(summary.health.degenerate_translation_directions.empty());
        // Degenerate eigenvector MUST align tightly with World X-axis [1, 0, 0]^T!
        const double x_alignment = std::abs(
            summary.health.degenerate_translation_directions[0].dot(Eigen::Vector3d::UnitX()));
        EXPECT_GT(x_alignment, 0.99);
        // X-pose covariance must be inflated relative to well-constrained Y/Z
        EXPECT_GT(summary.health.pose_covariance(3, 3),
                  50.0 * summary.health.pose_covariance(4, 4));
      }

      if (use_wheel_odom) {
        Eigen::Vector3d wheel_vel(2.0 + wheel_noise(rng), 0.0, 0.0);
        // Inject a severe wheel-slip outlier spike on step 40 to test Mahalanobis chi^2 rejection!
        if (step == 40) {
          wheel_vel.x() = 16.0;
        }
        const Eigen::Matrix3d wheel_cov = Eigen::Matrix3d::Identity() * (0.03 * 0.03);
        ieskf.UpdateExternalVelocity(wheel_vel, wheel_cov, common::Pose3d::Identity(), true_bg_err);
      }

      const Eigen::Vector3d est_pos = ieskf.state().p_W_I;
      const double yz_err_sq = est_pos.y() * est_pos.y() + est_pos.z() * est_pos.z();
      yz_sq_err_sum += yz_err_sq;
    }

    const double true_final_x = 2.0 * (kNumSlices * kSliceDt);  // 8.0 m
    out_final_x_err = std::abs(ieskf.state().p_W_I.x() - true_final_x);
    out_yz_rmse = std::sqrt(yz_sq_err_sum / static_cast<double>(kNumSlices));
    out_slip_rejections = ieskf.wheel_slip_rejections();
  };

  double x_err_unprotected = 0.0;
  double yz_rmse_unprotected = 0.0;
  size_t degen_frames_unprotected = 0;
  uint64_t slip_rej_unprotected = 0;
  run_corridor_trial(false, false, x_err_unprotected, yz_rmse_unprotected,
                     degen_frames_unprotected, slip_rej_unprotected);

  double x_err_remapped = 0.0;
  double yz_rmse_remapped = 0.0;
  size_t degen_frames_remapped = 0;
  uint64_t slip_rej_remapped = 0;
  run_corridor_trial(true, false, x_err_remapped, yz_rmse_remapped,
                     degen_frames_remapped, slip_rej_remapped);

  double x_err_with_wheel = 0.0;
  double yz_rmse_with_wheel = 0.0;
  size_t degen_frames_with_wheel = 0;
  uint64_t slip_rej_with_wheel = 0;
  run_corridor_trial(true, true, x_err_with_wheel, yz_rmse_with_wheel,
                     degen_frames_with_wheel, slip_rej_with_wheel);

  OMNICARTO_LOG_INFO(
      "[SmoothXPipeTest] Degeneracy detected on {}/80 frames | "
      "Unprotected LiDAR X error = {:.3f} m | "
      "Remapped (IMU-only) X error = {:.3f} m (YZ RMSE = {:.4f} m) | "
      "Remapped + WheelOdom X error = {:.4f} m (YZ RMSE = {:.4f} m, slip outliers rejected = {}).",
      degen_frames_with_wheel, x_err_unprotected, x_err_remapped, yz_rmse_remapped,
      x_err_with_wheel, yz_rmse_with_wheel, slip_rej_with_wheel);

  // 1. Every frame in the smooth X-pipe must detect X-axis translation degeneracy
  EXPECT_EQ(degen_frames_remapped, 80u);
  EXPECT_EQ(degen_frames_with_wheel, 80u);
  // 2. Solution remapping blocks spurious LiDAR X-divergence compared to unprotected IESKF
  EXPECT_LT(x_err_remapped, 0.5 * x_err_unprotected);
  // 3. Lateral YZ walls remain tightly locked (< 2 cm RMSE) despite uncalibrated IMU biases
  EXPECT_LT(yz_rmse_remapped, 0.02);
  EXPECT_LT(yz_rmse_with_wheel, 0.02);
  // 4. Wheel slip spike on step 40 must be caught and rejected by Mahalanobis chi^2 gate
  EXPECT_GE(slip_rej_with_wheel, 1u);
  // 5. Tightly-coupled wheel odometry converges X displacement error from ~3.2m down to < 0.10m
  EXPECT_LT(x_err_with_wheel, 0.10);
}

// -----------------------------------------------------------------------------
// Test 2: Heterogeneous Dual-LiDAR Point-Level Weighting vs Equal Weighting
// -----------------------------------------------------------------------------

TEST(IeskfHeterogeneousWeightingTest, PointLevelWeightingSignificantlyBeatsEqualWeighting) {
  constexpr double kRoomHalf = 8.0;
  IVoxConfig ivox_cfg;
  ivox_cfg.resolution_m = 0.4;
  ivox_cfg.max_voxels = 50000;
  ivox_cfg.nearby_type = IVoxNearbyType::kNearby19;
  IVoxMap room_map(ivox_cfg);
  PopulateCubicRoomMap(room_map, kRoomHalf, 0.20);

  // Pre-generate 35 frames of noisy dual-LiDAR scans:
  //   - LiDAR 0 (accurate main LiDAR): 400 pts, sigma_r = 0.005 m, sigma_theta = 0.0004 rad
  //   - LiDAR 1 (heavily polluted blindspot LiDAR): 1600 pts (4x count!), sigma_r = 0.22 m, sigma_theta = 0.02 rad
  constexpr int kNumFrames = 35;
  std::vector<common::Pose3d> gt_poses(kNumFrames);
  std::vector<DeskewedPointCloud> dual_scans(kNumFrames);

  std::mt19937 rng(777);
  std::normal_distribution<double> std_norm(0.0, 1.0);

  for (int k = 0; k < kNumFrames; ++k) {
    const double t = k * 0.05;
    const common::Pose3d T_W_I(
        common::ExpSO3(Eigen::Vector3d(0.15 * std::sin(t), -0.12 * t, 0.35 * t)),
        Eigen::Vector3d(1.5 * std::cos(t) - 1.5, 1.5 * std::sin(t), 0.3 * t));
    gt_poses[k] = T_W_I;

    DeskewedPointCloud cloud;
    cloud.reference_timestamp_ns = common::SecondsToTimestamp(t);
    cloud.Reserve(2000);

    auto add_simulated_lidar = [&](uint16_t sid, int count, double sigma_r, double sigma_theta) {
      for (int i = 0; i < count; ++i) {
        const double z = 1.0 - 2.0 * ((i + 0.5) / count);
        const double r_xy = std::sqrt(std::max(0.0, 1.0 - z * z));
        const double az = 2.39996323 * (i + sid * 313 + k * 17);
        const Eigen::Vector3d dir_I(r_xy * std::cos(az), r_xy * std::sin(az), z);
        const Eigen::Vector3d dir_W = T_W_I.RotateVector(dir_I);
        const double true_r = RaycastClosedCube(T_W_I.translation, dir_W, kRoomHalf);

        // Inject realistic radial + tangential bearing noise
        const Eigen::Vector3d ortho1 =
            (std::abs(dir_I.z()) < 0.9 ? dir_I.cross(Eigen::Vector3d::UnitZ())
                                       : dir_I.cross(Eigen::Vector3d::UnitX()))
                .normalized();
        const Eigen::Vector3d ortho2 = dir_I.cross(ortho1);
        const double noisy_r = std::max(0.3, true_r + sigma_r * std_norm(rng));
        const Eigen::Vector3d noisy_dir =
            (dir_I + sigma_theta * std_norm(rng) * ortho1 + sigma_theta * std_norm(rng) * ortho2)
                .normalized();

        DeskewedPoint dp;
        dp.position = noisy_r * noisy_dir;
        dp.covariance =
            ContinuousDeskewer::ComputeSensorFrameCovariance(dp.position, sigma_r, sigma_theta);
        dp.sensor_id = sid;
        cloud.points.push_back(dp);
      }
    };

    add_simulated_lidar(0, 400, 0.005, 0.0004);
    add_simulated_lidar(1, 1600, 0.22, 0.020);
    dual_scans[k] = std::move(cloud);
  }

  auto evaluate_mode = [&](bool point_level_weighting, double& out_pos_rmse, double& out_rot_rmse) {
    IeskfConfig cfg;
    cfg.max_iterations = 6;
    cfg.enable_point_level_weighting = point_level_weighting;
    cfg.uniform_point_sigma_m = 0.05;
    cfg.plane_model_sigma_m = 0.005;

    GeneralizedIESKF ieskf(cfg);
    IeskfState init;
    init.SetPose(gt_poses[0]);
    ieskf.Reset(0, init);

    double pos_sq_sum = 0.0;
    double rot_sq_sum = 0.0;

    for (int k = 1; k < kNumFrames; ++k) {
      // Perturbed prediction prior around ground truth to simulate noisy IMU prediction
      IeskfState pred_state;
      pred_state.SetPose(
          gt_poses[k] * common::Pose3d(common::ExpSO3(Eigen::Vector3d(0.015, -0.012, 0.018)),
                                       Eigen::Vector3d(0.04, -0.03, 0.025)));
      Eigen::MatrixXd loose_P = Eigen::MatrixXd::Identity(18, 18) * 1.0;
      ieskf.Reset(dual_scans[k].reference_timestamp_ns, pred_state, loose_P);

      ieskf.UpdateLidar(dual_scans[k], room_map);

      const double pos_err = (ieskf.state().p_W_I - gt_poses[k].translation).norm();
      const double rot_err =
          common::LogSO3(gt_poses[k].rotation.conjugate() * ieskf.state().R_W_I).norm();
      pos_sq_sum += pos_err * pos_err;
      rot_sq_sum += rot_err * rot_err;
    }

    out_pos_rmse = std::sqrt(pos_sq_sum / static_cast<double>(kNumFrames - 1));
    out_rot_rmse = std::sqrt(rot_sq_sum / static_cast<double>(kNumFrames - 1));
  };

  double equal_pos_rmse = 0.0;
  double equal_rot_rmse = 0.0;
  evaluate_mode(false, equal_pos_rmse, equal_rot_rmse);

  double weighted_pos_rmse = 0.0;
  double weighted_rot_rmse = 0.0;
  evaluate_mode(true, weighted_pos_rmse, weighted_rot_rmse);

  OMNICARTO_LOG_INFO(
      "[DualLidarWeightingTest] Equal-Weight RMSE: pos={:.4f} m, rot={:.5f} rad | "
      "Point-Weighted RMSE: pos={:.4f} m, rot={:.5f} rad (improvement = {:.2f}x).",
      equal_pos_rmse, equal_rot_rmse, weighted_pos_rmse, weighted_rot_rmse,
      equal_pos_rmse / std::max(1e-9, weighted_pos_rmse));

  EXPECT_LT(weighted_pos_rmse, 0.45 * equal_pos_rmse);
  EXPECT_LT(weighted_rot_rmse, 0.50 * equal_rot_rmse);
}

// -----------------------------------------------------------------------------
// Test 3: End-to-End LioFrontend Pipeline & Platform Profile Switching
// -----------------------------------------------------------------------------

TEST(LioFrontendPipelineTest, EndToEndMultiSensorTrackingAndPlatformProfileSwitch) {
  const std::string root_dir = OMNICARTO_SOURCE_DIR;
  auto load_res = config::ConfigLoader::LoadFromFiles(
      root_dir + "/config/platforms/platform_profile.yaml",
      root_dir + "/config/sensors/sensor_rig.yaml",
      root_dir + "/config/presets/algorithm_preset.yaml");
  ASSERT_TRUE(load_res.ok()) << load_res.validation.FormatErrors();

  load_res.config.algorithm.frontend.slice_period_sec = 0.05;
  load_res.config.algorithm.frontend.latency_guard_sec = 0.005;

  LioFrontend frontend(load_res.config);

  // Verify dynamic PlatformProfile switching (UAV disables wheel odometry & NHC; UGV re-enables)
  config::PlatformConfig uav_profile = load_res.config.platform;
  uav_profile.type = config::PlatformType::kUav;
  uav_profile.enable_wheel_odometry = true;
  frontend.SetPlatformProfile(uav_profile);
  EXPECT_FALSE(frontend.GetPlatformProfile().enable_wheel_odometry);

  frontend.SetPlatformProfile(load_res.config.platform);
  EXPECT_TRUE(frontend.GetPlatformProfile().enable_wheel_odometry);

  // Stream 0.50s of constant-velocity forward motion (v_x = 1.0 m/s) in a 20m cubic room
  IeskfState init_state;
  init_state.v_W_I = Eigen::Vector3d(1.0, 0.0, 0.0);
  frontend.InitializeState(0, init_state);

  for (int imu_i = 0; imu_i <= 120; ++imu_i) {
    sensor::ImuData imu;
    imu.timestamp_ns = static_cast<common::Timestamp>(imu_i) * 5'000'000LL;  // 200 Hz
    imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.81);
    imu.angular_velocity = Eigen::Vector3d::Zero();
    frontend.AddImu(imu);
  }

  for (int w_i = 1; w_i <= 12; ++w_i) {
    sensor::WheelOdomData wodom;
    wodom.timestamp_ns = static_cast<common::Timestamp>(w_i) * 50'000'000LL;
    wodom.linear_velocity = Eigen::Vector3d(1.0, 0.0, 0.0);
    frontend.AddWheelOdom(wodom);
  }

  const auto l0_ext = frontend.extrinsics().GetLidarToImu(0);
  const auto l1_ext = frontend.extrinsics().GetLidarToImu(1);
  ASSERT_TRUE(l0_ext.has_value());
  ASSERT_TRUE(l1_ext.has_value());

  std::vector<FrontendOdometryFrame> frames;
  for (int scan = 0; scan < 10; ++scan) {
    const double t0 = scan * 0.05;
    const double t1 = (scan + 1) * 0.05;

    auto make_scan = [&](uint16_t sid, const sensor::ExtrinsicCalibration& cal) {
      sensor::PointCloudPacket pkt;
      pkt.sensor_id = sid;
      pkt.Reserve(600);
      for (int i = 0; i < 600; ++i) {
        const double t = t0 + (static_cast<double>(i) / 600.0) * (t1 - t0);
        const common::Timestamp ts_true = common::SecondsToTimestamp(t);
        const common::Pose3d T_W_L =
            common::Pose3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(1.0 * t, 0.0, 0.0)) *
            cal.T_target_source;
        const double z = 1.0 - 2.0 * ((i + 0.5) / 600.0);
        const double r_xy = std::sqrt(std::max(0.0, 1.0 - z * z));
        const double az = 2.39996323 * (i + sid * 71);
        const Eigen::Vector3d d_L(r_xy * std::cos(az), r_xy * std::sin(az), z);
        const double s = RaycastClosedCube(T_W_L.translation, T_W_L.RotateVector(d_L), 10.0);
        const Eigen::Vector3d p_L = s * d_L;

        sensor::UnifiedPoint pt;
        pt.x = static_cast<float>(p_L.x());
        pt.y = static_cast<float>(p_L.y());
        pt.z = static_cast<float>(p_L.z());
        pt.intensity = 100.0f;
        pt.timestamp_ns = common::SafeAddTimestamp(ts_true, -cal.time_offset_ns);
        pt.sensor_id = sid;
        pt.flags = sensor::kPointFlagValid;
        pkt.points.push_back(pt);
      }
      pkt.timestamp_ns =
          common::SafeAddTimestamp(common::SecondsToTimestamp(t1), -cal.time_offset_ns);
      return pkt;
    };

    frontend.AddLidarPacket(make_scan(0, *l0_ext), &frames);
    frontend.AddLidarPacket(make_scan(1, *l1_ext), &frames);
  }

  ASSERT_GE(frames.size(), 8u);
  const auto& last = frames.back();
  const double expected_x = 1.0 * common::TimestampToSeconds(last.timestamp_ns);
  EXPECT_NEAR(last.T_world_imu.translation.x(), expected_x, 0.03);
  EXPECT_NEAR(last.T_world_imu.translation.y(), 0.0, 0.02);
  EXPECT_NEAR(last.T_world_imu.translation.z(), 0.0, 0.02);
}

// -----------------------------------------------------------------------------
// Test 4: Single-Frame 10,000-Point GeneralizedIESKF Update Benchmark
// -----------------------------------------------------------------------------

TEST(IeskfBenchmarkTest, SingleFrameTenThousandPointsUpdateLatency) {
  constexpr size_t kPointsPerFrame = 10000;
  constexpr int kBenchmarkFrames = 20;
  constexpr double kRoomHalf = 10.0;

  IVoxConfig ivox_cfg;
  ivox_cfg.resolution_m = 0.5;
  ivox_cfg.max_voxels = 100000;
  ivox_cfg.max_points_per_voxel = 20;
  ivox_cfg.nearby_type = IVoxNearbyType::kNearby19;
  IVoxMap map(ivox_cfg);
  PopulateCubicRoomMap(map, kRoomHalf, 0.25);

  IeskfConfig cfg;
  cfg.max_iterations = 5;
  cfg.convergence_eps = 1e-4;
  cfg.enable_point_level_weighting = true;
  GeneralizedIESKF ieskf(cfg);

  // Pre-build 20 frames of 10,000-point clouds to measure pure GeneralizedIESKF::UpdateLidar time
  std::vector<common::Pose3d> gt_poses(kBenchmarkFrames);
  std::vector<DeskewedPointCloud> clouds(kBenchmarkFrames);

  for (int f = 0; f < kBenchmarkFrames; ++f) {
    const double t = (f + 1) * 0.05;
    const common::Pose3d gt_pose(common::ExpSO3(Eigen::Vector3d(0.05 * t, -0.08 * t, 0.2 * t)),
                                 Eigen::Vector3d(0.8 * t, -0.4 * t, 0.15 * t));
    gt_poses[f] = gt_pose;

    DeskewedPointCloud cloud;
    cloud.reference_timestamp_ns = common::SecondsToTimestamp(t);
    cloud.Reserve(kPointsPerFrame);
    for (size_t i = 0; i < kPointsPerFrame; ++i) {
      const double z = 1.0 - 2.0 * ((static_cast<double>(i) + 0.5) / kPointsPerFrame);
      const double r_xy = std::sqrt(std::max(0.0, 1.0 - z * z));
      const double az = 2.39996323 * static_cast<double>(i + f * 37);
      const Eigen::Vector3d d_I(r_xy * std::cos(az), r_xy * std::sin(az), z);
      const double s = RaycastClosedCube(gt_pose.translation, gt_pose.RotateVector(d_I), kRoomHalf);

      DeskewedPoint dp;
      dp.position = s * d_I;
      dp.covariance = ContinuousDeskewer::ComputeSensorFrameCovariance(dp.position, 0.015, 0.001);
      dp.sensor_id = static_cast<uint16_t>(i & 1u);
      cloud.points.push_back(dp);
    }
    clouds[f] = std::move(cloud);
  }

  common::TimerCollector timer_collector;
  for (int f = 0; f < kBenchmarkFrames; ++f) {
    // Seed filter prior with realistic inter-frame prediction offset (3 cm + ~0.8 deg)
    IeskfState prior_state;
    prior_state.SetPose(
        gt_poses[f] * common::Pose3d(common::ExpSO3(Eigen::Vector3d(0.008, -0.006, 0.010)),
                                     Eigen::Vector3d(0.025, -0.015, 0.010)));
    Eigen::MatrixXd P0 = GeneralizedIESKF::MakeDefaultInitialCovariance(18);
    P0.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * 1e-2;
    P0.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * 1e-2;
    ieskf.Reset(clouds[f].reference_timestamp_ns, prior_state, P0);

    LidarUpdateSummary summary;
    {
      common::ScopedTimer timer(timer_collector, "GeneralizedIESKF_UpdateLidar_10k_Points");
      summary = ieskf.UpdateLidar(clouds[f], map);
    }

    EXPECT_GT(summary.valid_correspondences, 8000u);
    EXPECT_LT((ieskf.state().p_W_I - gt_poses[f].translation).norm(), 1e-2);
  }

  timer_collector.LogReport();
}

// -----------------------------------------------------------------------------
// Test 5 (Audit Verification): Online Multi-LiDAR Extrinsic Calibration
//   Initial bias on Auxiliary LiDAR 1: > 2.0 deg rotation + > 5.0 cm translation.
//   Verifies parallel normal-equation reduction & manifold state update convergence.
// -----------------------------------------------------------------------------

TEST(IeskfExtrinsicCalibrationTest, ConvergesFrom2DegAnd5CmInitialExtrinsicBias) {
  constexpr double kRoomHalf = 10.0;
  IVoxConfig ivox_cfg;
  ivox_cfg.resolution_m = 0.4;
  ivox_cfg.max_voxels = 50000;
  ivox_cfg.nearby_type = IVoxNearbyType::kNearby19;
  IVoxMap map(ivox_cfg);
  PopulateCubicRoomMap(map, kRoomHalf, 0.20);

  // Ground-truth extrinsics: Primary LiDAR 0 (locked identity) + Auxiliary LiDAR 1
  const common::Pose3d T_I_L0_true = common::Pose3d::Identity();
  const common::Pose3d T_I_L1_true(
      common::ExpSO3(Eigen::Vector3d(0.15, -0.20, 0.35)),
      Eigen::Vector3d(0.45, -0.30, 0.25));

  // Inject deliberate initial calibration error on LiDAR 1:
  //   Rotation bias = [+2.2 deg, -1.8 deg, +2.0 deg] (~3.45 deg norm > 2 deg!)
  //   Translation bias = [+0.050, -0.035, +0.030] m (~6.8 cm norm > 5 cm!)
  const Eigen::Vector3d rot_bias_rad =
      Eigen::Vector3d(2.2, -1.8, 2.0) * (common::kPi / 180.0);
  const Eigen::Vector3d trans_bias_m(0.050, -0.035, 0.030);
  const common::Pose3d T_I_L1_biased(
      T_I_L1_true.rotation * common::ExpSO3(rot_bias_rad),
      T_I_L1_true.translation + trans_bias_m);

  IeskfConfig cfg;
  cfg.max_iterations = 8;
  cfg.convergence_eps = 1e-5;
  cfg.estimate_lidar_extrinsics = true;
  cfg.parallel_grain_size = 128;  // Force TBB parallel_reduce path on 1200 points/frame!

  GeneralizedIESKF ieskf(cfg);
  IeskfState init_state;
  ieskf.Reset(0, init_state);
  ieskf.ConfigureOnlineLidarExtrinsics({{1, T_I_L1_biased}}, 0.12, 0.12);

  const double initial_rot_err_deg =
      common::LogSO3(T_I_L1_true.rotation.conjugate() *
                     ieskf.state().lidar_extrinsics.at(1).rotation)
          .norm() *
      (180.0 / common::kPi);
  const double initial_trans_err_m =
      (ieskf.state().lidar_extrinsics.at(1).translation - T_I_L1_true.translation).norm();
  ASSERT_GT(initial_rot_err_deg, 2.0);
  ASSERT_GT(initial_trans_err_m, 0.05);

  // Run 15 multi-LiDAR frames (600 pts LiDAR 0 + 600 pts LiDAR 1 = 1200 pts > parallel_grain_size)
  for (int f = 1; f <= 15; ++f) {
    const double t = f * 0.05;
    const common::Pose3d T_W_I_gt(
        common::ExpSO3(Eigen::Vector3d(0.08 * t, -0.06 * t, 0.25 * t)),
        Eigen::Vector3d(0.6 * t, -0.3 * t, 0.1 * t));

    // Propagate IMU slightly noisily to next frame
    ieskf.PredictImu(common::SecondsToTimestamp(t),
                     Eigen::Vector3d(0.0, 0.0, 9.81),
                     Eigen::Vector3d(0.08, -0.06, 0.25));

    const common::Pose3d T_I_L1_curr_est = ieskf.state().lidar_extrinsics.at(1);
    DeskewedPointCloud cloud;
    cloud.reference_timestamp_ns = common::SecondsToTimestamp(t);
    cloud.Reserve(1200);

    for (size_t i = 0; i < 1200; ++i) {
      const uint16_t sid = (i < 600) ? 0 : 1;
      const common::Pose3d& T_I_Lm_true = (sid == 0) ? T_I_L0_true : T_I_L1_true;
      const common::Pose3d& T_I_Lm_est = (sid == 0) ? T_I_L0_true : T_I_L1_curr_est;
      const common::Pose3d T_W_Lm_true = T_W_I_gt * T_I_Lm_true;

      const double z = 0.9 - 1.8 * ((static_cast<double>(i % 600) + 0.5) / 600.0);
      const double r_xy = std::sqrt(std::max(0.0, 1.0 - z * z));
      const double az = 2.39996323 * static_cast<double>(i + f * 53);
      const Eigen::Vector3d d_L(r_xy * std::cos(az), r_xy * std::sin(az), z);
      const double s =
          RaycastClosedCube(T_W_Lm_true.translation, T_W_Lm_true.RotateVector(d_L), kRoomHalf);
      const Eigen::Vector3d p_L = s * d_L;

      DeskewedPoint dp;
      dp.sensor_id = sid;
      dp.raw_lidar_point = p_L.cast<float>();
      dp.q_end_i = Eigen::Quaternionf::Identity();
      dp.position = T_I_Lm_est * p_L;
      dp.covariance = ContinuousDeskewer::ComputeSensorFrameCovariance(dp.position, 0.01, 0.001);
      cloud.points.push_back(dp);
    }

    const LidarUpdateSummary sum = ieskf.UpdateLidar(cloud, map);
    EXPECT_GT(sum.valid_correspondences, 900u);
  }

  const common::Pose3d T_I_L1_final = ieskf.state().lidar_extrinsics.at(1);
  const double final_rot_err_deg =
      common::LogSO3(T_I_L1_true.rotation.conjugate() * T_I_L1_final.rotation).norm() *
      (180.0 / common::kPi);
  const double final_trans_err_m = (T_I_L1_final.translation - T_I_L1_true.translation).norm();

  OMNICARTO_LOG_INFO(
      "[IESKF Online Extrinsic Calibration] Rot Error: {:.3f} deg -> {:.4f} deg | "
      "Trans Error: {:.4f} m -> {:.5f} m.",
      initial_rot_err_deg, final_rot_err_deg, initial_trans_err_m, final_trans_err_m);

  EXPECT_LT(final_rot_err_deg, 0.08);
  EXPECT_LT(final_trans_err_m, 0.004);
}

TEST(LioFrontendPipelineTest, StationaryHeaderTimestampedLidarNoOscillation) {
  config::SystemConfig sys_cfg;
  sys_cfg.platform.type = config::PlatformType::kUgv;
  sys_cfg.platform.enable_non_holonomic_constraint = false;
  sys_cfg.platform.enable_wheel_odometry = false;
  sys_cfg.platform.enable_gravity_alignment = true;
  sys_cfg.sensors.imu.rate_hz = 100.0;
  sys_cfg.sensors.imu.gravity_norm_mps2 = 9.81;
  sys_cfg.sensors.imu.invert_accel = true;  // Simulates negated specific force (a_z = -9.81 at rest)

  config::LidarSensorConfig lidar_cfg;
  lidar_cfg.sensor_id = 0;
  lidar_cfg.name = "header_ts_lidar";
  lidar_cfg.scan_rate_hz = 5.0;
  lidar_cfg.min_range_m = 0.5;
  lidar_cfg.max_range_m = 80.0;
  lidar_cfg.extrinsic.parent_frame = sys_cfg.sensors.imu.frame_id;
  lidar_cfg.extrinsic.child_frame = "rslidar";
  sys_cfg.sensors.lidars.push_back(lidar_cfg);

  sys_cfg.algorithm.frontend.slice_period_sec = 0.20;
  sys_cfg.algorithm.frontend.latency_guard_sec = 0.02;
  sys_cfg.algorithm.frontend.ieskf_max_iterations = 5;
  sys_cfg.algorithm.frontend.ivox_resolution_m = 0.5;

  LioFrontend frontend(sys_cfg);

  // Feed 100 Hz stationary IMU with negated specific force + realistic tiny bias
  constexpr int kNumScans = 26;
  constexpr double kScanPeriodSec = 0.20;
  const double total_sec = static_cast<double>(kNumScans) * kScanPeriodSec + 0.5;
  for (int i = 0; i <= static_cast<int>(total_sec * 100.0); ++i) {
    sensor::ImuData imu;
    imu.timestamp_ns = common::SecondsToTimestamp(0.01 * static_cast<double>(i));
    // Raw negated specific force (will be flipped to [+0.03, +0.01, +9.81] by invert_accel=true)
    imu.linear_acceleration = Eigen::Vector3d(-0.03, -0.01, -9.81);
    imu.angular_velocity = Eigen::Vector3d(0.0002, -0.0003, -0.001);
    frontend.AddImu(imu);
  }

  // Feed 5 Hz stationary LiDAR scans where ALL points share header.stamp (no per-point time)
  constexpr double kRoomHalf = 8.0;
  constexpr size_t kNumRays = 900;
  std::vector<FrontendOdometryFrame> all_frames;

  for (int k = 0; k < kNumScans; ++k) {
    const common::Timestamp scan_ts =
        common::SecondsToTimestamp(0.20 + static_cast<double>(k) * kScanPeriodSec);
    sensor::PointCloudPacket pkt;
    pkt.sensor_id = 0;
    pkt.timestamp_ns = scan_ts;
    pkt.points.reserve(kNumRays);

    for (size_t i = 0; i < kNumRays; ++i) {
      const double z = 0.9 - 1.8 * ((static_cast<double>(i) + 0.5) / static_cast<double>(kNumRays));
      const double r_xy = std::sqrt(std::max(0.0, 1.0 - z * z));
      const double az = 2.39996323 * static_cast<double>(i + k * 7);
      const Eigen::Vector3d dir(r_xy * std::cos(az), r_xy * std::sin(az), z);
      const double range = RaycastClosedCube(Eigen::Vector3d::Zero(), dir, kRoomHalf);
      const Eigen::Vector3d p = range * dir;

      sensor::UnifiedPoint pt;
      pt.x = static_cast<float>(p.x());
      pt.y = static_cast<float>(p.y());
      pt.z = static_cast<float>(p.z());
      pt.intensity = 100.0f;
      pt.timestamp_ns = scan_ts;  // All points share packet header timestamp
      pt.sensor_id = 0;
      pkt.points.push_back(pt);
    }

    std::vector<FrontendOdometryFrame> produced;
    frontend.AddLidarPacket(pkt, &produced);
    for (auto& f : produced) {
      all_frames.push_back(std::move(f));
    }
  }

  ASSERT_GE(all_frames.size(), 20u);
  double max_pos_drift = 0.0;
  for (const auto& frame : all_frames) {
    max_pos_drift = std::max(max_pos_drift, frame.T_world_imu.translation.norm());
  }
  EXPECT_LT(max_pos_drift, 0.05);
  EXPECT_LT(all_frames.back().T_world_imu.translation.norm(), 0.05);
}

}  // namespace
}  // namespace frontend
}  // namespace omnicarto
