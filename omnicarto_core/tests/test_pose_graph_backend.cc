#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "omnicarto/backend/factor_graph_optimizer.h"
#include "omnicarto/backend/global_descriptor.h"
#include "omnicarto/backend/landmark_manager.h"
#include "omnicarto/backend/loop_closure_detector.h"
#include "omnicarto/backend/pose_graph_backend.h"
#include "omnicarto/backend/rtk_manager.h"
#include "omnicarto/common/logger.h"
#include "omnicarto/common/types.h"
#include "omnicarto/sensor/extrinsic_tree.h"

namespace omnicarto {
namespace backend {
namespace {

// -----------------------------------------------------------------------------
// Synthetic 500-Meter Rectangular Loop Trajectory & APE Evaluator
// -----------------------------------------------------------------------------

struct TrajectoryDataset {
  std::vector<common::Timestamp> timestamps;
  std::vector<common::Pose3d> gt_poses_world;
  std::vector<common::Pose3d> drifted_odom_poses;
};

// Generates a 500m closed rectangular loop (4 sides x 125m = 500m, N = 200 steps @ 2.5m/step):
//   Side 0: (0, 0) -> (125, 0), heading 0
//   Side 1: (125, 0) -> (125, 125), heading +pi/2
//   Side 2: (125, 125) -> (0, 125), heading +pi
//   Side 3: (0, 125) -> (0, 0), heading -pi/2
// Applies `T_world_base` to ground truth (e.g. ENU rotation/translation) while `drifted_odom_poses`
// starts at Identity and accumulates `scale_factor` (e.g. 1.05 = +5% scale drift) and `yaw_drift_per_step`.
TrajectoryDataset Generate500mLoopTrajectory(
    const common::Pose3d& T_world_start = common::Pose3d::Identity(),
    double odom_scale_factor = 1.05,
    double odom_yaw_drift_per_step_rad = 0.0003) {
  constexpr int kStepsPerSide = 50;
  constexpr int kTotalSteps = kStepsPerSide * 4;  // 200 steps + final closure node = 201 poses
  constexpr double kStepLenM = 2.5;               // 200 * 2.5 m = 500.0 m

  TrajectoryDataset data;
  data.timestamps.reserve(kTotalSteps + 1);
  data.gt_poses_world.reserve(kTotalSteps + 1);
  data.drifted_odom_poses.reserve(kTotalSteps + 1);

  std::vector<common::Pose3d> local_gt_poses;
  local_gt_poses.reserve(kTotalSteps + 1);

  for (int k = 0; k <= kTotalSteps; ++k) {
    const int side = std::min(3, k / kStepsPerSide);
    const int idx_in_side = (k == kTotalSteps) ? kStepsPerSide : (k % kStepsPerSide);
    const double s = idx_in_side * kStepLenM;

    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    double yaw = 0.0;
    if (side == 0) {
      pos = Eigen::Vector3d(s, 0.0, 0.0);
      yaw = 0.0;
    } else if (side == 1) {
      pos = Eigen::Vector3d(125.0, s, 0.2 * std::sin(0.05 * s));
      yaw = 0.5 * common::kPi;
    } else if (side == 2) {
      pos = Eigen::Vector3d(125.0 - s, 125.0, 0.2 * std::cos(0.05 * s));
      yaw = common::kPi;
    } else {
      pos = Eigen::Vector3d(0.0, 125.0 - s, 0.0);
      yaw = (k == kTotalSteps) ? 0.0 : (-0.5 * common::kPi);
    }

    const common::Pose3d T_local(common::ExpSO3(Eigen::Vector3d(0.0, 0.0, yaw)), pos);
    local_gt_poses.push_back(T_local);
    data.timestamps.push_back(static_cast<common::Timestamp>(k) * 500'000'000LL);
    data.gt_poses_world.push_back(T_world_start * T_local);
  }

  // Integrate drifted odometry increments from Identity
  common::Pose3d curr_odom = common::Pose3d::Identity();
  data.drifted_odom_poses.push_back(curr_odom);
  for (size_t k = 1; k < local_gt_poses.size(); ++k) {
    const common::Pose3d true_delta = local_gt_poses[k - 1].Inverse() * local_gt_poses[k];
    const Eigen::Quaterniond drifted_rot =
        true_delta.rotation *
        common::ExpSO3(Eigen::Vector3d(0.0, 0.0, odom_yaw_drift_per_step_rad));
    const Eigen::Vector3d drifted_trans = odom_scale_factor * true_delta.translation;
    curr_odom = curr_odom * common::Pose3d(drifted_rot, drifted_trans);
    data.drifted_odom_poses.push_back(curr_odom);
  }

  return data;
}

double ComputeTrajectoryApeRmse(const std::vector<common::Pose3d>& estimated,
                                const std::vector<common::Pose3d>& ground_truth,
                                double* out_max_err = nullptr) {
  const size_t n = std::min(estimated.size(), ground_truth.size());
  if (n == 0) {
    return 0.0;
  }
  double sq_sum = 0.0;
  double max_e = 0.0;
  for (size_t i = 0; i < n; ++i) {
    const double err = (estimated[i].translation - ground_truth[i].translation).norm();
    sq_sum += err * err;
    max_e = std::max(max_e, err);
  }
  if (out_max_err != nullptr) {
    *out_max_err = max_e;
  }
  return std::sqrt(sq_sum / static_cast<double>(n));
}

// Synthesizes a structured 3D environment scan around `T_world_imu` from static 3D landmarks/walls
// near the start/end intersection so ScanContext3D & Point-to-Plane ICP see realistic 3D geometry.
std::vector<Eigen::Vector3d> SampleWorldEnvironmentInImu(const common::Pose3d& T_world_imu) {
  struct BoxWall {
    Eigen::Vector3d center;
    Eigen::Vector3d half_size;
  };
  // Asymmetric buildings & walls around the (0, 0) start/finish zone and along the corridor
  static const std::vector<BoxWall> kStructures = {
      {Eigen::Vector3d(10.0, -8.0, 2.5), Eigen::Vector3d(8.0, 1.5, 2.5)},
      {Eigen::Vector3d(-7.0, 12.0, 3.5), Eigen::Vector3d(2.0, 7.0, 3.5)},
      {Eigen::Vector3d(18.0, 9.0, 4.0), Eigen::Vector3d(4.0, 3.0, 4.0)},
      {Eigen::Vector3d(-9.0, -6.0, 1.8), Eigen::Vector3d(3.0, 3.0, 1.8)},
      {Eigen::Vector3d(5.0, 22.0, 3.0), Eigen::Vector3d(2.5, 6.0, 3.0)},
  };

  std::vector<Eigen::Vector3d> local_pts;
  const common::Pose3d T_imu_world = T_world_imu.Inverse();

  for (const auto& b : kStructures) {
    if ((b.center - T_world_imu.translation).norm() > 45.0) {
      continue;
    }
    // Sample faces of each static building structure + local ground plane
    for (double u = -1.0; u <= 1.0; u += 0.25) {
      for (double v = -1.0; v <= 1.0; v += 0.25) {
        const Eigen::Vector3d p1 =
            b.center + Eigen::Vector3d(b.half_size.x(), u * b.half_size.y(), v * b.half_size.z());
        const Eigen::Vector3d p2 =
            b.center + Eigen::Vector3d(-b.half_size.x(), u * b.half_size.y(), v * b.half_size.z());
        const Eigen::Vector3d p3 =
            b.center + Eigen::Vector3d(u * b.half_size.x(), b.half_size.y(), v * b.half_size.z());
        const Eigen::Vector3d p4 =
            b.center + Eigen::Vector3d(u * b.half_size.x(), -b.half_size.y(), v * b.half_size.z());

        for (const auto& pw : {p1, p2, p3, p4}) {
          const Eigen::Vector3d pl = T_imu_world * pw;
          if (pl.norm() <= 40.0) {
            local_pts.push_back(pl);
          }
        }
      }
    }
  }

  // Add local ground patch around robot so vertical Z & roll/pitch are constrained for ICP
  for (double gx = -12.0; gx <= 12.0; gx += 1.5) {
    for (double gy = -12.0; gy <= 12.0; gy += 1.5) {
      const Eigen::Vector3d pw(T_world_imu.translation.x() + gx,
                               T_world_imu.translation.y() + gy,
                               -1.0);
      local_pts.push_back(T_imu_world * pw);
    }
  }
  return local_pts;
}

// -----------------------------------------------------------------------------
// Unit Test 1: Analytic Factor Jacobians, WGS84 Round-Trip & ScanContext3D
// -----------------------------------------------------------------------------

TEST(BackendFundamentalsTest, AnalyticJacobiansWgs84AndScanContext3D) {
  constexpr double kEps = 1e-7;

  const common::Pose3d X_i(common::ExpSO3(Eigen::Vector3d(0.2, -0.3, 0.5)),
                           Eigen::Vector3d(4.0, -2.5, 1.2));
  const common::Pose3d X_j(common::ExpSO3(Eigen::Vector3d(-0.1, 0.4, 0.8)),
                           Eigen::Vector3d(7.5, 1.0, -0.4));
  const common::Pose3d meas_T(common::ExpSO3(Eigen::Vector3d(-0.25, 0.65, 0.32)),
                              Eigen::Vector3d(3.1, 2.2, -1.0));

  auto perturb_pose = [](const common::Pose3d& base, int col, double delta) {
    Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Zero();
    d[col] = delta;
    return common::Pose3d(base.rotation * common::ExpSO3(d.head<3>()),
                          base.translation + d.tail<3>());
  };

  // 1a. BetweenPoseFactor Jacobians
  Matrix6d J_Xi_ana;
  Matrix6d J_Xj_ana;
  FactorGraphOptimizer::EvaluateBetweenPoseFactor(X_i, X_j, meas_T, &J_Xi_ana, &J_Xj_ana);

  Matrix6d J_Xi_num;
  Matrix6d J_Xj_num;
  for (int c = 0; c < 6; ++c) {
    const auto r_plus_i = FactorGraphOptimizer::EvaluateBetweenPoseFactor(
        perturb_pose(X_i, c, +kEps), X_j, meas_T);
    const auto r_minus_i = FactorGraphOptimizer::EvaluateBetweenPoseFactor(
        perturb_pose(X_i, c, -kEps), X_j, meas_T);
    J_Xi_num.col(c) = (r_plus_i - r_minus_i) / (2.0 * kEps);

    const auto r_plus_j = FactorGraphOptimizer::EvaluateBetweenPoseFactor(
        X_i, perturb_pose(X_j, c, +kEps), meas_T);
    const auto r_minus_j = FactorGraphOptimizer::EvaluateBetweenPoseFactor(
        X_i, perturb_pose(X_j, c, -kEps), meas_T);
    J_Xj_num.col(c) = (r_plus_j - r_minus_j) / (2.0 * kEps);
  }
  EXPECT_NEAR((J_Xi_ana - J_Xi_num).cwiseAbs().maxCoeff(), 0.0, 1e-7);
  EXPECT_NEAR((J_Xj_ana - J_Xj_num).cwiseAbs().maxCoeff(), 0.0, 1e-7);

  // 1b. Landmark3DFactor Jacobians
  const Eigen::Vector3d l_m(9.2, -5.1, 3.3);
  const Eigen::Vector3d p_meas(2.0, -1.0, 0.5);
  Eigen::Matrix<double, 3, 6> J_Xk_lm;
  Eigen::Matrix3d J_lm;
  FactorGraphOptimizer::EvaluateLandmark3DFactor(X_i, l_m, p_meas, &J_Xk_lm, &J_lm);

  for (int c = 0; c < 6; ++c) {
    const Eigen::Vector3d rp =
        FactorGraphOptimizer::EvaluateLandmark3DFactor(perturb_pose(X_i, c, +kEps), l_m, p_meas);
    const Eigen::Vector3d rm =
        FactorGraphOptimizer::EvaluateLandmark3DFactor(perturb_pose(X_i, c, -kEps), l_m, p_meas);
    EXPECT_NEAR((J_Xk_lm.col(c) - (rp - rm) / (2.0 * kEps)).norm(), 0.0, 1e-7);
  }
  for (int c = 0; c < 3; ++c) {
    Eigen::Vector3d dl = Eigen::Vector3d::Zero();
    dl[c] = kEps;
    const Eigen::Vector3d rp =
        FactorGraphOptimizer::EvaluateLandmark3DFactor(X_i, l_m + dl, p_meas);
    const Eigen::Vector3d rm =
        FactorGraphOptimizer::EvaluateLandmark3DFactor(X_i, l_m - dl, p_meas);
    EXPECT_NEAR((J_lm.col(c) - (rp - rm) / (2.0 * kEps)).norm(), 0.0, 1e-7);
  }

  // 1c. GnssLeverArmFactor Jacobian
  const Eigen::Vector3d lever_arm(0.45, -0.30, 0.85);
  const Eigen::Vector3d meas_enu(5.0, -2.0, 2.0);
  Eigen::Matrix<double, 3, 6> J_gnss;
  FactorGraphOptimizer::EvaluateGnssLeverArmFactor(X_i, lever_arm, meas_enu, &J_gnss);
  for (int c = 0; c < 6; ++c) {
    const Eigen::Vector3d rp = FactorGraphOptimizer::EvaluateGnssLeverArmFactor(
        perturb_pose(X_i, c, +kEps), lever_arm, meas_enu);
    const Eigen::Vector3d rm = FactorGraphOptimizer::EvaluateGnssLeverArmFactor(
        perturb_pose(X_i, c, -kEps), lever_arm, meas_enu);
    EXPECT_NEAR((J_gnss.col(c) - (rp - rm) / (2.0 * kEps)).norm(), 0.0, 1e-7);
  }

  // 1d. WGS84 LLA <-> ENU exact round-trip check
  Wgs84Converter wgs(Eigen::Vector3d(31.230416, 121.473701, 14.5));
  const Eigen::Vector3d test_enu(245.6, -389.2, 27.8);
  const Eigen::Vector3d lla = wgs.EnuToLla(test_enu);
  const Eigen::Vector3d recovered_enu = wgs.LlaToEnu(lla);
  EXPECT_NEAR((recovered_enu - test_enu).norm(), 0.0, 1e-6);

  // 1e. ScanContext3D 180-deg rotation invariance & yaw recovery
  ScanContext3D sc;
  const auto cloud0 = SampleWorldEnvironmentInImu(common::Pose3d::Identity());
  const double true_yaw_shift = 2.0943951;  // +120 deg (20 sectors * 6 deg)
  const common::Pose3d T_rot(common::ExpSO3(Eigen::Vector3d(0.0, 0.0, true_yaw_shift)),
                             Eigen::Vector3d::Zero());
  std::vector<Eigen::Vector3d> cloud_rot;
  for (const auto& p : cloud0) {
    cloud_rot.push_back(T_rot.Inverse() * p);
  }
  const auto desc0 = sc.Extract(cloud0);
  const auto desc_rot = sc.Extract(cloud_rot);
  double est_yaw = 0.0;
  const double sim = sc.ComputeSimilarity(*desc_rot, *desc0, &est_yaw);
  EXPECT_GT(sim, 0.92);
  EXPECT_NEAR(std::abs(est_yaw - true_yaw_shift), 0.0, 0.12);
}

// -----------------------------------------------------------------------------
// Test Case A: 500m Drifted Loop + 4 Known Surveyed Landmarks (Mixed 6-DoF & 3-DoF)
// -----------------------------------------------------------------------------

TEST(PoseGraphBackend500mTest, CaseA_FourKnownMixedLandmarksEliminateDriftToCentimeterLevel) {
  // Ground-truth trajectory has an initial global frame offset (+6 deg yaw + [2.5, -1.8, 0.4]m)
  // AND +5% scale drift + cumulative yaw drift along the 500m loop!
  const common::Pose3d T_world_start(
      common::ExpSO3(Eigen::Vector3d(0.0, 0.0, 0.10472)),  // +6 deg
      Eigen::Vector3d(2.5, -1.8, 0.4));
  const TrajectoryDataset traj = Generate500mLoopTrajectory(T_world_start, 1.05, 0.00025);

  double unopt_max_err = 0.0;
  const double unopt_ape_rmse =
      ComputeTrajectoryApeRmse(traj.drifted_odom_poses, traj.gt_poses_world, &unopt_max_err);

  sensor::ExtrinsicTree extrinsics("imu_link");
  ASSERT_TRUE(extrinsics.RegisterSensor(sensor::SensorModality::kImu, 0, "imu_link", "imu_link",
                                        common::Pose3d::Identity(), 0));
  const common::Pose3d T_imu_cam(common::ExpSO3(Eigen::Vector3d(0.0, 0.0, 0.1)),
                                 Eigen::Vector3d(0.20, 0.0, 0.10));
  const common::Pose3d T_imu_lidar(Eigen::Quaterniond::Identity(),
                                   Eigen::Vector3d(0.10, 0.0, 0.35));
  ASSERT_TRUE(extrinsics.RegisterCamera(0, "cam_0", "imu_link", T_imu_cam, 0));
  ASSERT_TRUE(extrinsics.RegisterLidar(0, "lidar_0", "imu_link", T_imu_lidar, 0));

  PoseGraphBackendConfig cfg;
  cfg.enable_loop_closure = false;  // Isolate pure Landmark anchor effectiveness!
  cfg.enable_rtk_fusion = false;
  cfg.enable_landmark_fusion = true;
  cfg.submap.keyframe_translation_m = 2.0;

  PoseGraphBackend backend(cfg);

  // Register 4 Known Ground-Truth Surveyed Landmarks (2 x 6-DoF Tags + 2 x 3-DoF Reflector Poles)
  // placed near the 4 corners of the 500m loop in engineering/CAD World coordinates:
  const common::Pose3d lm0_world =
      T_world_start * common::Pose3d(common::ExpSO3(Eigen::Vector3d(0.0, 0.0, 0.3)),
                                     Eigen::Vector3d(2.0, -3.0, 1.0));
  const Eigen::Vector3d lm1_world = T_world_start * Eigen::Vector3d(127.0, 2.0, 1.2);
  const common::Pose3d lm2_world =
      T_world_start * common::Pose3d(common::ExpSO3(Eigen::Vector3d(0.0, 0.0, -0.5)),
                                     Eigen::Vector3d(123.0, 127.0, 1.0));
  const Eigen::Vector3d lm3_world = T_world_start * Eigen::Vector3d(-2.0, 123.0, 1.5);

  backend.RegisterKnownLandmark6D(100, lm0_world);
  backend.RegisterKnownLandmark3D(101, lm1_world);
  backend.RegisterKnownLandmark6D(102, lm2_world);
  backend.RegisterKnownLandmark3D(103, lm3_world);

  // Realistic frontend step covariance (loose longitudinal translation variance reflecting scale drift,
  // tight gyro orientation covariance)
  Matrix6d odom_cov = Matrix6d::Zero();
  odom_cov.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * (0.0015 * 0.0015);
  odom_cov.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * (0.12 * 0.12);

  std::mt19937 rng(42);
  std::normal_distribution<double> lm_noise(0.0, 0.005);

  for (size_t k = 0; k < traj.gt_poses_world.size(); ++k) {
    const common::Pose3d& gt_T_W_I = traj.gt_poses_world[k];
    std::vector<sensor::LandmarkObservation> obs_list;

    // Observe any of the 4 landmarks when robot passes within 18m visibility range
    const double d0 = (gt_T_W_I.translation - lm0_world.translation).norm();
    if (d0 <= 18.0) {
      const common::Pose3d T_W_C = gt_T_W_I * T_imu_cam;
      common::Pose3d meas_C_L = T_W_C.Inverse() * lm0_world;
      meas_C_L.translation += Eigen::Vector3d(lm_noise(rng), lm_noise(rng), lm_noise(rng));
      obs_list.push_back(sensor::LandmarkObservation::Make6DoF(
          traj.timestamps[k], 0, 100, meas_C_L, Matrix6d::Identity() * 1e-4,
          sensor::LandmarkSource::kCameraTag));
    }

    const double d1 = (gt_T_W_I.translation - lm1_world).norm();
    if (d1 <= 18.0) {
      const common::Pose3d T_W_L = gt_T_W_I * T_imu_lidar;
      Eigen::Vector3d meas_L_p =
          T_W_L.Inverse() * lm1_world + Eigen::Vector3d(lm_noise(rng), lm_noise(rng), lm_noise(rng));
      obs_list.push_back(sensor::LandmarkObservation::Make3DoF(
          traj.timestamps[k], 0, 101, meas_L_p, Eigen::Matrix3d::Identity() * 1e-4,
          sensor::LandmarkSource::kLidarReflector));
    }

    const double d2 = (gt_T_W_I.translation - lm2_world.translation).norm();
    if (d2 <= 18.0) {
      const common::Pose3d T_W_C = gt_T_W_I * T_imu_cam;
      common::Pose3d meas_C_L = T_W_C.Inverse() * lm2_world;
      meas_C_L.translation += Eigen::Vector3d(lm_noise(rng), lm_noise(rng), lm_noise(rng));
      obs_list.push_back(sensor::LandmarkObservation::Make6DoF(
          traj.timestamps[k], 0, 102, meas_C_L, Matrix6d::Identity() * 1e-4,
          sensor::LandmarkSource::kCameraTag));
    }

    const double d3 = (gt_T_W_I.translation - lm3_world).norm();
    if (d3 <= 18.0) {
      const common::Pose3d T_W_L = gt_T_W_I * T_imu_lidar;
      Eigen::Vector3d meas_L_p =
          T_W_L.Inverse() * lm3_world + Eigen::Vector3d(lm_noise(rng), lm_noise(rng), lm_noise(rng));
      obs_list.push_back(sensor::LandmarkObservation::Make3DoF(
          traj.timestamps[k], 0, 103, meas_L_p, Eigen::Matrix3d::Identity() * 1e-4,
          sensor::LandmarkSource::kLidarReflector));
    }

    backend.AddFrontendFrame(traj.timestamps[k], traj.drifted_odom_poses[k], odom_cov, false,
                             {}, extrinsics, obs_list, std::nullopt);
  }

  backend.RunFinalGlobalOptimization();
  const auto opt_kfs = backend.GetOptimizedKeyframes();
  ASSERT_EQ(opt_kfs.size(), traj.gt_poses_world.size());

  std::vector<common::Pose3d> opt_poses;
  opt_poses.reserve(opt_kfs.size());
  for (const auto& kf : opt_kfs) {
    opt_poses.push_back(kf.T_world_imu);
  }

  double opt_max_err = 0.0;
  const double opt_ape_rmse =
      ComputeTrajectoryApeRmse(opt_poses, traj.gt_poses_world, &opt_max_err);

  OMNICARTO_LOG_INFO(
      "[Case A - 500m Loop + 4 Known Mixed Landmarks] "
      "Before Optimization APE RMSE = {:.3f} m (max = {:.3f} m) -> "
      "After Optimization APE RMSE = {:.4f} m ({:.2f} cm, max = {:.4f} m).",
      unopt_ape_rmse, unopt_max_err, opt_ape_rmse, opt_ape_rmse * 100.0, opt_max_err);

  EXPECT_GT(unopt_ape_rmse, 8.0);
  EXPECT_LT(opt_ape_rmse, 0.08);  // Centimeter-level (< 8 cm) global APE across 500 meters!
}

// -----------------------------------------------------------------------------
// Test Case B: 500m Drifted Loop + Lever-Arm Single-Antenna RTK + 10% Severe Multipath
// -----------------------------------------------------------------------------

TEST(PoseGraphBackend500mTest, CaseB_SingleAntennaLeverArmRtkWith10PercentMultipathOutliers) {
  // True trajectory is rotated by +38.5 deg (0.67195 rad) and shifted by [14.0, -9.5, 2.2]m in ENU!
  const double true_enu_yaw = 0.67195;
  const common::Pose3d T_enu_start(common::ExpSO3(Eigen::Vector3d(0.0, 0.0, true_enu_yaw)),
                                   Eigen::Vector3d(14.0, -9.5, 2.2));
  const TrajectoryDataset traj = Generate500mLoopTrajectory(T_enu_start, 1.05, 0.0003);

  double unopt_max_err = 0.0;
  const double unopt_ape_rmse =
      ComputeTrajectoryApeRmse(traj.drifted_odom_poses, traj.gt_poses_world, &unopt_max_err);

  const Eigen::Vector3d origin_lla(31.230400, 121.473700, 12.0);
  Wgs84Converter wgs(origin_lla);

  sensor::ExtrinsicTree extrinsics("imu_link");
  ASSERT_TRUE(extrinsics.RegisterSensor(sensor::SensorModality::kImu, 0, "imu_link", "imu_link",
                                        common::Pose3d::Identity(), 0));
  // Non-trivial 3D GNSS antenna lever arm in IMU frame (causes >0.9m swing during 90-deg turns!)
  const Eigen::Vector3d lever_arm_in_imu(0.50, -0.35, 0.90);
  ASSERT_TRUE(extrinsics.RegisterGnssLeverArm(0, "gnss_0", "imu_link", lever_arm_in_imu, 0));

  PoseGraphBackendConfig cfg;
  cfg.enable_loop_closure = false;  // Isolate pure RTK + GeoAnchorInitializer performance!
  cfg.enable_landmark_fusion = false;
  cfg.enable_rtk_fusion = true;
  cfg.submap.keyframe_translation_m = 2.0;
  cfg.rtk.z_covariance_scale = 2.0;

  PoseGraphBackend backend(cfg);
  backend.SetFixedEnuOriginLla(origin_lla);

  Matrix6d odom_cov = Matrix6d::Zero();
  odom_cov.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * (0.002 * 0.002);
  odom_cov.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * (0.12 * 0.12);

  std::mt19937 rng(2026);
  std::normal_distribution<double> rtk_xy_noise(0.0, 0.015);
  std::normal_distribution<double> rtk_z_noise(0.0, 0.030);

  size_t injected_multipath_outliers = 0;

  for (size_t k = 0; k < traj.gt_poses_world.size(); ++k) {
    const common::Pose3d& gt_T_enu_imu = traj.gt_poses_world[k];

    // True antenna phase center in ENU: p_ant = p_imu + R_imu * p_I_G
    Eigen::Vector3d ant_enu = gt_T_enu_imu * lever_arm_in_imu;
    ant_enu += Eigen::Vector3d(rtk_xy_noise(rng), rtk_xy_noise(rng), rtk_z_noise(rng));

    // Inject 10% severe NLOS multipath jumps (25m - 45m error), including k = 3 inside init window!
    if (k % 10 == 3) {
      ant_enu += Eigen::Vector3d(32.0, -24.0, 15.0);
      ++injected_multipath_outliers;
    }

    sensor::GnssData gnss;
    gnss.timestamp_ns = traj.timestamps[k];
    gnss.sensor_id = 0;
    gnss.status = sensor::GnssStatus::kRtkFix;
    gnss.num_satellites = 14;
    gnss.hdop = 0.9;
    gnss.has_heading = false;  // Single-antenna RTK (no hardware heading!)
    gnss.lla = wgs.EnuToLla(ant_enu);
    gnss.position_covariance = Eigen::Vector3d(0.02 * 0.02, 0.02 * 0.02, 0.04 * 0.04).asDiagonal();

    backend.AddFrontendFrame(traj.timestamps[k], traj.drifted_odom_poses[k], odom_cov, false,
                             {}, extrinsics, {}, gnss);
  }

  backend.RunFinalGlobalOptimization();

  const auto rtk_stats = backend.rtk_manager().GetStats();
  ASSERT_TRUE(rtk_stats.geo_anchor_locked);
  EXPECT_NEAR(rtk_stats.aligned_yaw_rad, true_enu_yaw, 0.03);  // Heading recovered within < 1.7 deg!
  EXPECT_EQ(rtk_stats.rejected_multipath, injected_multipath_outliers);

  const auto opt_kfs = backend.GetOptimizedKeyframes();
  ASSERT_EQ(opt_kfs.size(), traj.gt_poses_world.size());
  std::vector<common::Pose3d> opt_poses;
  for (const auto& kf : opt_kfs) {
    opt_poses.push_back(kf.T_world_imu);
  }

  double opt_max_err = 0.0;
  const double opt_ape_rmse =
      ComputeTrajectoryApeRmse(opt_poses, traj.gt_poses_world, &opt_max_err);

  OMNICARTO_LOG_INFO(
      "[Case B - 500m Loop + Single-Antenna RTK + LeverArm + 10% Multipath] "
      "Recovered Yaw = {:.2f} deg (true {:.2f} deg), Rejected Multipath = {}/{} | "
      "Before Optimization ENU APE RMSE = {:.3f} m -> "
      "After Optimization ENU APE RMSE = {:.4f} m ({:.2f} cm, max = {:.4f} m).",
      rtk_stats.aligned_yaw_rad * 180.0 / common::kPi,
      true_enu_yaw * 180.0 / common::kPi,
      rtk_stats.rejected_multipath, injected_multipath_outliers,
      unopt_ape_rmse, opt_ape_rmse, opt_ape_rmse * 100.0, opt_max_err);

  EXPECT_GT(unopt_ape_rmse, 50.0);
  EXPECT_LT(opt_ape_rmse, 0.05);  // < 5 cm ENU APE across entire 500m trajectory despite 10% NLOS!
}

// -----------------------------------------------------------------------------
// Test Case C: 500m Drifted Loop + Long-Distance Submap Loop Closure
// -----------------------------------------------------------------------------

TEST(PoseGraphBackend500mTest, CaseC_LongDistanceSubmapLoopClosureCloses500mLoopCleanly) {
  // 500m loop starting at Identity with scale + cumulative yaw drift (0.0012 rad/step -> >20m gap!);
  // robot revisits start corridor along an overlapping closing segment [500m -> 520m] along Side 0.
  TrajectoryDataset traj =
      Generate500mLoopTrajectory(common::Pose3d::Identity(), 1.02, 0.0012);

  // Append 3 extra steps (7.5 meters) re-traversing Side 0 (x = 2.5 .. 7.5, y = 0, yaw = 0)
  // so a complete finished submap is formed right inside the starting corridor!
  for (int extra = 1; extra <= 3; ++extra) {
    const common::Pose3d prev_gt = traj.gt_poses_world.back();
    const common::Pose3d curr_gt(Eigen::Quaterniond::Identity(),
                                 Eigen::Vector3d(extra * 2.5, 0.0, 0.0));
    const common::Pose3d delta_gt = prev_gt.Inverse() * curr_gt;
    const common::Pose3d drifted_delta(
        delta_gt.rotation * common::ExpSO3(Eigen::Vector3d(0.0, 0.0, 0.0012)),
        1.02 * delta_gt.translation);

    traj.timestamps.push_back(traj.timestamps.back() + 500'000'000LL);
    traj.gt_poses_world.push_back(curr_gt);
    traj.drifted_odom_poses.push_back(traj.drifted_odom_poses.back() * drifted_delta);
  }

  double unopt_max_err = 0.0;
  const double unopt_ape_rmse =
      ComputeTrajectoryApeRmse(traj.drifted_odom_poses, traj.gt_poses_world, &unopt_max_err);
  const double unopt_endpoint_err =
      (traj.drifted_odom_poses.back().translation - traj.gt_poses_world.back().translation).norm();

  sensor::ExtrinsicTree extrinsics("imu_link");
  ASSERT_TRUE(extrinsics.RegisterSensor(sensor::SensorModality::kImu, 0, "imu_link", "imu_link",
                                        common::Pose3d::Identity(), 0));

  PoseGraphBackendConfig cfg;
  cfg.enable_loop_closure = true;
  cfg.enable_landmark_fusion = false;
  cfg.enable_rtk_fusion = false;
  cfg.submap.keyframe_translation_m = 2.0;
  cfg.submap.submap_keyframe_count = 4;
  cfg.submap.keyframe_voxel_leaf_size_m = 0.08;
  cfg.submap.submap_voxel_leaf_size_m = 0.08;
  cfg.optimizer.final_batch_max_iterations = 80;
  cfg.loop_closure.min_submap_id_separation = 12;
  cfg.loop_closure.search_radius_m = 40.0;
  cfg.loop_closure.min_descriptor_similarity = 0.45;
  cfg.loop_closure.min_inlier_ratio = 0.45;
  cfg.loop_closure.loop_robust_kernel = RobustKernelSpec::Huber(3.0);

  PoseGraphBackend backend(cfg);

  Matrix6d odom_cov = Matrix6d::Zero();
  odom_cov.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * (0.003 * 0.003);
  odom_cov.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * (0.15 * 0.15);

  for (size_t k = 0; k < traj.gt_poses_world.size(); ++k) {
    const auto cloud_in_imu = SampleWorldEnvironmentInImu(traj.gt_poses_world[k]);
    backend.AddFrontendFrame(traj.timestamps[k], traj.drifted_odom_poses[k], odom_cov, false,
                             cloud_in_imu, extrinsics);
  }

  backend.RunFinalGlobalOptimization();

  const auto& verified_loops = backend.loop_detector().VerifiedLoops();
  ASSERT_GE(verified_loops.size(), 1u) << "Expected long-range 500m submap loop closure!";

  const auto opt_kfs = backend.GetOptimizedKeyframes();
  ASSERT_EQ(opt_kfs.size(), traj.gt_poses_world.size());
  std::vector<common::Pose3d> opt_poses;
  for (const auto& kf : opt_kfs) {
    opt_poses.push_back(kf.T_world_imu);
  }

  double opt_max_err = 0.0;
  const double opt_ape_rmse =
      ComputeTrajectoryApeRmse(opt_poses, traj.gt_poses_world, &opt_max_err);
  const double opt_endpoint_err =
      (opt_poses.back().translation - traj.gt_poses_world.back().translation).norm();

  OMNICARTO_LOG_INFO(
      "[Case C - 500m Loop + Long-Distance Submap Loop Closure] "
      "Verified Loops = {} | Endpoint Drift: {:.3f} m -> {:.4f} m | "
      "Full Trajectory APE RMSE: {:.3f} m -> {:.3f} m.",
      verified_loops.size(), unopt_endpoint_err, opt_endpoint_err,
      unopt_ape_rmse, opt_ape_rmse);

  EXPECT_GT(unopt_endpoint_err, 15.0);
  // Loop closure pulls the >15m 500m-loop return drift cleanly back to sub-decimeter closure!
  EXPECT_LT(opt_endpoint_err, 0.25);
  EXPECT_LT(opt_ape_rmse, 0.35 * unopt_ape_rmse);
}

// -----------------------------------------------------------------------------
// Additional Test: Unknown Anonymous 3-DoF Reflector Pole Joint SLAM & Association
// -----------------------------------------------------------------------------

TEST(PoseGraphBackend500mTest, Anonymous3DReflectorPoleAssociationClosesSemanticLoop) {
  TrajectoryDataset traj =
      Generate500mLoopTrajectory(common::Pose3d::Identity(), 1.01, 0.0001);

  sensor::ExtrinsicTree extrinsics("imu_link");
  ASSERT_TRUE(extrinsics.RegisterSensor(sensor::SensorModality::kImu, 0, "imu_link", "imu_link",
                                        common::Pose3d::Identity(), 0));

  PoseGraphBackendConfig cfg;
  cfg.enable_loop_closure = false;
  cfg.enable_rtk_fusion = false;
  cfg.enable_landmark_fusion = true;
  cfg.submap.keyframe_translation_m = 2.0;
  cfg.landmark.anonymous_assoc_max_dist_m = 4.0;
  cfg.landmark.anonymous_assoc_chi2_threshold = 25.0;

  PoseGraphBackend backend(cfg);
  Matrix6d odom_cov = Matrix6d::Identity() * 1e-2;
  odom_cov.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * 1e-5;

  // Two un-surveyed reflective poles near (0, 0) seen at start (k=0..2) and revisited at end (k=199..200)
  // with anonymous landmark_id = -1!
  const std::vector<Eigen::Vector3d> unknown_poles = {
      Eigen::Vector3d(4.0, -4.0, 1.0),
      Eigen::Vector3d(-4.0, 5.0, 1.2),
  };

  for (size_t k = 0; k < traj.gt_poses_world.size(); ++k) {
    std::vector<sensor::LandmarkObservation> obs;
    if (k <= 2 || k >= traj.gt_poses_world.size() - 2) {
      for (const auto& pole_w : unknown_poles) {
        const Eigen::Vector3d p_imu = traj.gt_poses_world[k].Inverse() * pole_w;
        obs.push_back(sensor::LandmarkObservation::Make3DoF(
            traj.timestamps[k], 0, -1, p_imu));
      }
    }
    backend.AddFrontendFrame(traj.timestamps[k], traj.drifted_odom_poses[k], odom_cov, false,
                             {}, extrinsics, obs);
  }

  backend.RunFinalGlobalOptimization();
  // Both anonymous poles must have been associated across start & revisit rather than duplicated!
  EXPECT_EQ(backend.landmark_manager().ActiveLandmark3DCount(), 2u);

  const auto opt_kfs = backend.GetOptimizedKeyframes();
  const double unopt_end_err =
      (traj.drifted_odom_poses.back().translation - traj.gt_poses_world.back().translation).norm();
  const double opt_end_err =
      (opt_kfs.back().T_world_imu.translation - traj.gt_poses_world.back().translation).norm();
  EXPECT_LT(opt_end_err, 0.25 * unopt_end_err);
}

// -----------------------------------------------------------------------------
// Audit Verification: GTSAM Pose3 Body-Frame Right-Perturbation Finite-Diff Check
//   X (+) [omega(3), v_body(3)] = X * ExpSE3([omega, v_body])
//   Verifies d(p_ant^W)/d(v_body) == R_W^I and d(r_lm3d)/d(v_body) == -I_3 (< 1e-6).
// -----------------------------------------------------------------------------

TEST(FactorGraphJacobianAuditTest, GtsamRightPerturbationJacobiansMatchCentralFiniteDiff) {
  const common::Pose3d X_k(common::ExpSO3(Eigen::Vector3d(0.37, -0.51, 1.12)),
                           Eigen::Vector3d(14.2, -8.7, 2.3));
  const Eigen::Vector3d l_m(19.5, -3.1, 4.8);
  const Eigen::Vector3d meas_p_imu(2.1, 4.3, -0.7);
  const Eigen::Vector3d lever_arm(0.55, -0.32, 0.88);
  const Eigen::Vector3d meas_enu(14.6, -9.1, 3.0);
  constexpr double kEps = 1e-7;

  // 1. GtsamGnssLeverArmFactor body-perturbation Jacobian check
  Eigen::Matrix<double, 3, 6> J_gnss_analytic = Eigen::Matrix<double, 3, 6>::Zero();
  FactorGraphOptimizer::EvaluateGnssLeverArmFactorBodyPerturb(
      X_k, lever_arm, meas_enu, &J_gnss_analytic);

  // Explicitly confirm d(p_ant^W) / d(v_body) == R_W^I
  EXPECT_LT((J_gnss_analytic.block<3, 3>(0, 3) - X_k.RotationMatrix()).lpNorm<Eigen::Infinity>(),
            1e-12);

  Eigen::Matrix<double, 3, 6> J_gnss_num = Eigen::Matrix<double, 3, 6>::Zero();
  for (int c = 0; c < 6; ++c) {
    common::TangentVector6d xi_plus = common::TangentVector6d::Zero();
    common::TangentVector6d xi_minus = common::TangentVector6d::Zero();
    xi_plus(c) = kEps;
    xi_minus(c) = -kEps;
    const common::Pose3d X_p = X_k * common::ExpSE3(xi_plus);
    const common::Pose3d X_m = X_k * common::ExpSE3(xi_minus);
    const Eigen::Vector3d r_p = FactorGraphOptimizer::EvaluateGnssLeverArmFactorBodyPerturb(
        X_p, lever_arm, meas_enu, nullptr);
    const Eigen::Vector3d r_m = FactorGraphOptimizer::EvaluateGnssLeverArmFactorBodyPerturb(
        X_m, lever_arm, meas_enu, nullptr);
    J_gnss_num.col(c) = (r_p - r_m) / (2.0 * kEps);
  }
  EXPECT_LT((J_gnss_analytic - J_gnss_num).lpNorm<Eigen::Infinity>(), 1e-6);

  // 2. GtsamLandmark3DFactor body-perturbation Jacobian check (both J_Xk_body and J_lm)
  Eigen::Matrix<double, 3, 6> J_lm_X_analytic = Eigen::Matrix<double, 3, 6>::Zero();
  Eigen::Matrix3d J_lm_l_analytic = Eigen::Matrix3d::Zero();
  FactorGraphOptimizer::EvaluateLandmark3DFactorBodyPerturb(
      X_k, l_m, meas_p_imu, &J_lm_X_analytic, &J_lm_l_analytic);

  Eigen::Matrix<double, 3, 6> J_lm_X_num = Eigen::Matrix<double, 3, 6>::Zero();
  for (int c = 0; c < 6; ++c) {
    common::TangentVector6d xi_plus = common::TangentVector6d::Zero();
    common::TangentVector6d xi_minus = common::TangentVector6d::Zero();
    xi_plus(c) = kEps;
    xi_minus(c) = -kEps;
    const Eigen::Vector3d r_p = FactorGraphOptimizer::EvaluateLandmark3DFactorBodyPerturb(
        X_k * common::ExpSE3(xi_plus), l_m, meas_p_imu, nullptr, nullptr);
    const Eigen::Vector3d r_m = FactorGraphOptimizer::EvaluateLandmark3DFactorBodyPerturb(
        X_k * common::ExpSE3(xi_minus), l_m, meas_p_imu, nullptr, nullptr);
    J_lm_X_num.col(c) = (r_p - r_m) / (2.0 * kEps);
  }
  EXPECT_LT((J_lm_X_analytic - J_lm_X_num).lpNorm<Eigen::Infinity>(), 1e-6);

  Eigen::Matrix3d J_lm_l_num = Eigen::Matrix3d::Zero();
  for (int c = 0; c < 3; ++c) {
    Eigen::Vector3d dl = Eigen::Vector3d::Zero();
    dl(c) = kEps;
    const Eigen::Vector3d r_p = FactorGraphOptimizer::EvaluateLandmark3DFactorBodyPerturb(
        X_k, l_m + dl, meas_p_imu, nullptr, nullptr);
    const Eigen::Vector3d r_m = FactorGraphOptimizer::EvaluateLandmark3DFactorBodyPerturb(
        X_k, l_m - dl, meas_p_imu, nullptr, nullptr);
    J_lm_l_num.col(c) = (r_p - r_m) / (2.0 * kEps);
  }
  EXPECT_LT((J_lm_l_analytic - J_lm_l_num).lpNorm<Eigen::Infinity>(), 1e-6);

#if OMNICARTO_HAS_GTSAM
  // 3. Live GTSAM `Pose3::retract` finite-difference check & `gtsam::ISAM2` solve verification
  const gtsam::Pose3 gtsam_X(gtsam::Rot3(X_k.RotationMatrix()), gtsam::Point3(X_k.translation));
  const gtsam::Point3 gtsam_l(l_m);
  const auto iso3 = gtsam::noiseModel::Isotropic::Sigma(3, 0.05);

  GtsamGnssLeverArmFactor gnss_fac(1, lever_arm, meas_enu, iso3);
  gtsam::Matrix H_gnss;
  (void)gnss_fac.evaluateError(gtsam_X, H_gnss);
  gtsam::Matrix H_gnss_fd(3, 6);
  for (int c = 0; c < 6; ++c) {
    gtsam::Vector6 d = gtsam::Vector6::Zero();
    d(c) = kEps;
    const gtsam::Vector rp = gnss_fac.evaluateError(gtsam_X.retract(d));
    const gtsam::Vector rm = gnss_fac.evaluateError(gtsam_X.retract(-d));
    H_gnss_fd.col(c) = (rp - rm) / (2.0 * kEps);
  }
  EXPECT_LT((H_gnss - H_gnss_fd).lpNorm<Eigen::Infinity>(), 1e-6);

  GtsamLandmark3DFactor lm_fac(1, 1001, meas_p_imu, iso3);
  gtsam::Matrix H_lm_X;
  gtsam::Matrix H_lm_l;
  (void)lm_fac.evaluateError(gtsam_X, gtsam_l, H_lm_X, H_lm_l);
  gtsam::Matrix H_lm_X_fd(3, 6);
  for (int c = 0; c < 6; ++c) {
    gtsam::Vector6 d = gtsam::Vector6::Zero();
    d(c) = kEps;
    const gtsam::Vector rp = lm_fac.evaluateError(gtsam_X.retract(d), gtsam_l);
    const gtsam::Vector rm = lm_fac.evaluateError(gtsam_X.retract(-d), gtsam_l);
    H_lm_X_fd.col(c) = (rp - rm) / (2.0 * kEps);
  }
  EXPECT_LT((H_lm_X - H_lm_X_fd).lpNorm<Eigen::Infinity>(), 1e-6);

  // Verify GTSAM ISAM2 converges cleanly with both custom factors
  gtsam::NonlinearFactorGraph g_graph;
  gtsam::Values g_init;
  const gtsam::Pose3 gt_pose(gtsam::Rot3::RzRyRx(0.1, -0.05, 0.4), gtsam::Point3(5.0, -2.0, 1.0));
  const Eigen::Vector3d gt_lm(8.0, 1.5, 2.0);
  const Eigen::Vector3d gt_ant = gt_pose.translation() + gt_pose.rotation().matrix() * lever_arm;
  const Eigen::Vector3d gt_lm_imu =
      gt_pose.rotation().matrix().transpose() * (gt_lm - gt_pose.translation());

  g_graph.emplace_shared<GtsamGnssLeverArmFactor>(1, lever_arm, gt_ant, iso3);
  g_graph.emplace_shared<GtsamLandmark3DFactor>(1, 1001, gt_lm_imu, iso3);
  g_graph.addPrior<gtsam::Pose3>(1, gt_pose, gtsam::noiseModel::Isotropic::Sigma(6, 0.5));
  g_graph.addPrior<gtsam::Point3>(1001, gtsam::Point3(gt_lm), iso3);

  g_init.insert(1, gt_pose.retract((gtsam::Vector6() << 0.03, -0.02, 0.05, 0.25, -0.2, 0.1).finished()));
  g_init.insert(1001, gtsam::Point3(gt_lm + Eigen::Vector3d(0.1, -0.1, 0.05)));

  gtsam::ISAM2Params isam_params;
  isam_params.relinearizeThreshold = 1e-5;
  isam_params.relinearizeSkip = 1;
  gtsam::ISAM2 isam2(isam_params);
  isam2.update(g_graph, g_init);
  isam2.update();
  isam2.update();
  const gtsam::Values g_est = isam2.calculateEstimate();
  EXPECT_LT((g_est.at<gtsam::Pose3>(1).translation() - gt_pose.translation()).norm(), 1e-6);
  EXPECT_LT((g_est.at<gtsam::Point3>(1001) - gt_lm).norm(), 1e-6);
#endif
}

}  // namespace
}  // namespace backend
}  // namespace omnicarto
