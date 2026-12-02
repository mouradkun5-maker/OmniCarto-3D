#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto/io/omap_io.h"
#include "omnicarto/localization/global_relocalizer.h"
#include "omnicarto/localization/prior_map.h"
#include "omnicarto/localization/pure_localization_engine.h"
#include "omnicarto/map_builder.h"

namespace omnicarto {
namespace localization {
namespace {

// -----------------------------------------------------------------------------
// Exact Analytical 3D Warehouse Geometry (Outer Room + Asymmetric Structural Bays)
// -----------------------------------------------------------------------------

struct Aabb3d {
  Eigen::Vector3d min_pt{Eigen::Vector3d::Zero()};
  Eigen::Vector3d max_pt{Eigen::Vector3d::Zero()};
};

struct WarehouseScene {
  // Outer enclosed warehouse bounds: [-24, 24] x [-18, 18] x [-2.0, 4.0]
  Eigen::Vector3d room_min{-24.0, -18.0, -2.0};
  Eigen::Vector3d room_max{24.0, 18.0, 4.0};

  // Permanent asymmetric structural pillars / bays (captured in `.omap` prior map)
  std::vector<Aabb3d> permanent_structures;

  // Newly added static obstacles NOT present during mapping (e.g. new shelves/crates)
  std::vector<Aabb3d> new_static_obstacles;

  static WarehouseScene CreateAsymmetricWarehouse() {
    WarehouseScene s;
    // Quadrant +X/+Y: tall machinery bay (height up to +3.6m)
    s.permanent_structures.push_back(Aabb3d{Eigen::Vector3d(9.0, 6.0, -2.0),
                                            Eigen::Vector3d(15.5, 11.5, 3.6)});
    // Quadrant -X/+Y: L-wing storage wall
    s.permanent_structures.push_back(Aabb3d{Eigen::Vector3d(-17.0, 7.5, -2.0),
                                            Eigen::Vector3d(-8.0, 10.5, 3.2)});
    // Quadrant -X/-Y: compact pillar pair
    s.permanent_structures.push_back(Aabb3d{Eigen::Vector3d(-12.5, -11.0, -2.0),
                                            Eigen::Vector3d(-9.5, -8.0, 3.8)});
    // Quadrant +X/-Y: low mezzanine platform near loading zone
    s.permanent_structures.push_back(Aabb3d{Eigen::Vector3d(12.0, -14.5, -2.0),
                                            Eigen::Vector3d(19.0, -10.0, 1.8)});
    return s;
  }

  // Exact ray-AABB slab intersection (for interior obstacles hit from the outside)
  static bool RaycastSolidBox(const Eigen::Vector3d& orig,
                              const Eigen::Vector3d& dir,
                              const Aabb3d& box,
                              double& out_t) noexcept {
    double tmin = 0.25;
    double tmax = 120.0;
    for (int a = 0; a < 3; ++a) {
      if (std::abs(dir[a]) < 1e-12) {
        if (orig[a] < box.min_pt[a] || orig[a] > box.max_pt[a]) {
          return false;
        }
      } else {
        const double inv_d = 1.0 / dir[a];
        double t1 = (box.min_pt[a] - orig[a]) * inv_d;
        double t2 = (box.max_pt[a] - orig[a]) * inv_d;
        if (t1 > t2) {
          std::swap(t1, t2);
        }
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
        if (tmin > tmax) {
          return false;
        }
      }
    }
    out_t = tmin;
    return true;
  }

  double Raycast(const Eigen::Vector3d& orig_W,
                 const Eigen::Vector3d& dir_W,
                 bool include_new_obstacles = false) const noexcept {
    double best_t = std::numeric_limits<double>::infinity();

    // 1. Raycast outer room interior walls/floor/ceiling
    for (int a = 0; a < 3; ++a) {
      if (std::abs(dir_W[a]) <= 1e-12) {
        continue;
      }
      const double wall = (dir_W[a] > 0.0) ? room_max[a] : room_min[a];
      const double s = (wall - orig_W[a]) / dir_W[a];
      if (s > 0.25 && s < best_t) {
        best_t = s;
      }
    }

    // 2. Raycast permanent asymmetric structures
    for (const auto& box : permanent_structures) {
      double tb = 0.0;
      if (RaycastSolidBox(orig_W, dir_W, box, tb) && tb < best_t) {
        best_t = tb;
      }
    }

    // 3. Optionally raycast newly added static obstacle crates/shelves
    if (include_new_obstacles) {
      for (const auto& box : new_static_obstacles) {
        double tb = 0.0;
        if (RaycastSolidBox(orig_W, dir_W, box, tb) && tb < best_t) {
          best_t = tb;
        }
      }
    }

    return best_t;
  }

  std::vector<Eigen::Vector3d> SimulateScanInImu(const common::Pose3d& T_W_I,
                                                 size_t num_rays,
                                                 bool include_new_obstacles,
                                                 uint64_t seed_offset = 0,
                                                 double range_noise_std = 0.005) const {
    std::mt19937_64 rng(10007ULL + seed_offset);
    std::normal_distribution<double> noise(0.0, range_noise_std);
    std::vector<Eigen::Vector3d> pts;
    pts.reserve(num_rays);

    for (size_t i = 0; i < num_rays; ++i) {
      const double z = 0.85 - 1.70 * ((static_cast<double>(i) + 0.5) / static_cast<double>(num_rays));
      const double r_xy = std::sqrt(std::max(0.0, 1.0 - z * z));
      const double az = 2.399963229728653 * static_cast<double>(i + seed_offset * 19);
      const Eigen::Vector3d d_I(r_xy * std::cos(az), r_xy * std::sin(az), z);
      const double dist = Raycast(T_W_I.translation, T_W_I.RotateVector(d_I), include_new_obstacles);
      if (std::isfinite(dist) && dist > 0.4 && dist < 70.0) {
        const double noisy_dist = std::max(0.35, dist + noise(rng));
        pts.push_back(noisy_dist * d_I);
      }
    }
    return pts;
  }
};

// Builds a complete `.omap` prior map of the warehouse (including GeoAnchor, Landmarks, Submaps,
// Keyframes, and ScanContext3D descriptors), optionally injecting +30% extra static obstacle
// interference points directly into the `.omap` submaps!
io::OmapData BuildWarehouseOmap(const WarehouseScene& scene, double map_clutter_ratio = 0.0) {
  io::OmapData omap;
  omap.header.format_version = io::kOmapFormatVersion;
  omap.header.platform_type = config::PlatformType::kUgv;
  omap.header.map_frame_id = "map";
  omap.header.has_geo_anchor = true;
  omap.header.geo_anchor_lla_deg_m = Eigen::Vector3d(31.2304000, 121.4737000, 12.000);
  omap.header.T_enu_local = common::Pose3d::Identity();
  omap.header.map_in_enu_frame = true;

  // Sample trajectory waypoints covering the warehouse so submaps & keyframes populate `.omap`
  const std::vector<Eigen::Vector3d> wp = {
      {0.0, 0.0, 0.0},   {5.0, 0.0, 0.0},   {6.5, -3.5, 0.0},
      {4.0, -6.5, 0.0},  {-2.0, -5.0, 0.0}, {-5.0, 1.5, 0.0},
      {1.5, 3.5, 0.0},   {8.0, -2.0, 0.0},
  };

  backend::ScanContext3D sc(omap.descriptor_index.sc_config);
  std::mt19937_64 clutter_rng(99887766ULL);
  // Clutter boxes placed away fromwalls (floating/stacked crates inside warehouse bays)
  std::uniform_real_distribution<double> cx_dist(-20.0, 20.0);
  std::uniform_real_distribution<double> cy_dist(-14.0, 14.0);
  std::uniform_real_distribution<double> cz_dist(-0.8, 2.8);

  uint64_t kf_id = 0;
  for (size_t s = 0; s < wp.size(); ++s) {
    const double yaw = 0.4 * static_cast<double>(s);
    const common::Pose3d T_W_submap(common::ExpSO3(Eigen::Vector3d(0.0, 0.0, yaw)), wp[s]);

    backend::Keyframe kf;
    kf.id = kf_id;
    kf.submap_id = s;
    kf.timestamp_ns = static_cast<common::Timestamp>((s + 1) * 500'000'000LL);
    kf.T_odom_imu = T_W_submap;
    kf.T_world_imu = T_W_submap;
    omap.pose_graph.keyframes.push_back(kf);

    backend::Submap sm;
    sm.id = s;
    sm.anchor_keyframe_id = kf_id++;
    sm.state = backend::SubmapState::kFinished;
    sm.T_world_submap = T_W_submap;
    sm.T_odom_submap = T_W_submap;
    sm.keyframe_ids = {sm.anchor_keyframe_id};

    // Dense clean scan from submap origin (noiseless reference surfaces)
    std::vector<Eigen::Vector3d> local_pts =
        scene.SimulateScanInImu(T_W_submap, 6000, false, s * 13, 0.0);
    local_pts = backend::VoxelDownsampleCloud(local_pts, 0.15);

    // Inject +30% newly added static obstacle interference points into the map if requested!
    if (map_clutter_ratio > 0.0) {
      const size_t n_clutter =
          static_cast<size_t>(std::llround(static_cast<double>(local_pts.size()) * map_clutter_ratio));
      const common::Pose3d T_sub_W = T_W_submap.Inverse();
      size_t added = 0;
      while (added < n_clutter) {
        // Place dense small crate clusters in interior space (z in [0.4, 2.6], away from robot path)
        const Eigen::Vector3d crate_center(cx_dist(clutter_rng), cy_dist(clutter_rng),
                                           std::uniform_real_distribution<double>(0.8, 2.5)(clutter_rng));
        // Keep crates >= 1.2m away from room boundaries so walls remain physical walls
        if (std::abs(crate_center.x()) > 21.5 || std::abs(crate_center.y()) > 15.5) {
          continue;
        }
        for (int b = 0; b < 8 && added < n_clutter; ++b) {
          const Eigen::Vector3d offset(
              std::uniform_real_distribution<double>(-0.35, 0.35)(clutter_rng),
              std::uniform_real_distribution<double>(-0.35, 0.35)(clutter_rng),
              std::uniform_real_distribution<double>(-0.25, 0.25)(clutter_rng));
          local_pts.push_back(T_sub_W * (crate_center + offset));
          ++added;
        }
      }
    }

    sm.local_cloud = std::make_shared<std::vector<Eigen::Vector3d>>(std::move(local_pts));
    const auto desc = sc.Extract(*sm.local_cloud);
    if (const auto typed = std::dynamic_pointer_cast<const backend::ScanContext3DData>(desc)) {
      omap.descriptor_index.entries.push_back(io::OmapDescriptorEntry{sm.id, *typed});
      sm.descriptor = desc;
    }
    omap.submaps.push_back(std::move(sm));
  }

  // Register 1 Known 6-DoF AprilTag & 4 Known 3-DoF Reflective Poles in LandmarkDatabase
  backend::ExportedLandmark6D tag0;
  tag0.landmark_id = 10;
  tag0.is_known_survey = true;
  tag0.source = sensor::LandmarkSource::kCameraTag;
  tag0.T_world_landmark = common::Pose3d(
      common::ExpSO3(Eigen::Vector3d(0.0, 0.0, -0.5)), Eigen::Vector3d(10.0, -3.0, 1.2));
  omap.landmark_database.landmarks_6d.push_back(tag0);

  const std::vector<Eigen::Vector3d> pole_coords = {
      {11.0, 2.0, 1.0},
      {3.5, 5.8, 1.2},
      {-2.5, -7.2, 0.8},
      {13.2, -6.4, 1.5},
  };
  for (size_t i = 0; i < pole_coords.size(); ++i) {
    backend::ExportedLandmark3D pole;
    pole.landmark_id = static_cast<int32_t>(100 + i);
    pole.is_known_survey = true;
    pole.source = sensor::LandmarkSource::kLidarReflector;
    pole.p_world_landmark = pole_coords[i];
    omap.landmark_database.landmarks_3d.push_back(pole);
  }

  return omap;
}

config::SystemConfig BuildTestSystemConfig() {
  config::SystemConfig cfg;
  cfg.platform.type = config::PlatformType::kUgv;
  cfg.platform.base_frame_id = "imu_link";
  cfg.platform.enable_wheel_odometry = true;

  cfg.sensors.imu.sensor_id = 0;
  cfg.sensors.imu.frame_id = "imu_link";
  cfg.sensors.imu.rate_hz = 200.0;
  cfg.sensors.imu.gravity_norm_mps2 = 9.81;

  config::LidarSensorConfig lidar;
  lidar.sensor_id = 0;
  lidar.name = "main_lidar";
  lidar.scan_rate_hz = 20.0;
  lidar.min_range_m = 0.3;
  lidar.max_range_m = 75.0;
  lidar.range_noise_std_m = 0.01;
  lidar.angle_noise_std_rad = 0.001;
  lidar.extrinsic.parent_frame = "imu_link";
  lidar.extrinsic.child_frame = "lidar_link";
  lidar.extrinsic.rotation = Eigen::Quaterniond::Identity();
  lidar.extrinsic.translation = Eigen::Vector3d::Zero();
  cfg.sensors.lidars.push_back(lidar);

  cfg.sensors.wheel_odom.enabled = true;
  cfg.sensors.wheel_odom.sensor_id = 0;
  cfg.sensors.wheel_odom.extrinsic.parent_frame = "imu_link";
  cfg.sensors.wheel_odom.extrinsic.child_frame = "wheel_link";

  cfg.sensors.gnss.enabled = true;
  cfg.sensors.gnss.sensor_id = 0;
  cfg.sensors.gnss.frame_id = "gnss_ant";
  cfg.sensors.gnss.parent_frame = "imu_link";
  cfg.sensors.gnss.lever_arm_in_imu = Eigen::Vector3d(0.40, -0.20, 0.80);

  cfg.algorithm.mode = config::SlamMode::kPureLocalization;
  cfg.algorithm.frontend.slice_period_sec = 0.05;
  cfg.algorithm.frontend.latency_guard_sec = 0.0;
  cfg.algorithm.frontend.degeneracy_eigenvalue_threshold = 40.0;
  cfg.algorithm.localization.correction_rate_hz = 5.0;
  cfg.algorithm.localization.fixed_lag_window_size = 10;
  cfg.algorithm.localization.scan_to_map_truncation_dist_m = 0.30;
  cfg.algorithm.localization.max_translation_correction_speed_mps = 0.35;
  cfg.algorithm.localization.max_rotation_correction_speed_radps = 0.25;
  cfg.algorithm.localization.correction_smoothing_alpha = 0.40;
  cfg.algorithm.localization.tracking_min_inlier_ratio = 0.35;
  cfg.algorithm.localization.reloc_significance_ratio = 1.20;
  return cfg;
}

// -----------------------------------------------------------------------------
// Test 1: All 4 Stages of GlobalRelocalizer Cascade
// -----------------------------------------------------------------------------

TEST(GlobalRelocalizerTest, AllFourCascadeStagesConvergeAccurately) {
  const WarehouseScene scene = WarehouseScene::CreateAsymmetricWarehouse();
  const io::OmapData omap = BuildWarehouseOmap(scene, 0.0);
  auto prior_map = std::make_shared<const PriorMap>(omap);

  const config::SystemConfig sys_cfg = BuildTestSystemConfig();
  sensor::ExtrinsicTree extrinsics;
  ASSERT_TRUE(sys_cfg.PopulateExtrinsicTree(extrinsics));

  GlobalRelocalizer reloc(prior_map, GlobalRelocalizerConfig::FromSystemConfig(sys_cfg));

  // True unknown robot pose far from origin with arbitrary yaw (+132 deg)
  const common::Pose3d T_true(common::ExpSO3(Eigen::Vector3d(0.0, 0.0, 2.3038346)),
                              Eigen::Vector3d(6.20, -3.10, 0.15));
  const auto scan_imu = scene.SimulateScanInImu(T_true, 1600, false, 42, 0.004);

  // Stage 1: Single-antenna RTK Fix + Lever-Arm + 360-deg Yaw Grid Search
  {
    backend::Wgs84Converter conv(omap.header.geo_anchor_lla_deg_m);
    const Eigen::Vector3d ant_enu =
        T_true.translation + T_true.RotateVector(sys_cfg.sensors.gnss.lever_arm_in_imu);
    sensor::GnssData gnss;
    gnss.status = sensor::GnssStatus::kRtkFix;
    gnss.hdop = 0.9;
    gnss.num_satellites = 16;
    gnss.lla = conv.EnuToLla(ant_enu);

    const auto r1 = reloc.TryRtkRelocalize(gnss, scan_imu, extrinsics);
    ASSERT_TRUE(r1.success);
    EXPECT_EQ(r1.stage, RelocStage::kRtkGeoAnchor);
    EXPECT_LT((r1.T_map_imu.translation - T_true.translation).norm(), 0.025);
    EXPECT_LT(common::LogSO3(T_true.rotation.conjugate() * r1.T_map_imu.rotation).norm(), 0.01);
  }

  // Stage 2a: Single 6-DoF Fiducial Tag Analytical Relocalization
  {
    const auto& lm6 = omap.landmark_database.landmarks_6d.front();
    const common::Pose3d T_imu_tag = T_true.Inverse() * lm6.T_world_landmark;
    const std::vector<sensor::LandmarkObservation> obs = {
        sensor::LandmarkObservation::Make6DoF(100, 0, lm6.landmark_id, T_imu_tag)};

    const auto r2a = reloc.TryLandmarkRelocalize(obs, scan_imu, extrinsics);
    ASSERT_TRUE(r2a.success);
    EXPECT_EQ(r2a.stage, RelocStage::kPriorLandmark);
    EXPECT_LT((r2a.T_map_imu.translation - T_true.translation).norm(), 0.025);
  }

  // Stage 2b: >= 3 3-DoF Reflective Poles SVD Relocalization (Anonymous ID = -1!)
  {
    std::vector<sensor::LandmarkObservation> anon_poles;
    for (size_t i = 0; i < 3; ++i) {
      const Eigen::Vector3d p_imu =
          T_true.Inverse() * omap.landmark_database.landmarks_3d[i].p_world_landmark;
      anon_poles.push_back(sensor::LandmarkObservation::Make3DoF(100, 0, -1, p_imu));
    }
    const auto r2b = reloc.TryLandmarkRelocalize(anon_poles, scan_imu, extrinsics);
    ASSERT_TRUE(r2b.success);
    EXPECT_EQ(r2b.stage, RelocStage::kPriorLandmark);
    EXPECT_LT((r2b.T_map_imu.translation - T_true.translation).norm(), 0.025);
  }

  // Stage 3: Pure Point-Cloud Global Descriptor Top-K + Best/Second-Best Significance Check
  {
    const auto r3 = reloc.TryDescriptorRelocalize(scan_imu);
    ASSERT_TRUE(r3.success);
    EXPECT_EQ(r3.stage, RelocStage::kGlobalDescriptor);
    EXPECT_GE(r3.significance_ratio, reloc.config().min_significance_ratio);
    EXPECT_LT((r3.T_map_imu.translation - T_true.translation).norm(), 0.025);
  }

  // Stage 4: External Manual Initial Pose Hint (+0.85m XY offset, -16 deg yaw error)
  {
    const common::Pose3d coarse_hint(
        T_true.rotation * common::ExpSO3(Eigen::Vector3d(0.0, 0.0, -0.28)),
        T_true.translation + Eigen::Vector3d(0.65, -0.55, 0.10));
    const auto r4 = reloc.TryManualPoseRelocalize(coarse_hint, scan_imu);
    ASSERT_TRUE(r4.success);
    EXPECT_EQ(r4.stage, RelocStage::kManualInitialPose);
    EXPECT_LT((r4.T_map_imu.translation - T_true.translation).norm(), 0.025);
  }
}

// -----------------------------------------------------------------------------
// Test 2: Cold-Start Unknown Position + 30% Added Static Obstacle Clutter
//         + Dual-Rate Tracking (< 5 cm Error) & Jump-Free T_map_odom
// -----------------------------------------------------------------------------

TEST(PureLocalizationEngineTest, ColdStartUnknownPoseWith30PercentClutterAndSmoothTracking) {
  WarehouseScene scene = WarehouseScene::CreateAsymmetricWarehouse();

  // Add new static obstacles in the live environment as well (new warehouse shelves/pallets)
  scene.new_static_obstacles.push_back(
      Aabb3d{Eigen::Vector3d(1.5, -9.5, -2.0), Eigen::Vector3d(4.0, -7.5, 1.8)});
  scene.new_static_obstacles.push_back(
      Aabb3d{Eigen::Vector3d(9.5, -0.5, -2.0), Eigen::Vector3d(11.8, 2.0, 2.2)});

  // Build `.omap` with +30% artificially added static obstacle interference points in the map,
  // save to `.omap` on disk, and load back into `PureLocalizationEngine`!
  const io::OmapData cluttered_omap = BuildWarehouseOmap(scene, 0.30);
  const std::string omap_path = "/tmp/omnicarto_cluttered_warehouse.omap";
  std::string err;
  ASSERT_TRUE(io::SaveOmap(omap_path, cluttered_omap, io::DefaultCompressionType(), &err)) << err;

  const config::SystemConfig sys_cfg = BuildTestSystemConfig();
  PureLocalizationEngine engine(sys_cfg, PureLocalizationConfig::FromSystemConfig(sys_cfg));
  ASSERT_TRUE(engine.LoadPriorMapFromFile(omap_path, &err)) << err;
  std::filesystem::remove(omap_path);

  EXPECT_EQ(engine.GetHealth().state, LocalizationState::kUninitialized);

  // Cold-start robot at an UNKNOWN global pose: p(0) = [6.2, -3.2, 0.0], yaw(0) = +125 deg!
  // Robot moves at constant forward body velocity v_body = [1.0, 0, 0] m/s and yaw rate
  // omega_z = 0.10 rad/s for 3.0 seconds (60 LiDAR frames @ 20 Hz, 600 IMU samples @ 200 Hz).
  const Eigen::Vector3d p0_map(6.20, -3.20, 0.0);
  const double yaw0 = 2.181661565;  // 125.0 deg
  const double v_fwd = 1.0;
  const double omega_z = 0.10;

  auto ground_truth_pose = [&](double t) -> common::Pose3d {
    const double yaw_t = yaw0 + omega_z * t;
    // Exact circular arc integration of dx = v * cos(yaw(t)), dy = v * sin(yaw(t))
    const double px = p0_map.x() + (v_fwd / omega_z) * (std::sin(yaw_t) - std::sin(yaw0));
    const double py = p0_map.y() - (v_fwd / omega_z) * (std::cos(yaw_t) - std::cos(yaw0));
    return common::Pose3d(common::ExpSO3(Eigen::Vector3d(0.0, 0.0, yaw_t)),
                          Eigen::Vector3d(px, py, p0_map.z()));
  };

  constexpr int kNumSlices = 60;
  constexpr double kDtSlice = 0.05;
  constexpr double kDtImu = 0.005;

  // Feed initial static/t=0 IMU sample
  {
    sensor::ImuData imu0;
    imu0.timestamp_ns = 0;
    imu0.angular_velocity = Eigen::Vector3d(0.0, 0.0, omega_z);
    // Specific force in body frame during coordinated flat turn: a_body = omega x v_body + g_body
    imu0.linear_acceleration = Eigen::Vector3d(0.0, omega_z * v_fwd, 9.81);
    engine.AddImu(imu0);
  }

  bool has_relocalized = false;
  common::Pose3d prev_T_map_odom;
  double max_map_odom_body_step_m = 0.0;
  std::vector<double> tracking_pos_errors_m;

  for (int slice = 0; slice < kNumSlices; ++slice) {
    const double t_start = slice * kDtSlice;
    const double t_end = (slice + 1) * kDtSlice;

    // 1. Feed 200 Hz IMU samples over (t_start, t_end]
    for (int im = 1; im <= 10; ++im) {
      const double t_imu = t_start + im * kDtImu;
      sensor::ImuData imu;
      imu.timestamp_ns = common::SecondsToTimestamp(t_imu);
      imu.angular_velocity = Eigen::Vector3d(0.0, 0.0, omega_z);
      imu.linear_acceleration = Eigen::Vector3d(0.0, omega_z * v_fwd, 9.81);
      engine.AddImu(imu);
    }

    // 2. Feed wheel odometry velocity in body frame
    sensor::WheelOdomData wodom;
    wodom.timestamp_ns = common::SecondsToTimestamp(t_end);
    wodom.linear_velocity = Eigen::Vector3d(v_fwd, 0.0, 0.0);
    wodom.angular_velocity = Eigen::Vector3d(0.0, 0.0, omega_z);
    engine.AddWheelOdom(wodom);

    // 3. Simulate continuous-time LiDAR packet (including hits on new static obstacles!)
    sensor::PointCloudPacket pkt;
    pkt.sensor_id = 0;
    pkt.timestamp_ns = common::SecondsToTimestamp(t_end);
    constexpr size_t kPtsPerSlice = 900;
    pkt.Reserve(kPtsPerSlice);

    for (size_t i = 0; i < kPtsPerSlice; ++i) {
      const double frac = (static_cast<double>(i) + 0.5) / static_cast<double>(kPtsPerSlice);
      const double t_pt = t_start + frac * kDtSlice;
      const common::Pose3d T_W_I = ground_truth_pose(t_pt);

      const double z = 0.85 - 1.70 * frac;
      const double r_xy = std::sqrt(std::max(0.0, 1.0 - z * z));
      const double az = 2.399963229728653 * static_cast<double>(i + slice * 31);
      const Eigen::Vector3d d_I(r_xy * std::cos(az), r_xy * std::sin(az), z);
      const double dist = scene.Raycast(T_W_I.translation, T_W_I.RotateVector(d_I), true);
      if (!std::isfinite(dist) || dist < 0.4 || dist > 70.0) {
        continue;
      }
      const Eigen::Vector3d p_L = dist * d_I;
      sensor::UnifiedPoint up;
      up.x = static_cast<float>(p_L.x());
      up.y = static_cast<float>(p_L.y());
      up.z = static_cast<float>(p_L.z());
      up.intensity = 100.0f;
      up.timestamp_ns = common::SecondsToTimestamp(t_pt);
      up.sensor_id = 0;
      up.flags = sensor::kPointFlagValid;
      pkt.points.push_back(up);
    }

    std::vector<LocalizationOutputFrame> out_frames;
    engine.AddLidarPacket(pkt, &out_frames);

    // Allow deterministic sync on background worker so async corrections happen at reproducible
    // slice boundaries regardless of CI CPU load
    engine.FlushCorrectionAndWait();

    const auto latest = engine.GetLatestOutputFrame();
    if (!latest.has_value()) {
      continue;
    }

    const LocalizationState lstate = latest->localization_health.state;
    if (lstate == LocalizationState::kTracking || lstate == LocalizationState::kDegraded) {
      if (has_relocalized) {
        // Measure consecutive-frame body-pivoted drift-correction step induced by T_map_odom!
        const Eigen::Vector3d p_prev_corr = prev_T_map_odom * latest->T_odom_base.translation;
        const Eigen::Vector3d p_curr_corr = latest->T_map_odom * latest->T_odom_base.translation;
        const double corr_step_m = (p_curr_corr - p_prev_corr).norm();
        max_map_odom_body_step_m = std::max(max_map_odom_body_step_m, corr_step_m);

        if (slice >= 10) {
          const double t_frame = common::TimestampToSeconds(latest->timestamp_ns);
          const common::Pose3d gt = ground_truth_pose(t_frame);
          const double pos_err = (latest->T_map_base.translation - gt.translation).norm();
          tracking_pos_errors_m.push_back(pos_err);
        }
      }
      has_relocalized = true;
      prev_T_map_odom = latest->T_map_odom;
    }
  }

  ASSERT_TRUE(has_relocalized) << "Cold-start global relocalization failed to converge.";
  ASSERT_GE(tracking_pos_errors_m.size(), 30u);

  double sum_sq = 0.0;
  for (const double e : tracking_pos_errors_m) {
    sum_sq += e * e;
  }
  const double tracking_rmse_m =
      std::sqrt(sum_sq / static_cast<double>(tracking_pos_errors_m.size()));
  const double final_pos_err_m = tracking_pos_errors_m.back();

  // Max allowed single-step correction is max_speed (0.35 m/s) * dt (0.05 s) = 0.0175 m
  const double max_allowed_step_m =
      sys_cfg.algorithm.localization.max_translation_correction_speed_mps * kDtSlice + 1e-4;

  std::cout << "[PureLocalization Clutter Benchmark]\n"
            << "  Relocalized Stage      : "
            << static_cast<int>(engine.GetHealth().last_reloc_stage)
            << " (3 = Pure ScanContext3D)\n"
            << "  Tracking Position RMSE : " << tracking_rmse_m << " m (< 0.05 m required)\n"
            << "  Final Position Error   : " << final_pos_err_m << " m (< 0.05 m required)\n"
            << "  Max T_map_odom Step    : " << max_map_odom_body_step_m
            << " m (limit: " << max_allowed_step_m << " m)\n";

  EXPECT_EQ(engine.GetHealth().state, LocalizationState::kTracking);
  EXPECT_EQ(engine.GetHealth().last_reloc_stage, RelocStage::kGlobalDescriptor);
  EXPECT_LT(tracking_rmse_m, 0.05);
  EXPECT_LT(final_pos_err_m, 0.05);
  EXPECT_LE(max_map_odom_body_step_m, max_allowed_step_m);
}

// -----------------------------------------------------------------------------
// Test 3: Rate-Limited T_map_odom Step Helper & MapBuilder Lifecycle + Auto-Recovery
// -----------------------------------------------------------------------------

TEST(MapBuilderLifecycleTest, ModeTransitionsCallbacksAndLostAutoRecovery) {
  // 1. Direct verification of rate-limited body-pivoted T_map_odom filter against large jumps
  {
    const common::Pose3d curr_T_map_odom = common::Pose3d::Identity();
    const common::Pose3d target_T_map_odom(
        common::ExpSO3(Eigen::Vector3d(0.0, 0.0, 0.30)), Eigen::Vector3d(1.50, -0.80, 0.20));
    const common::Pose3d T_odom_base(
        Eigen::Quaterniond::Identity(), Eigen::Vector3d(50.0, -25.0, 0.0));  // Far from origin!

    const common::Pose3d stepped = PureLocalizationEngine::StepRateLimitedMapToOdom(
        curr_T_map_odom, target_T_map_odom, T_odom_base,
        0.05,  // dt = 50 ms
        0.50,  // alpha
        0.20,  // max 0.20 m/s => max 0.01 m step at robot!
        0.10   // max 0.10 rad/s => max 0.005 rad step at robot!
    );

    const common::Pose3d p_before = curr_T_map_odom * T_odom_base;
    const common::Pose3d p_after = stepped * T_odom_base;
    EXPECT_LE((p_after.translation - p_before.translation).norm(), 0.01 + 1e-9);
    EXPECT_LE(common::LogSO3(p_before.rotation.conjugate() * p_after.rotation).norm(),
              0.005 + 1e-9);
  }

  // 2. End-to-end MapBuilder IDLE -> MAPPING -> SaveMap -> PURE_LOCALIZATION -> LOST Recovery -> IDLE
  const WarehouseScene scene = WarehouseScene::CreateAsymmetricWarehouse();
  config::SystemConfig cfg = BuildTestSystemConfig();
  cfg.algorithm.backend.submap_keyframe_count = 3;
  cfg.algorithm.backend.keyframe_translation_m = 0.20;

  MapBuilder builder(cfg);
  EXPECT_EQ(builder.GetOperatingMode(), OperatingMode::kIdle);

  std::vector<std::pair<OperatingMode, OperatingMode>> transitions;
  size_t pose_callbacks = 0;
  builder.SetModeChangeCallback([&](OperatingMode prev, OperatingMode next) {
    transitions.emplace_back(prev, next);
  });
  builder.SetStateUpdateCallback([&](const SystemStateSnapshot& /*snap*/) {
    ++pose_callbacks;
  });

  // Transition IDLE -> MAPPING
  ASSERT_TRUE(builder.StartMapping());
  EXPECT_EQ(builder.GetOperatingMode(), OperatingMode::kMapping);

  for (int i = 0; i <= 80; ++i) {
    sensor::ImuData imu;
    imu.timestamp_ns = static_cast<common::Timestamp>(i) * 5'000'000LL;
    imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.81);
    builder.AddImu(imu);
  }

  for (int s = 0; s < 8; ++s) {
    const double t0 = s * 0.05;
    const double t1 = (s + 1) * 0.05;
    sensor::WheelOdomData wodom;
    wodom.timestamp_ns = common::SecondsToTimestamp(t1);
    wodom.linear_velocity = Eigen::Vector3d(1.5, 0.0, 0.0);
    builder.AddWheelOdom(wodom);

    sensor::PointCloudPacket pkt;
    pkt.sensor_id = 0;
    pkt.timestamp_ns = common::SecondsToTimestamp(t1);
    const auto pts = scene.SimulateScanInImu(
        common::Pose3d(Eigen::Quaterniond::Identity(), Eigen::Vector3d(1.5 * t1, 0.0, 0.0)),
        800, false, static_cast<uint64_t>(s), 0.002);
    for (size_t i = 0; i < pts.size(); ++i) {
      sensor::UnifiedPoint up;
      up.x = static_cast<float>(pts[i].x());
      up.y = static_cast<float>(pts[i].y());
      up.z = static_cast<float>(pts[i].z());
      up.timestamp_ns = common::SecondsToTimestamp(
          t0 + (static_cast<double>(i) / static_cast<double>(pts.size())) * 0.05);
      up.sensor_id = 0;
      pkt.points.push_back(up);
    }
    builder.AddLidarPacket(pkt);
  }

  const std::string saved_omap_path = "/tmp/omnicarto_map_builder_lifecycle.omap";
  std::string err;
  ASSERT_TRUE(builder.SaveMap(saved_omap_path, true, io::DefaultCompressionType(), &err)) << err;
  EXPECT_GT(pose_callbacks, 4u);

  // Transition MAPPING -> PURE_LOCALIZATION using the rich warehouse map
  const io::OmapData full_map = BuildWarehouseOmap(scene, 0.0);
  ASSERT_TRUE(builder.StartPureLocalization(full_map, &err)) << err;
  EXPECT_EQ(builder.GetOperatingMode(), OperatingMode::kPureLocalization);

  // Feed static scans at [5.0, 0.0, 0.0] -> relocalizes into TRACKING
  for (int i = 0; i <= 40; ++i) {
    sensor::ImuData imu;
    imu.timestamp_ns = static_cast<common::Timestamp>(i) * 5'000'000LL;
    imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.81);
    builder.AddImu(imu);
  }
  const common::Pose3d loc_gt(Eigen::Quaterniond::Identity(), Eigen::Vector3d(5.0, 0.0, 0.0));
  for (int s = 0; s < 3; ++s) {
    sensor::PointCloudPacket pkt;
    pkt.sensor_id = 0;
    pkt.timestamp_ns = common::SecondsToTimestamp((s + 1) * 0.05);
    const auto pts = scene.SimulateScanInImu(loc_gt, 900, false, 100 + s, 0.002);
    for (size_t i = 0; i < pts.size(); ++i) {
      sensor::UnifiedPoint up;
      up.x = static_cast<float>(pts[i].x());
      up.y = static_cast<float>(pts[i].y());
      up.z = static_cast<float>(pts[i].z());
      up.timestamp_ns = common::SecondsToTimestamp(
          s * 0.05 + (static_cast<double>(i + 0.5) / static_cast<double>(pts.size())) * 0.05);
      pkt.points.push_back(up);
    }
    builder.AddLidarPacket(pkt);
    builder.Flush();
  }

  ASSERT_TRUE(builder.GetLatestState().has_value());
  EXPECT_EQ(builder.GetLatestState()->localization_health.state, LocalizationState::kTracking);
  const uint64_t reloc_count_before =
      builder.GetLatestState()->localization_health.relocalization_count;

  // Simulate kidnapping / LOST trigger and verify automatic recovery back to TRACKING!
  builder.TriggerRelocalization();
  {
    sensor::PointCloudPacket pkt;
    pkt.sensor_id = 0;
    pkt.timestamp_ns = common::SecondsToTimestamp(0.20);
    const auto pts = scene.SimulateScanInImu(loc_gt, 900, false, 200, 0.002);
    for (size_t i = 0; i < pts.size(); ++i) {
      sensor::UnifiedPoint up;
      up.x = static_cast<float>(pts[i].x());
      up.y = static_cast<float>(pts[i].y());
      up.z = static_cast<float>(pts[i].z());
      up.timestamp_ns = common::SecondsToTimestamp(
          0.15 + (static_cast<double>(i + 0.5) / static_cast<double>(pts.size())) * 0.05);
      pkt.points.push_back(up);
    }
    builder.AddLidarPacket(pkt);
    builder.Flush();

    // One more tick so output snapshot reflects recovered state
    pkt.timestamp_ns = common::SecondsToTimestamp(0.25);
    for (size_t i = 0; i < pkt.points.size(); ++i) {
      pkt.points[i].timestamp_ns = common::SecondsToTimestamp(
          0.20 + (static_cast<double>(i + 0.5) / static_cast<double>(pkt.points.size())) * 0.05);
    }
    builder.AddLidarPacket(pkt);
  }

  ASSERT_TRUE(builder.GetLatestState().has_value());
  EXPECT_EQ(builder.GetLatestState()->localization_health.state, LocalizationState::kTracking);
  EXPECT_GT(builder.GetLatestState()->localization_health.relocalization_count, reloc_count_before);

  // Transition PURE_LOCALIZATION -> IDLE
  builder.StopToIdle();
  EXPECT_EQ(builder.GetOperatingMode(), OperatingMode::kIdle);
  ASSERT_EQ(transitions.size(), 3u);
  std::filesystem::remove(saved_omap_path);
}

}  // namespace
}  // namespace localization
}  // namespace omnicarto
