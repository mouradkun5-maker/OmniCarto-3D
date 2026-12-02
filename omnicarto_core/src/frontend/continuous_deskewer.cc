#include "omnicarto/frontend/continuous_deskewer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>

#if OMNICARTO_HAS_TBB
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#endif

#include "omnicarto/common/logger.h"

namespace omnicarto {
namespace frontend {

namespace {

constexpr size_t kFastSensorTableSize = 64;
constexpr double kMinRayRangeSq = 1e-12;

struct alignas(16) PrecomputedSensorCalib {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool valid{false};
  uint16_t sensor_id{0};
  Eigen::Matrix3d R_imu_lidar{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_imu_lidar{Eigen::Vector3d::Zero()};
  double sigma_r_sq{4e-4};
  double sigma_theta_sq{1e-6};
};

}  // namespace

ContinuousDeskewer::ContinuousDeskewer(const DeskewerConfig& config)
    : config_(config),
      boundary_tolerance_ns_(std::max<common::Timestamp>(
          0LL, common::SecondsToTimestamp(config.boundary_tolerance_sec))) {}

ContinuousDeskewer::ContinuousDeskewer(const config::SystemConfig& system_config)
    : ContinuousDeskewer(DeskewerConfig{}) {
  for (const auto& lidar : system_config.sensors.lidars) {
    LidarNoiseParams params;
    params.sensor_id = static_cast<uint16_t>(lidar.sensor_id);
    params.range_noise_std_m = lidar.range_noise_std_m;
    params.angle_noise_std_rad = lidar.angle_noise_std_rad;
    SetLidarNoiseParams(params);
  }
}

bool ContinuousDeskewer::SetLidarNoiseParams(const LidarNoiseParams& params) {
  if (!std::isfinite(params.range_noise_std_m) || params.range_noise_std_m <= 0.0 ||
      !std::isfinite(params.angle_noise_std_rad) || params.angle_noise_std_rad <= 0.0) {
    OMNICARTO_LOG_ERROR(
        "[ContinuousDeskewer] Invalid noise std (sigma_r={}, sigma_theta={}) for LiDAR {}.",
        params.range_noise_std_m, params.angle_noise_std_rad, params.sensor_id);
    return false;
  }

  std::unique_lock<std::shared_mutex> lock(mutex_);
  lidar_noise_map_[params.sensor_id] = params;
  return true;
}

Eigen::Matrix3d ContinuousDeskewer::ComputeSensorFrameCovariance(
    const Eigen::Vector3d& p_sensor,
    double sigma_range_m,
    double sigma_angle_rad) noexcept {
  const double sigma_r_sq = sigma_range_m * sigma_range_m;
  const double r_sq = p_sensor.squaredNorm();
  if (r_sq <= kMinRayRangeSq) {
    return Eigen::Matrix3d::Identity() * sigma_r_sq;
  }

  const double inv_r = 1.0 / std::sqrt(r_sq);
  const Eigen::Vector3d ray_dir = p_sensor * inv_r;
  const double sigma_tan_sq = r_sq * (sigma_angle_rad * sigma_angle_rad);

  return sigma_tan_sq * Eigen::Matrix3d::Identity() +
         (sigma_r_sq - sigma_tan_sq) * (ray_dir * ray_dir.transpose());
}

common::Pose3d ContinuousDeskewer::InterpolateImuPoseAt(
    const ImuPoseSequence& imu_poses,
    common::Timestamp t_query) noexcept {
  if (imu_poses.empty()) {
    return common::Pose3d::Identity();
  }
  if (imu_poses.size() == 1 || t_query <= imu_poses.front().timestamp_ns) {
    return imu_poses.front().pose;
  }
  if (t_query >= imu_poses.back().timestamp_ns) {
    return imu_poses.back().pose;
  }

  const auto it = std::lower_bound(
      imu_poses.begin(), imu_poses.end(), t_query,
      [](const common::StampedPose& sp, common::Timestamp ts) {
        return sp.timestamp_ns < ts;
      });

  if (it == imu_poses.begin()) {
    return it->pose;
  }
  if (it->timestamp_ns == t_query) {
    return it->pose;
  }

  const common::StampedPose& before = *(it - 1);
  const common::StampedPose& after = *it;
  const double span_sec = common::SafeDurationSeconds(before.timestamp_ns, after.timestamp_ns);
  if (span_sec <= 1e-15) {
    return before.pose;
  }

  const double elapsed_sec = common::SafeDurationSeconds(before.timestamp_ns, t_query);
  const double alpha = std::clamp(elapsed_sec / span_sec, 0.0, 1.0);
  return common::InterpolateSE3(before.pose, after.pose, alpha);
}

bool ContinuousDeskewer::Deskew(const MergedPointSlice& slice,
                                const ImuPoseSequence& imu_poses,
                                const sensor::ExtrinsicTree& extrinsics,
                                DeskewedPointCloud& out_cloud,
                                std::string* error_msg) const {
  out_cloud.slice_id = slice.slice_id;
  out_cloud.reference_timestamp_ns = slice.end_timestamp_ns;

  if (imu_poses.empty()) {
    if (error_msg != nullptr) {
      *error_msg = "ImuPoseSequence must not be empty.";
    }
    out_cloud.points.clear();
    return false;
  }

  // Verify non-decreasing timestamp order of ImuPoseSequence (O(K), typically K ~ 10..50)
  for (size_t k = 1; k < imu_poses.size(); ++k) {
    if (imu_poses[k].timestamp_ns < imu_poses[k - 1].timestamp_ns) {
      if (error_msg != nullptr) {
        *error_msg = "ImuPoseSequence timestamps must be sorted in non-decreasing order.";
      }
      out_cloud.points.clear();
      return false;
    }
  }

  const common::Timestamp min_allowed_ts =
      common::SafeAddTimestamp(imu_poses.front().timestamp_ns, -boundary_tolerance_ns_);
  const common::Timestamp max_allowed_ts =
      common::SafeAddTimestamp(imu_poses.back().timestamp_ns, boundary_tolerance_ns_);

  if (slice.end_timestamp_ns < min_allowed_ts || slice.end_timestamp_ns > max_allowed_ts) {
    if (error_msg != nullptr) {
      *error_msg = "Slice end timestamp t_k lies outside ImuPoseSequence coverage.";
    }
    out_cloud.points.clear();
    return false;
  }

  if (!slice.points.empty()) {
    const common::Timestamp earliest_pt_ts = slice.points.front().timestamp_ns;
    const common::Timestamp latest_pt_ts = slice.points.back().timestamp_ns;
    if (earliest_pt_ts < min_allowed_ts || latest_pt_ts > max_allowed_ts) {
      if (error_msg != nullptr) {
        *error_msg = "MergedPointSlice point timestamps exceed ImuPoseSequence time bounds.";
      }
      out_cloud.points.clear();
      return false;
    }
  }

  // Interpolate slice-end IMU pose T_W^I(t_k) and precompute inverse rotation & translation
  const common::Pose3d T_W_Ik = InterpolateImuPoseAt(imu_poses, slice.end_timestamp_ns);
  out_cloud.T_world_imu_end = T_W_Ik;

  if (slice.points.empty()) {
    out_cloud.points.clear();
    return true;
  }

  const Eigen::Matrix3d R_Ik_W = T_W_Ik.RotationMatrix().transpose();
  const Eigen::Vector3d t_W_Ik = T_W_Ik.translation;

  // Build lock-free stack lookup table for all sensor_ids referenced in this slice
  std::array<PrecomputedSensorCalib, kFastSensorTableSize> fast_table{};
  std::vector<PrecomputedSensorCalib> overflow_table;

  const auto populate_calib = [&](uint16_t sid, PrecomputedSensorCalib& dst) -> bool {
    const auto ext_opt = extrinsics.GetLidarToImu(sid);
    if (!ext_opt.has_value()) {
      if (error_msg != nullptr) {
        *error_msg = "Missing LiDAR-to-IMU extrinsic for sensor_id=" + std::to_string(sid) + ".";
      }
      return false;
    }

    double sigma_r = config_.default_range_noise_std_m;
    double sigma_theta = config_.default_angle_noise_std_rad;
    {
      std::shared_lock<std::shared_mutex> lock(mutex_);
      const auto nit = lidar_noise_map_.find(sid);
      if (nit != lidar_noise_map_.end()) {
        sigma_r = nit->second.range_noise_std_m;
        sigma_theta = nit->second.angle_noise_std_rad;
      }
    }

    dst.valid = true;
    dst.sensor_id = sid;
    dst.R_imu_lidar = ext_opt->T_target_source.RotationMatrix();
    dst.t_imu_lidar = ext_opt->T_target_source.translation;
    dst.sigma_r_sq = sigma_r * sigma_r;
    dst.sigma_theta_sq = sigma_theta * sigma_theta;
    return true;
  };

  for (uint16_t sid : slice.active_sensor_ids) {
    if (sid < kFastSensorTableSize && !fast_table[sid].valid) {
      if (!populate_calib(sid, fast_table[sid])) {
        out_cloud.points.clear();
        return false;
      }
    }
  }

  // Also ensure any point from a recently-degraded channel or sensor_id >= 64 has calibration loaded
  for (const auto& pt : slice.points) {
    if (pt.sensor_id < kFastSensorTableSize) {
      if (!fast_table[pt.sensor_id].valid) {
        if (!populate_calib(pt.sensor_id, fast_table[pt.sensor_id])) {
          out_cloud.points.clear();
          return false;
        }
      }
    } else {
      const auto it = std::find_if(
          overflow_table.begin(), overflow_table.end(),
          [&](const PrecomputedSensorCalib& c) { return c.sensor_id == pt.sensor_id; });
      if (it == overflow_table.end()) {
        PrecomputedSensorCalib entry;
        if (!populate_calib(pt.sensor_id, entry)) {
          out_cloud.points.clear();
          return false;
        }
        overflow_table.push_back(entry);
      }
    }
  }

  const size_t num_points = slice.points.size();
  out_cloud.points.resize(num_points);

  const auto deskew_single_point = [&](size_t idx) noexcept {
    const sensor::UnifiedPoint& src = slice.points[idx];
    const PrecomputedSensorCalib* calib = nullptr;
    if (src.sensor_id < kFastSensorTableSize) {
      calib = &fast_table[src.sensor_id];
    } else {
      for (const auto& entry : overflow_table) {
        if (entry.sensor_id == src.sensor_id) {
          calib = &entry;
          break;
        }
      }
    }

    const Eigen::Vector3d p_lidar(static_cast<double>(src.x),
                                  static_cast<double>(src.y),
                                  static_cast<double>(src.z));

    const common::Pose3d T_W_It = InterpolateImuPoseAt(imu_poses, src.timestamp_ns);
    const Eigen::Matrix3d R_Ik_It = R_Ik_W * T_W_It.RotationMatrix();
    const Eigen::Vector3d p_imu_ti = calib->R_imu_lidar * p_lidar + calib->t_imu_lidar;

    DeskewedPoint& dst = out_cloud.points[idx];
    dst.position = R_Ik_It * p_imu_ti + R_Ik_W * (T_W_It.translation - t_W_Ik);
    dst.q_end_i = Eigen::Quaternionf(R_Ik_It.cast<float>());
    dst.raw_lidar_point = Eigen::Vector3f(src.x, src.y, src.z);
    dst.intensity = src.intensity;
    dst.sensor_id = src.sensor_id;
    dst.ring = src.ring;
    dst.flags = src.flags;

    // Exact closed-form rank-1 covariance propagation to frame I_k:
    //   Sigma_{p_i}^{I_k} = R_{I_k}^{L_m} * Sigma_{L_m, i} * (R_{I_k}^{L_m})^T
    //                     = sigma_tan^2 * I_3 + (sigma_r^2 - sigma_tan^2) * (d_{I_k} * d_{I_k}^T)
    const double r_sq = p_lidar.squaredNorm();
    if (r_sq <= kMinRayRangeSq) {
      dst.covariance = Eigen::Matrix3d::Identity() * calib->sigma_r_sq;
    } else {
      const double inv_r = 1.0 / std::sqrt(r_sq);
      const Eigen::Vector3d ray_lidar = p_lidar * inv_r;
      const Eigen::Vector3d ray_Ik = R_Ik_It * (calib->R_imu_lidar * ray_lidar);
      const double sigma_tan_sq = r_sq * calib->sigma_theta_sq;
      dst.covariance = sigma_tan_sq * Eigen::Matrix3d::Identity() +
                       (calib->sigma_r_sq - sigma_tan_sq) * (ray_Ik * ray_Ik.transpose());
    }
  };

#if OMNICARTO_HAS_TBB
  const size_t grain = std::max<size_t>(64, config_.parallel_grain_size);
  if (num_points >= grain) {
    tbb::parallel_for(tbb::blocked_range<size_t>(0, num_points, grain),
                      [&](const tbb::blocked_range<size_t>& range) {
                        for (size_t i = range.begin(); i != range.end(); ++i) {
                          deskew_single_point(i);
                        }
                      });
  } else {
    for (size_t i = 0; i < num_points; ++i) {
      deskew_single_point(i);
    }
  }
#elif OMNICARTO_HAS_OPENMP
  const bool use_omp = (num_points >= config_.parallel_grain_size);
#pragma omp parallel for schedule(static) if (use_omp)
  for (std::ptrdiff_t i = 0; i < static_cast<std::ptrdiff_t>(num_points); ++i) {
    deskew_single_point(static_cast<size_t>(i));
  }
#else
  for (size_t i = 0; i < num_points; ++i) {
    deskew_single_point(i);
  }
#endif

  return true;
}

}  // namespace frontend
}  // namespace omnicarto
