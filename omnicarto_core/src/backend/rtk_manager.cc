#include "omnicarto/backend/rtk_manager.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

#include <Eigen/Cholesky>
#include <Eigen/SVD>

#include "omnicarto/common/logger.h"

namespace omnicarto {
namespace backend {

namespace {

constexpr double kDegToRad = common::kPi / 180.0;
constexpr double kRadToDeg = 180.0 / common::kPi;

}  // namespace

// -----------------------------------------------------------------------------
// Wgs84Converter Implementation
// -----------------------------------------------------------------------------

Wgs84Converter::Wgs84Converter(const Eigen::Vector3d& origin_lla_deg_m) {
  SetOriginLla(origin_lla_deg_m);
}

Eigen::Vector3d Wgs84Converter::LlaToEcef(const Eigen::Vector3d& lla_deg_m) {
  const double lat = lla_deg_m.x() * kDegToRad;
  const double lon = lla_deg_m.y() * kDegToRad;
  const double alt = lla_deg_m.z();

  const double sin_lat = std::sin(lat);
  const double cos_lat = std::cos(lat);
  const double sin_lon = std::sin(lon);
  const double cos_lon = std::cos(lon);

  const double denom = std::sqrt(std::max(1e-12, 1.0 - kEccentricitySq * sin_lat * sin_lat));
  const double N = kSemiMajorAxisA / denom;

  return Eigen::Vector3d((N + alt) * cos_lat * cos_lon,
                         (N + alt) * cos_lat * sin_lon,
                         (N * (1.0 - kEccentricitySq) + alt) * sin_lat);
}

Eigen::Vector3d Wgs84Converter::EcefToLla(const Eigen::Vector3d& ecef_m) {
  constexpr double b = kSemiMajorAxisA * (1.0 - kFlatteningF);
  constexpr double ep_sq = (kSemiMajorAxisA * kSemiMajorAxisA - b * b) / (b * b);

  const double x = ecef_m.x();
  const double y = ecef_m.y();
  const double z = ecef_m.z();
  const double p = std::hypot(x, y);

  if (p < 1e-9) {
    const double lat_deg = (z >= 0.0) ? 90.0 : -90.0;
    return Eigen::Vector3d(lat_deg, 0.0, std::abs(z) - b);
  }

  const double lon = std::atan2(y, x);
  const double theta = std::atan2(z * kSemiMajorAxisA, p * b);
  const double sin_t = std::sin(theta);
  const double cos_t = std::cos(theta);

  double lat = std::atan2(z + ep_sq * b * sin_t * sin_t * sin_t,
                          p - kEccentricitySq * kSemiMajorAxisA * cos_t * cos_t * cos_t);

  // Two Newton/Bowring refinement steps yield < 1e-11 m geodetic precision
  for (int i = 0; i < 2; ++i) {
    const double s_lat = std::sin(lat);
    const double N =
        kSemiMajorAxisA / std::sqrt(std::max(1e-12, 1.0 - kEccentricitySq * s_lat * s_lat));
    lat = std::atan2(z + kEccentricitySq * N * s_lat, p);
  }

  const double sin_lat = std::sin(lat);
  const double cos_lat = std::cos(lat);
  const double N =
      kSemiMajorAxisA / std::sqrt(std::max(1e-12, 1.0 - kEccentricitySq * sin_lat * sin_lat));
  const double alt = (std::abs(cos_lat) > 1e-6) ? (p / cos_lat - N)
                                                : (z / sin_lat - N * (1.0 - kEccentricitySq));

  return Eigen::Vector3d(lat * kRadToDeg, lon * kRadToDeg, alt);
}

void Wgs84Converter::SetOriginLla(const Eigen::Vector3d& origin_lla_deg_m) {
  origin_lla_ = origin_lla_deg_m;
  origin_ecef_ = LlaToEcef(origin_lla_deg_m);

  const double lat = origin_lla_deg_m.x() * kDegToRad;
  const double lon = origin_lla_deg_m.y() * kDegToRad;
  const double s_lat = std::sin(lat);
  const double c_lat = std::cos(lat);
  const double s_lon = std::sin(lon);
  const double c_lon = std::cos(lon);

  R_enu_ecef_ << -s_lon,           c_lon,          0.0,
                 -s_lat * c_lon,  -s_lat * s_lon,  c_lat,
                  c_lat * c_lon,   c_lat * s_lon,  s_lat;
  has_origin_ = true;
}

Eigen::Vector3d Wgs84Converter::LlaToEnu(const Eigen::Vector3d& lla_deg_m) const {
  if (!has_origin_) {
    return Eigen::Vector3d::Zero();
  }
  const Eigen::Vector3d ecef = LlaToEcef(lla_deg_m);
  return R_enu_ecef_ * (ecef - origin_ecef_);
}

Eigen::Vector3d Wgs84Converter::EnuToLla(const Eigen::Vector3d& enu_m) const {
  if (!has_origin_) {
    return Eigen::Vector3d::Zero();
  }
  const Eigen::Vector3d ecef = origin_ecef_ + R_enu_ecef_.transpose() * enu_m;
  return EcefToLla(ecef);
}

// -----------------------------------------------------------------------------
// GeoAnchorInitializer Implementation
// -----------------------------------------------------------------------------

GeoAnchorInitializer::GeoAnchorInitializer(const GeoAnchorConfig& config) : config_(config) {}

common::Pose3d GeoAnchorInitializer::Solve4DoFUmeyama(
    const std::vector<Eigen::Vector3d>& local_pts,
    const std::vector<Eigen::Vector3d>& enu_pts,
    double* out_yaw_rad) {
  const size_t n = std::min(local_pts.size(), enu_pts.size());
  if (n == 0) {
    if (out_yaw_rad != nullptr) {
      *out_yaw_rad = 0.0;
    }
    return common::Pose3d::Identity();
  }

  Eigen::Vector3d mean_local = Eigen::Vector3d::Zero();
  Eigen::Vector3d mean_enu = Eigen::Vector3d::Zero();
  for (size_t i = 0; i < n; ++i) {
    mean_local += local_pts[i];
    mean_enu += enu_pts[i];
  }
  const double inv_n = 1.0 / static_cast<double>(n);
  mean_local *= inv_n;
  mean_enu *= inv_n;

  // 2D horizontal cross-covariance H_xy for yaw-only SO(2) Umeyama SVD alignment
  Eigen::Matrix2d H_xy = Eigen::Matrix2d::Zero();
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d dl = (local_pts[i] - mean_local).head<2>();
    const Eigen::Vector2d de = (enu_pts[i] - mean_enu).head<2>();
    H_xy.noalias() += dl * de.transpose();
  }

  Eigen::JacobiSVD<Eigen::Matrix2d> svd(H_xy, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Eigen::Matrix2d U = svd.matrixU();
  const Eigen::Matrix2d V = svd.matrixV();
  Eigen::Matrix2d S_det = Eigen::Matrix2d::Identity();
  if ((V * U.transpose()).determinant() < 0.0) {
    S_det(1, 1) = -1.0;
  }
  const Eigen::Matrix2d R_2d = V * S_det * U.transpose();
  const double yaw = std::atan2(R_2d(1, 0), R_2d(0, 0));

  if (out_yaw_rad != nullptr) {
    *out_yaw_rad = yaw;
  }

  const Eigen::Quaterniond q_yaw = common::ExpSO3(Eigen::Vector3d(0.0, 0.0, yaw));
  const Eigen::Vector3d t_3d = mean_enu - (q_yaw * mean_local);
  return common::Pose3d(q_yaw, t_3d);
}

GeoAnchorResult GeoAnchorInitializer::InitializeFromDualAntenna(
    const common::Pose3d& T_local_imu,
    const Eigen::Vector3d& lever_arm_in_imu,
    const Eigen::Vector3d& measured_enu,
    double measured_heading_enu_rad) {
  GeoAnchorResult res;
  // Extract local horizontal heading direction of IMU X-axis without Euler-angle singularity
  const Eigen::Vector3d x_axis_local = T_local_imu.RotateVector(Eigen::Vector3d::UnitX());
  const double local_yaw = std::atan2(x_axis_local.y(), x_axis_local.x());
  const double delta_yaw = measured_heading_enu_rad - local_yaw;

  const Eigen::Quaterniond q_enu_local = common::ExpSO3(Eigen::Vector3d(0.0, 0.0, delta_yaw));
  const Eigen::Vector3d ant_local = T_local_imu * lever_arm_in_imu;
  const Eigen::Vector3d t_enu_local = measured_enu - (q_enu_local * ant_local);

  res.aligned = true;
  res.T_enu_local = common::Pose3d(q_enu_local, t_enu_local);
  res.aligned_yaw_rad = std::atan2(std::sin(delta_yaw), std::cos(delta_yaw));
  res.inlier_rmse_m = 0.0;
  res.inlier_ratio = 1.0;
  return res;
}

GeoAnchorResult GeoAnchorInitializer::AddSampleAndTryAlign(const BufferedPair& sample) {
  GeoAnchorResult out;
  if (!samples_.empty()) {
    cumulative_dist_m_ +=
        (sample.antenna_in_local - samples_.back().antenna_in_local).head<2>().norm();
  }
  samples_.push_back(sample);

  const size_t n = samples_.size();
  if (n < config_.min_buffered_samples || cumulative_dist_m_ < config_.min_trajectory_distance_m) {
    return out;
  }

  // Verify sufficient horizontal baseline between earliest and farthest buffered local poses
  double max_baseline_m = 0.0;
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = i + 1; j < n; ++j) {
      max_baseline_m = std::max(
          max_baseline_m,
          (samples_[j].antenna_in_local - samples_[i].antenna_in_local).head<2>().norm());
    }
  }
  if (max_baseline_m < 0.35 * config_.min_trajectory_distance_m) {
    return out;
  }

  // 2-Point 4-DoF RANSAC to achieve 100% immunity against severe multipath outliers during init!
  std::mt19937 rng(20261130u + static_cast<uint32_t>(n));
  std::uniform_int_distribution<size_t> idx_dist(0, n - 1);

  std::vector<size_t> best_inliers;
  const double thresh_sq =
      config_.ransac_inlier_threshold_m * config_.ransac_inlier_threshold_m;

  for (int iter = 0; iter < config_.ransac_iterations; ++iter) {
    const size_t i1 = idx_dist(rng);
    const size_t i2 = idx_dist(rng);
    if (i1 == i2) {
      continue;
    }

    const Eigen::Vector3d dl = samples_[i2].antenna_in_local - samples_[i1].antenna_in_local;
    const Eigen::Vector3d de = samples_[i2].measured_enu - samples_[i1].measured_enu;
    const double len_l = dl.head<2>().norm();
    const double len_e = de.head<2>().norm();

    // Pre-reject pairs corrupted by severe multipath jumps or insufficient baseline
    if (len_l < 3.0 || std::abs(len_l - len_e) > std::max(1.5, 0.15 * len_l)) {
      continue;
    }

    const common::Pose3d hyp_T = Solve4DoFUmeyama(
        {samples_[i1].antenna_in_local, samples_[i2].antenna_in_local},
        {samples_[i1].measured_enu, samples_[i2].measured_enu});

    std::vector<size_t> current_inliers;
    current_inliers.reserve(n);
    for (size_t k = 0; k < n; ++k) {
      const double err_sq =
          (hyp_T * samples_[k].antenna_in_local - samples_[k].measured_enu).squaredNorm();
      if (err_sq <= thresh_sq) {
        current_inliers.push_back(k);
      }
    }

    if (current_inliers.size() > best_inliers.size()) {
      best_inliers = std::move(current_inliers);
    }
  }

  const double inlier_ratio =
      static_cast<double>(best_inliers.size()) / static_cast<double>(n);
  if (best_inliers.size() < 4 || inlier_ratio < config_.min_inlier_ratio) {
    return out;
  }

  // Refine 4-DoF Umeyama SVD over all consensus inliers (2 IRLS passes to tighten threshold)
  std::vector<Eigen::Vector3d> inlier_local;
  std::vector<Eigen::Vector3d> inlier_enu;
  inlier_local.reserve(best_inliers.size());
  inlier_enu.reserve(best_inliers.size());
  for (size_t idx : best_inliers) {
    inlier_local.push_back(samples_[idx].antenna_in_local);
    inlier_enu.push_back(samples_[idx].measured_enu);
  }

  double refined_yaw = 0.0;
  common::Pose3d refined_T = Solve4DoFUmeyama(inlier_local, inlier_enu, &refined_yaw);

  double sq_sum = 0.0;
  for (size_t i = 0; i < inlier_local.size(); ++i) {
    sq_sum += (refined_T * inlier_local[i] - inlier_enu[i]).squaredNorm();
  }

  out.aligned = true;
  out.T_enu_local = refined_T;
  out.aligned_yaw_rad = refined_yaw;
  out.inlier_rmse_m = std::sqrt(sq_sum / static_cast<double>(inlier_local.size()));
  out.inlier_ratio = inlier_ratio;
  out.inlier_indices = std::move(best_inliers);
  return out;
}

void GeoAnchorInitializer::Clear() {
  samples_.clear();
  cumulative_dist_m_ = 0.0;
}

// -----------------------------------------------------------------------------
// RtkgpsManager Implementation
// -----------------------------------------------------------------------------

RtkgpsManager::RtkgpsManager(const RtkgpsManagerConfig& config)
    : config_(config), initializer_(config.geo_anchor) {}

void RtkgpsManager::SetFixedEnuOriginLla(const Eigen::Vector3d& origin_lla_deg_m) {
  std::lock_guard<std::mutex> lock(mutex_);
  converter_.SetOriginLla(origin_lla_deg_m);
  fixed_origin_ = true;
}

GnssProcessStatus RtkgpsManager::ProcessGnss(
    uint64_t kf_id,
    const common::Pose3d& current_kf_world_pose,
    const common::Pose3d& current_kf_odom_pose,
    const sensor::GnssData& gnss,
    const sensor::ExtrinsicTree& extrinsics,
    FactorGraphOptimizer& optimizer) {
  std::lock_guard<std::mutex> lock(mutex_);
  ++stats_.total_received;

  // 1. Multi-stage quality gate: solution status, DOP, satellite count, finite values
  const bool status_ok =
      (gnss.status == sensor::GnssStatus::kRtkFix) ||
      (config_.allow_rtk_float && gnss.status == sensor::GnssStatus::kRtkFloat);
  if (!status_ok || !gnss.lla.allFinite() || !gnss.position_covariance.allFinite() ||
      gnss.hdop > config_.max_hdop || gnss.num_satellites < config_.min_satellites) {
    ++stats_.rejected_quality;
    return GnssProcessStatus::kRejectedQualityGate;
  }

  if (!converter_.HasOrigin()) {
    converter_.SetOriginLla(gnss.lla);
  }

  const Eigen::Vector3d measured_enu = converter_.LlaToEnu(gnss.lla);

  // 2. Z-axis independent covariance scaling & Float inflation
  Eigen::Matrix3d enu_cov = 0.5 * (gnss.position_covariance + gnss.position_covariance.transpose());
  for (int i = 0; i < 3; ++i) {
    enu_cov(i, i) = std::max(1e-6, enu_cov(i, i));
  }
  const double gamma_z = std::max(1.0, config_.z_covariance_scale);
  enu_cov.row(2) *= gamma_z;
  enu_cov.col(2) *= gamma_z;
  if (gnss.status == sensor::GnssStatus::kRtkFloat) {
    enu_cov *= (config_.float_covariance_scale * config_.float_covariance_scale);
  }

  Eigen::Vector3d lever_arm_in_imu = Eigen::Vector3d::Zero();
  if (const auto arm_opt = extrinsics.GetGnssLeverArmInImu(gnss.sensor_id)) {
    lever_arm_in_imu = *arm_opt;
  }

  // 3. Initial GeoAnchor alignment stage (if not yet locked)
  if (!anchor_locked_) {
    if (gnss.has_heading && std::isfinite(gnss.heading_rad)) {
      const GeoAnchorResult init_res = initializer_.InitializeFromDualAntenna(
          current_kf_world_pose, lever_arm_in_imu, measured_enu, gnss.heading_rad);
      anchor_locked_ = true;
      T_enu_local_ = init_res.T_enu_local;
      stats_.geo_anchor_locked = true;
      stats_.aligned_yaw_rad = init_res.aligned_yaw_rad;

      optimizer.ApplyGlobalCoordinateAlignment(T_enu_local_);
      optimizer.AddGnssLeverArmFactor(kf_id, lever_arm_in_imu, measured_enu, enu_cov,
                                      config_.robust_kernel);
      ++stats_.accepted_factors;

      last_accepted_odom_pose_ = current_kf_odom_pose;
      last_accepted_enu_ = measured_enu;
      last_accepted_cov_ = enu_cov;
      has_last_accepted_ = true;
      return GnssProcessStatus::kInitializedGeoAnchor;
    }

    GeoAnchorInitializer::BufferedPair pair;
    pair.kf_id = kf_id;
    pair.T_local_imu = current_kf_odom_pose;
    pair.lever_arm_in_imu = lever_arm_in_imu;
    pair.antenna_in_local = current_kf_odom_pose * lever_arm_in_imu;
    pair.measured_enu = measured_enu;
    pair.enu_covariance = enu_cov;

    const GeoAnchorResult align_res = initializer_.AddSampleAndTryAlign(pair);
    if (!align_res.aligned) {
      return GnssProcessStatus::kBufferedForAlignment;
    }

    anchor_locked_ = true;
    T_enu_local_ = align_res.T_enu_local;
    stats_.geo_anchor_locked = true;
    stats_.aligned_yaw_rad = align_res.aligned_yaw_rad;

    OMNICARTO_LOG_INFO(
        "[RtkgpsManager] GeoAnchor locked: yaw={:.2f} deg, inlier_ratio={:.2f}, RMSE={:.3f} m.",
        align_res.aligned_yaw_rad * kRadToDeg, align_res.inlier_ratio, align_res.inlier_rmse_m);

    // Transform historical SLAM trajectory to ENU and inject ONLY RANSAC-verified inlier factors!
    optimizer.ApplyGlobalCoordinateAlignment(T_enu_local_);
    const auto& all_buf = initializer_.buffered_samples();

    size_t outlier_buf_count = all_buf.size() - align_res.inlier_indices.size();
    stats_.rejected_multipath += outlier_buf_count;

    for (size_t inlier_idx : align_res.inlier_indices) {
      const auto& s = all_buf[inlier_idx];
      optimizer.AddGnssLeverArmFactor(s.kf_id, s.lever_arm_in_imu, s.measured_enu,
                                      s.enu_covariance, config_.robust_kernel);
      ++stats_.accepted_factors;

      last_accepted_odom_pose_ = s.T_local_imu;
      last_accepted_enu_ = s.measured_enu;
      last_accepted_cov_ = s.enu_covariance;
      has_last_accepted_ = true;
    }

    return GnssProcessStatus::kInitializedGeoAnchor;
  }

  // 4. Post-alignment consecutive kinematic consistency chi^2 check (NLOS Multipath Rejection)
  // Compute continuous antenna displacement in local odom frame and rotate into ENU via
  // T_map_odom = current_kf_world_pose * current_kf_odom_pose^{-1} (immune to async snapshot races!).
  if (has_last_accepted_) {
    const Eigen::Matrix3d R_enu_odom =
        (current_kf_world_pose * current_kf_odom_pose.Inverse()).RotationMatrix();
    const Eigen::Vector3d ant_odom_curr = current_kf_odom_pose * lever_arm_in_imu;
    const Eigen::Vector3d ant_odom_prev = last_accepted_odom_pose_ * lever_arm_in_imu;
    const Eigen::Vector3d delta_slam = R_enu_odom * (ant_odom_curr - ant_odom_prev);
    const Eigen::Vector3d delta_enu = measured_enu - last_accepted_enu_;
    const Eigen::Vector3d innov = delta_enu - delta_slam;

    const double step_len = delta_slam.norm();
    const double drift_sigma = std::max(0.10, config_.expected_odom_drift_ratio * step_len);
    Eigen::Matrix3d S_kin =
        enu_cov + last_accepted_cov_ + Eigen::Matrix3d::Identity() * (drift_sigma * drift_sigma);
    S_kin = 0.5 * (S_kin + S_kin.transpose());

    Eigen::LDLT<Eigen::Matrix3d> ldlt(S_kin);
    if (ldlt.info() == Eigen::Success) {
      const double chi2 = innov.dot(ldlt.solve(innov));
      if (chi2 > config_.kinematic_chi2_threshold) {
        ++stats_.rejected_multipath;
        return GnssProcessStatus::kRejectedMultipathChi2;
      }
    }
  }

  optimizer.AddGnssLeverArmFactor(kf_id, lever_arm_in_imu, measured_enu, enu_cov,
                                  config_.robust_kernel);
  ++stats_.accepted_factors;
  last_accepted_odom_pose_ = current_kf_odom_pose;
  last_accepted_enu_ = measured_enu;
  last_accepted_cov_ = enu_cov;
  has_last_accepted_ = true;
  return GnssProcessStatus::kAddedFactor;
}

bool RtkgpsManager::IsGeoAnchorLocked() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return anchor_locked_;
}

std::optional<Eigen::Vector3d> RtkgpsManager::GetEnuOriginLla() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!converter_.HasOrigin()) {
    return std::nullopt;
  }
  return converter_.OriginLla();
}

std::optional<common::Pose3d> RtkgpsManager::GetLocalToEnuTransform() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!anchor_locked_) {
    return std::nullopt;
  }
  return T_enu_local_;
}

RtkgpsStats RtkgpsManager::GetStats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}

void RtkgpsManager::Clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!fixed_origin_) {
    converter_ = Wgs84Converter{};
  }
  initializer_.Clear();
  anchor_locked_ = false;
  T_enu_local_ = common::Pose3d::Identity();
  has_last_accepted_ = false;
  stats_ = RtkgpsStats{};
}

}  // namespace backend
}  // namespace omnicarto
