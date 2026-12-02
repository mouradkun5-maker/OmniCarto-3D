#include "omnicarto/config/config_validator.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <unordered_set>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

namespace omnicarto {
namespace config {

bool ValidationResult::HasErrorOnField(std::string_view field_path) const {
  for (const auto& issue : issues) {
    if (issue.field_path == field_path) {
      return true;
    }
    if (issue.field_path.size() > field_path.size() &&
        issue.field_path.compare(0, field_path.size(), field_path) == 0 &&
        (issue.field_path[field_path.size()] == '.' ||
         issue.field_path[field_path.size()] == '[')) {
      return true;
    }
  }
  return false;
}

std::string ValidationResult::FormatErrors() const {
  if (issues.empty()) {
    return "Configuration valid (0 errors).";
  }
  std::ostringstream oss;
  oss << "Configuration validation failed with " << issues.size() << " error(s):\n";
  for (size_t i = 0; i < issues.size(); ++i) {
    oss << "  [" << (i + 1) << "] Field '" << issues[i].field_path
        << "': " << issues[i].message << "\n";
  }
  return oss.str();
}

bool ConfigValidator::CheckSymmetricPositiveDefinite(
    const Eigen::Ref<const Eigen::MatrixXd>& matrix,
    std::string* failure_reason,
    double symmetry_rel_tol,
    double max_condition_number) {
  if (matrix.rows() == 0 || matrix.rows() != matrix.cols()) {
    if (failure_reason != nullptr) {
      *failure_reason = "Matrix must be non-empty and square.";
    }
    return false;
  }

  if (!matrix.allFinite()) {
    if (failure_reason != nullptr) {
      *failure_reason = "Covariance matrix contains NaN or Inf entries.";
    }
    return false;
  }

  const double max_abs = std::max(1.0, matrix.cwiseAbs().maxCoeff());
  const double max_asymmetry = (matrix - matrix.transpose()).cwiseAbs().maxCoeff();
  if (max_asymmetry > symmetry_rel_tol * max_abs) {
    if (failure_reason != nullptr) {
      std::ostringstream oss;
      oss << "Covariance matrix is not symmetric (max |M - M^T| = " << max_asymmetry << ").";
      *failure_reason = oss.str();
    }
    return false;
  }

  const Eigen::MatrixXd sym_matrix = 0.5 * (matrix + matrix.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig_solver(sym_matrix, Eigen::EigenvaluesOnly);
  if (eig_solver.info() != Eigen::Success) {
    if (failure_reason != nullptr) {
      *failure_reason = "Eigenvalue decomposition failed on covariance matrix.";
    }
    return false;
  }

  const double min_eig = eig_solver.eigenvalues().minCoeff();
  const double max_eig = eig_solver.eigenvalues().maxCoeff();
  if (min_eig <= 0.0) {
    if (failure_reason != nullptr) {
      std::ostringstream oss;
      oss << "Covariance matrix is not positive definite (min eigenvalue = " << min_eig
          << " <= 0).";
      *failure_reason = oss.str();
    }
    return false;
  }

  Eigen::LLT<Eigen::MatrixXd> llt(sym_matrix);
  if (llt.info() != Eigen::Success) {
    if (failure_reason != nullptr) {
      *failure_reason = "Cholesky (LLT) factorization failed; covariance matrix is not SPD.";
    }
    return false;
  }

  // Safe division: min_eig > 0.0 is strictly guaranteed above.
  const double condition_number = max_eig / min_eig;
  if (condition_number > max_condition_number) {
    if (failure_reason != nullptr) {
      std::ostringstream oss;
      oss << "Covariance matrix is ill-conditioned (condition number = " << condition_number
          << " > " << max_condition_number << ").";
      *failure_reason = oss.str();
    }
    return false;
  }

  return true;
}

bool ConfigValidator::CheckUnitQuaternion(const Eigen::Quaterniond& q,
                                          double norm_tolerance,
                                          std::string* failure_reason) {
  if (!q.coeffs().allFinite()) {
    if (failure_reason != nullptr) {
      *failure_reason = "Quaternion contains NaN or Inf components.";
    }
    return false;
  }

  const double norm = q.norm();
  if (std::abs(norm - 1.0) > norm_tolerance) {
    if (failure_reason != nullptr) {
      std::ostringstream oss;
      oss << "Quaternion is not unit-normalized (||q|| = " << norm
          << ", allowed deviation = " << norm_tolerance << ").";
      *failure_reason = oss.str();
    }
    return false;
  }

  return true;
}

ValidationResult ConfigValidator::Validate(const SystemConfig& config,
                                           double quaternion_norm_tolerance) {
  ValidationResult result;

  // 1. Platform profile checks
  if (config.platform.type == PlatformType::kUnknown) {
    result.AddError("platform.type",
                    "Unknown platform type; expected one of {UAV, UGV, LEGGED, HANDHELD}.");
  }
  if (config.platform.base_frame_id.empty()) {
    result.AddError("platform.base_frame_id", "base_frame_id must not be empty.");
  }
  if (!std::isfinite(config.platform.wheel_slip_chi2_threshold) ||
      config.platform.wheel_slip_chi2_threshold <= 0.0) {
    result.AddError("platform.wheel_slip_chi2_threshold",
                    "wheel_slip_chi2_threshold must be finite and > 0.");
  }

  // 2. IMU checks
  if (config.sensors.imu.sensor_id < 0 || config.sensors.imu.sensor_id > 65535) {
    result.AddError("sensors.imu.sensor_id", "IMU sensor_id must be in [0, 65535].");
  }
  if (config.sensors.imu.frame_id.empty()) {
    result.AddError("sensors.imu.frame_id", "IMU frame_id must not be empty.");
  }
  if (!std::isfinite(config.sensors.imu.rate_hz) || config.sensors.imu.rate_hz <= 0.0) {
    result.AddError("sensors.imu.rate_hz", "IMU rate_hz must be finite and > 0.");
  }
  if (!std::isfinite(config.sensors.imu.gravity_norm_mps2) ||
      config.sensors.imu.gravity_norm_mps2 <= 0.0) {
    result.AddError("sensors.imu.gravity_norm_mps2",
                    "gravity_norm_mps2 must be finite and > 0.");
  }
  if (!std::isfinite(config.sensors.imu.acc_scale) || config.sensors.imu.acc_scale <= 0.0) {
    result.AddError("sensors.imu.acc_scale", "acc_scale must be finite and > 0.");
  }

  std::string reason;
  if (!CheckSymmetricPositiveDefinite(config.sensors.imu.accel_noise_cov, &reason)) {
    result.AddError("sensors.imu.accel_noise_cov", reason);
  }
  if (!CheckSymmetricPositiveDefinite(config.sensors.imu.gyro_noise_cov, &reason)) {
    result.AddError("sensors.imu.gyro_noise_cov", reason);
  }
  if (!CheckSymmetricPositiveDefinite(config.sensors.imu.accel_bias_rw_cov, &reason)) {
    result.AddError("sensors.imu.accel_bias_rw_cov", reason);
  }
  if (!CheckSymmetricPositiveDefinite(config.sensors.imu.gyro_bias_rw_cov, &reason)) {
    result.AddError("sensors.imu.gyro_bias_rw_cov", reason);
  }

  // 3. Multi-LiDAR checks
  if (config.sensors.lidars.empty()) {
    result.AddError("sensors.lidars", "At least one LiDAR sensor must be configured.");
  }

  std::unordered_set<int> seen_lidar_ids;
  std::unordered_set<std::string> seen_lidar_frames;
  for (size_t i = 0; i < config.sensors.lidars.size(); ++i) {
    const auto& lidar = config.sensors.lidars[i];
    const std::string prefix = "sensors.lidars[" + std::to_string(i) + "]";

    if (lidar.sensor_id < 0 || lidar.sensor_id > 65535) {
      result.AddError(prefix + ".sensor_id",
                      "LiDAR sensor_id must be within uint16 range [0, 65535].");
    } else if (!seen_lidar_ids.insert(lidar.sensor_id).second) {
      result.AddError(prefix + ".sensor_id",
                      "Duplicate LiDAR sensor_id=" + std::to_string(lidar.sensor_id) +
                          " detected; each LiDAR must have a unique sensor_id.");
    }

    if (!std::isfinite(lidar.scan_rate_hz) || lidar.scan_rate_hz <= 0.0) {
      result.AddError(prefix + ".scan_rate_hz", "scan_rate_hz must be finite and > 0.");
    }
    if (!std::isfinite(lidar.min_range_m) || lidar.min_range_m < 0.0) {
      result.AddError(prefix + ".min_range_m", "min_range_m must be finite and >= 0.");
    }
    if (!std::isfinite(lidar.max_range_m) || lidar.max_range_m <= lidar.min_range_m) {
      result.AddError(prefix + ".max_range_m",
                      "max_range_m must be finite and strictly greater than min_range_m.");
    }
    if (!std::isfinite(lidar.range_noise_std_m) || lidar.range_noise_std_m <= 0.0) {
      result.AddError(prefix + ".range_noise_std_m",
                      "range_noise_std_m must be finite and > 0.");
    }
    if (!std::isfinite(lidar.angle_noise_std_rad) || lidar.angle_noise_std_rad <= 0.0) {
      result.AddError(prefix + ".angle_noise_std_rad",
                      "angle_noise_std_rad must be finite and > 0.");
    }

    if (lidar.self_occlusion_box.enabled) {
      const auto& bmin = lidar.self_occlusion_box.min_bound;
      const auto& bmax = lidar.self_occlusion_box.max_bound;
      if (!bmin.allFinite() || !bmax.allFinite()) {
        result.AddError(prefix + ".self_occlusion_box",
                        "self_occlusion_box bounds must be finite.");
      } else if ((bmin.array() > bmax.array()).any()) {
        result.AddError(prefix + ".self_occlusion_box",
                        "self_occlusion_box min_bound must be <= max_bound on all axes.");
      }
    }

    // Extrinsic validation
    if (lidar.extrinsic.parent_frame.empty()) {
      result.AddError(prefix + ".extrinsic.parent_frame", "parent_frame must not be empty.");
    }
    if (lidar.extrinsic.child_frame.empty()) {
      result.AddError(prefix + ".extrinsic.child_frame", "child_frame must not be empty.");
    } else if (!seen_lidar_frames.insert(lidar.extrinsic.child_frame).second) {
      result.AddError(prefix + ".extrinsic.child_frame",
                      "Duplicate LiDAR child_frame '" + lidar.extrinsic.child_frame + "'.");
    }
    if (!CheckUnitQuaternion(lidar.extrinsic.rotation, quaternion_norm_tolerance, &reason)) {
      result.AddError(prefix + ".extrinsic.rotation", reason);
    }
    if (!lidar.extrinsic.translation.allFinite()) {
      result.AddError(prefix + ".extrinsic.translation",
                      "Extrinsic translation contains NaN or Inf.");
    }
    if (!std::isfinite(lidar.extrinsic.time_offset_sec) ||
        std::abs(lidar.extrinsic.time_offset_sec) > kMaxReasonableTimeOffsetSec) {
      result.AddError(prefix + ".extrinsic.time_offset_sec",
                      "time_offset_sec must be finite and within [-10.0, 10.0] seconds.");
    }
  }

  // 4. Wheel odometry checks (when enabled)
  if (config.sensors.wheel_odom.enabled) {
    if (config.sensors.wheel_odom.sensor_id < 0 ||
        config.sensors.wheel_odom.sensor_id > 65535) {
      result.AddError("sensors.wheel_odom.sensor_id",
                      "Wheel odom sensor_id must be in [0, 65535].");
    }
    if (!CheckSymmetricPositiveDefinite(config.sensors.wheel_odom.velocity_cov, &reason)) {
      result.AddError("sensors.wheel_odom.velocity_cov", reason);
    }
    if (config.sensors.wheel_odom.extrinsic.parent_frame.empty()) {
      result.AddError("sensors.wheel_odom.extrinsic.parent_frame",
                      "parent_frame must not be empty.");
    }
    if (config.sensors.wheel_odom.extrinsic.child_frame.empty()) {
      result.AddError("sensors.wheel_odom.extrinsic.child_frame",
                      "child_frame must not be empty.");
    }
    if (!CheckUnitQuaternion(config.sensors.wheel_odom.extrinsic.rotation,
                             quaternion_norm_tolerance, &reason)) {
      result.AddError("sensors.wheel_odom.extrinsic.rotation", reason);
    }
    if (!config.sensors.wheel_odom.extrinsic.translation.allFinite()) {
      result.AddError("sensors.wheel_odom.extrinsic.translation",
                      "Extrinsic translation contains NaN or Inf.");
    }
    if (!std::isfinite(config.sensors.wheel_odom.extrinsic.time_offset_sec) ||
        std::abs(config.sensors.wheel_odom.extrinsic.time_offset_sec) >
            kMaxReasonableTimeOffsetSec) {
      result.AddError("sensors.wheel_odom.extrinsic.time_offset_sec",
                      "time_offset_sec must be finite and within [-10.0, 10.0] seconds.");
    }
  }

  // 5. GNSS checks (when enabled)
  if (config.sensors.gnss.enabled) {
    if (config.sensors.gnss.sensor_id < 0 || config.sensors.gnss.sensor_id > 65535) {
      result.AddError("sensors.gnss.sensor_id", "GNSS sensor_id must be in [0, 65535].");
    }
    if (config.sensors.gnss.frame_id.empty()) {
      result.AddError("sensors.gnss.frame_id", "GNSS frame_id must not be empty.");
    }
    if (config.sensors.gnss.parent_frame.empty()) {
      result.AddError("sensors.gnss.parent_frame", "GNSS parent_frame must not be empty.");
    }
    if (!config.sensors.gnss.lever_arm_in_imu.allFinite()) {
      result.AddError("sensors.gnss.lever_arm_in_imu",
                      "GNSS lever_arm_in_imu contains NaN or Inf.");
    }
    if (!std::isfinite(config.sensors.gnss.z_cov_scale) ||
        config.sensors.gnss.z_cov_scale <= 0.0) {
      result.AddError("sensors.gnss.z_cov_scale", "z_cov_scale must be finite and > 0.");
    }
    if (!std::isfinite(config.sensors.gnss.max_hdop) || config.sensors.gnss.max_hdop <= 0.0) {
      result.AddError("sensors.gnss.max_hdop", "max_hdop must be finite and > 0.");
    }
  }

  // 6. Camera checks
  std::unordered_set<int> seen_camera_ids;
  for (size_t i = 0; i < config.sensors.cameras.size(); ++i) {
    const auto& cam = config.sensors.cameras[i];
    const std::string prefix = "sensors.cameras[" + std::to_string(i) + "]";
    if (cam.sensor_id < 0 || cam.sensor_id > 65535) {
      result.AddError(prefix + ".sensor_id", "Camera sensor_id must be in [0, 65535].");
    } else if (!seen_camera_ids.insert(cam.sensor_id).second) {
      result.AddError(prefix + ".sensor_id",
                      "Duplicate camera sensor_id=" + std::to_string(cam.sensor_id) + ".");
    }
    if (cam.extrinsic.parent_frame.empty()) {
      result.AddError(prefix + ".extrinsic.parent_frame", "parent_frame must not be empty.");
    }
    if (cam.extrinsic.child_frame.empty()) {
      result.AddError(prefix + ".extrinsic.child_frame", "child_frame must not be empty.");
    }
    if (!CheckUnitQuaternion(cam.extrinsic.rotation, quaternion_norm_tolerance, &reason)) {
      result.AddError(prefix + ".extrinsic.rotation", reason);
    }
    if (!cam.extrinsic.translation.allFinite()) {
      result.AddError(prefix + ".extrinsic.translation",
                      "Extrinsic translation contains NaN or Inf.");
    }
  }

  // 7. Algorithm preset checks
  if (config.algorithm.mode == SlamMode::kUnknown) {
    result.AddError("algorithm.mode",
                    "Unknown SLAM mode; expected MAPPING or PURE_LOCALIZATION.");
  }

  const auto& fe = config.algorithm.frontend;
  if (!std::isfinite(fe.slice_period_sec) || fe.slice_period_sec <= 0.0 ||
      fe.slice_period_sec > 2.0) {
    result.AddError("algorithm.frontend.slice_period_sec",
                    "slice_period_sec must be > 0 and <= 2.0 seconds.");
  }
  if (!std::isfinite(fe.latency_guard_sec) || fe.latency_guard_sec < 0.0) {
    result.AddError("algorithm.frontend.latency_guard_sec",
                    "latency_guard_sec must be finite and >= 0.");
  }
  if (!std::isfinite(fe.sensor_offline_timeout_sec) || fe.sensor_offline_timeout_sec <= 0.0) {
    result.AddError("algorithm.frontend.sensor_offline_timeout_sec",
                    "sensor_offline_timeout_sec must be finite and > 0.");
  }
  if (fe.ieskf_max_iterations < 1) {
    result.AddError("algorithm.frontend.ieskf_max_iterations",
                    "ieskf_max_iterations must be >= 1.");
  }
  if (!std::isfinite(fe.ieskf_convergence_eps) || fe.ieskf_convergence_eps <= 0.0) {
    result.AddError("algorithm.frontend.ieskf_convergence_eps",
                    "ieskf_convergence_eps must be finite and > 0.");
  }
  if (!std::isfinite(fe.ivox_resolution_m) || fe.ivox_resolution_m <= 0.0) {
    result.AddError("algorithm.frontend.ivox_resolution_m",
                    "ivox_resolution_m must be finite and > 0.");
  }
  if (fe.ivox_max_voxels == 0) {
    result.AddError("algorithm.frontend.ivox_max_voxels", "ivox_max_voxels must be > 0.");
  }
  if (!std::isfinite(fe.degeneracy_eigenvalue_threshold) ||
      fe.degeneracy_eigenvalue_threshold <= 0.0) {
    result.AddError("algorithm.frontend.degeneracy_eigenvalue_threshold",
                    "degeneracy_eigenvalue_threshold must be finite and > 0.");
  }

  const auto& be = config.algorithm.backend;
  if (!std::isfinite(be.keyframe_translation_m) || be.keyframe_translation_m <= 0.0) {
    result.AddError("algorithm.backend.keyframe_translation_m",
                    "keyframe_translation_m must be finite and > 0.");
  }
  if (!std::isfinite(be.keyframe_rotation_rad) || be.keyframe_rotation_rad <= 0.0) {
    result.AddError("algorithm.backend.keyframe_rotation_rad",
                    "keyframe_rotation_rad must be finite and > 0.");
  }
  if (be.submap_keyframe_count < 1) {
    result.AddError("algorithm.backend.submap_keyframe_count",
                    "submap_keyframe_count must be >= 1.");
  }

  const auto& loc = config.algorithm.localization;
  if (!std::isfinite(loc.correction_rate_hz) || loc.correction_rate_hz <= 0.0) {
    result.AddError("algorithm.localization.correction_rate_hz",
                    "correction_rate_hz must be finite and > 0.");
  }
  if (loc.fixed_lag_window_size < 1) {
    result.AddError("algorithm.localization.fixed_lag_window_size",
                    "fixed_lag_window_size must be >= 1.");
  }
  if (!std::isfinite(loc.max_translation_correction_speed_mps) ||
      loc.max_translation_correction_speed_mps <= 0.0) {
    result.AddError("algorithm.localization.max_translation_correction_speed_mps",
                    "max_translation_correction_speed_mps must be finite and > 0.");
  }
  if (!std::isfinite(loc.max_rotation_correction_speed_radps) ||
      loc.max_rotation_correction_speed_radps <= 0.0) {
    result.AddError("algorithm.localization.max_rotation_correction_speed_radps",
                    "max_rotation_correction_speed_radps must be finite and > 0.");
  }
  if (!std::isfinite(loc.correction_smoothing_alpha) ||
      loc.correction_smoothing_alpha <= 0.0 || loc.correction_smoothing_alpha > 1.0) {
    result.AddError("algorithm.localization.correction_smoothing_alpha",
                    "correction_smoothing_alpha must be in (0, 1].");
  }

  // 8. Topological extrinsic tree connectivity & cycle check (if individual extrinsics passed)
  if (result.ok()) {
    sensor::ExtrinsicTree tree;
    std::string tree_err;
    if (!config.PopulateExtrinsicTree(tree, &tree_err)) {
      result.AddError("sensors.extrinsic_tree", tree_err);
    } else {
      for (size_t i = 0; i < config.sensors.lidars.size(); ++i) {
        const auto& lidar = config.sensors.lidars[i];
        if (!tree.GetLidarToImu(static_cast<uint16_t>(lidar.sensor_id)).has_value()) {
          result.AddError("sensors.lidars[" + std::to_string(i) + "].extrinsic.parent_frame",
                          "LiDAR frame '" + lidar.extrinsic.child_frame +
                              "' is disconnected from reference IMU frame '" +
                              config.sensors.imu.frame_id + "'.");
        }
      }
    }
  }

  return result;
}

}  // namespace config
}  // namespace omnicarto
