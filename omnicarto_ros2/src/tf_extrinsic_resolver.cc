#include "omnicarto_ros2/tf_extrinsic_resolver.h"

#include <cmath>
#include <sstream>

#include <tf2/exceptions.h>
#include <tf2/time.h>

#include "omnicarto/config/config_validator.h"

namespace omnicarto_ros2 {

namespace {

constexpr double kMinQuatNorm = 0.99;
constexpr double kMaxQuatNorm = 1.01;

bool LookupLatestStaticTransform(const tf2::BufferCore& tf_buffer,
                                 const std::string& parent_frame,
                                 const std::string& child_frame,
                                 geometry_msgs::msg::TransformStamped& out_tf,
                                 std::string& out_lookup_error) {
  try {
    out_tf = tf_buffer.lookupTransform(parent_frame, child_frame, tf2::TimePointZero);
    return true;
  } catch (const tf2::TransformException& ex) {
    out_lookup_error = ex.what();
    return false;
  }
}

}  // namespace

std::string NormalizeTfFrameId(const std::string& frame_id) {
  size_t start = 0;
  while (start < frame_id.size() && frame_id[start] == '/') {
    ++start;
  }
  return frame_id.substr(start);
}

omnicarto::common::Pose3d ValidateAndConvertTransform(
    const geometry_msgs::msg::TransformStamped& tf_msg,
    double max_translation_m) {
  const std::string label =
      "'" + tf_msg.header.frame_id + "' -> '" + tf_msg.child_frame_id + "'";

  if (!std::isfinite(max_translation_m) || max_translation_m <= 0.0) {
    throw ExtrinsicValidationError(
        "Invalid max_extrinsic_translation_m (" + std::to_string(max_translation_m) +
        ") while validating TF " + label + ".");
  }

  const auto& t = tf_msg.transform.translation;
  const auto& q = tf_msg.transform.rotation;

  if (!std::isfinite(t.x) || !std::isfinite(t.y) || !std::isfinite(t.z)) {
    throw ExtrinsicValidationError(
        "TF " + label + " has non-finite translation (NaN/Inf).");
  }
  if (!std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z)) {
    throw ExtrinsicValidationError(
        "TF " + label + " has non-finite rotation quaternion (NaN/Inf).");
  }

  const Eigen::Vector3d trans(t.x, t.y, t.z);
  const double trans_norm = trans.norm();
  if (trans_norm > max_translation_m) {
    std::ostringstream oss;
    oss << "TF " << label << " translation norm " << trans_norm
        << " m exceeds max_extrinsic_translation_m (" << max_translation_m << " m).";
    throw ExtrinsicValidationError(oss.str());
  }

  const double q_norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (q_norm < kMinQuatNorm || q_norm > kMaxQuatNorm) {
    std::ostringstream oss;
    oss << "TF " << label << " quaternion norm " << q_norm
        << " is outside valid unit range [" << kMinQuatNorm << ", " << kMaxQuatNorm << "].";
    throw ExtrinsicValidationError(oss.str());
  }

  Eigen::Quaterniond quat(q.w / q_norm, q.x / q_norm, q.y / q_norm, q.z / q_norm);
  quat.normalize();
  return omnicarto::common::Pose3d(quat, trans);
}

std::vector<std::pair<std::string, std::string>> CollectRequiredExtrinsicFramePairs(
    const omnicarto::config::SystemConfig& sys_cfg,
    const std::string& base_frame) {
  std::vector<std::pair<std::string, std::string>> pairs;
  const std::string imu_frame = NormalizeTfFrameId(sys_cfg.sensors.imu.frame_id);
  if (imu_frame.empty()) {
    return pairs;
  }

  for (const auto& lidar : sys_cfg.sensors.lidars) {
    const std::string child = NormalizeTfFrameId(lidar.extrinsic.child_frame);
    if (!child.empty() && child != imu_frame) {
      pairs.emplace_back(imu_frame, child);
    }
  }

  const bool need_wheel = sys_cfg.sensors.wheel_odom.enabled ||
                          sys_cfg.platform.enable_wheel_odometry ||
                          sys_cfg.platform.enable_non_holonomic_constraint;
  if (need_wheel) {
    const std::string wheel_child =
        NormalizeTfFrameId(sys_cfg.sensors.wheel_odom.extrinsic.child_frame);
    if (!wheel_child.empty() && wheel_child != imu_frame) {
      pairs.emplace_back(imu_frame, wheel_child);
    }
  }

  const bool need_gnss = sys_cfg.sensors.gnss.enabled ||
                         sys_cfg.algorithm.backend.enable_rtk_fusion;
  if (need_gnss) {
    const std::string gnss_child = NormalizeTfFrameId(sys_cfg.sensors.gnss.frame_id);
    if (!gnss_child.empty() && gnss_child != imu_frame) {
      pairs.emplace_back(imu_frame, gnss_child);
    }
  }

  const std::string norm_base = NormalizeTfFrameId(base_frame);
  if (!norm_base.empty() && norm_base != imu_frame) {
    pairs.emplace_back(imu_frame, norm_base);
  }

  return pairs;
}

ResolvedExtrinsicsResult ResolveExtrinsicsFromTfBuffer(
    const tf2::BufferCore& tf_buffer,
    ExtrinsicSource source,
    const std::string& base_frame,
    double max_translation_m,
    omnicarto::config::SystemConfig& in_out_sys_cfg) {
  ResolvedExtrinsicsResult result;
  if (source == ExtrinsicSource::kYaml) {
    return result;
  }

  const std::string imu_frame = NormalizeTfFrameId(in_out_sys_cfg.sensors.imu.frame_id);
  if (imu_frame.empty()) {
    throw ExtrinsicValidationError(
        "sensors.imu.frame_id must be non-empty when resolving extrinsics from /tf_static.");
  }

  auto resolve_one = [&](const std::string& role,
                         const std::string& child_raw,
                         omnicarto::common::Pose3d& out_pose) -> bool {
    const std::string child_frame = NormalizeTfFrameId(child_raw);
    if (child_frame.empty()) {
      throw ExtrinsicValidationError(
          "Empty child frame_id for " + role + " when resolving extrinsics from /tf_static.");
    }
    if (child_frame == imu_frame) {
      out_pose = omnicarto::common::Pose3d::Identity();
      ++result.resolved_from_tf;
      return true;
    }

    geometry_msgs::msg::TransformStamped tf_msg;
    std::string lookup_err;
    if (LookupLatestStaticTransform(tf_buffer, imu_frame, child_frame, tf_msg, lookup_err)) {
      // Transform exists in TF buffer -> ALWAYS validate strictly (never silently fall back on
      // corrupt/invalid TF data, even in `kAuto` mode!).
      out_pose = ValidateAndConvertTransform(tf_msg, max_translation_m);
      ++result.resolved_from_tf;
      return true;
    }

    if (source == ExtrinsicSource::kTfStatic) {
      throw ExtrinsicValidationError(
          "Required static TF '" + imu_frame + "' -> '" + child_frame + "' for " + role +
          " not found in /tf_static (" + lookup_err + ").");
    }

    // `kAuto` mode: missing TF falls back cleanly to YAML with explicit warning
    ++result.fallback_to_yaml;
    result.warnings.push_back(
        "Static TF '" + imu_frame + "' -> '" + child_frame + "' for " + role +
        " not found; falling back to YAML extrinsic.");
    return false;
  };

  // 1. LiDAR channels (preserve YAML `time_offset_sec`)
  for (auto& lidar : in_out_sys_cfg.sensors.lidars) {
    omnicarto::common::Pose3d T_imu_lidar;
    const std::string role = "LiDAR[" + std::to_string(lidar.sensor_id) + ":" + lidar.name + "]";
    if (resolve_one(role, lidar.extrinsic.child_frame, T_imu_lidar)) {
      lidar.extrinsic.parent_frame = imu_frame;
      lidar.extrinsic.rotation = T_imu_lidar.rotation;
      lidar.extrinsic.translation = T_imu_lidar.translation;
    }
  }

  // 2. Wheel odometry / NHC body frame
  const bool need_wheel = in_out_sys_cfg.sensors.wheel_odom.enabled ||
                          in_out_sys_cfg.platform.enable_wheel_odometry ||
                          in_out_sys_cfg.platform.enable_non_holonomic_constraint;
  if (need_wheel) {
    omnicarto::common::Pose3d T_imu_wheel;
    if (resolve_one("wheel_odom", in_out_sys_cfg.sensors.wheel_odom.extrinsic.child_frame,
                    T_imu_wheel)) {
      in_out_sys_cfg.sensors.wheel_odom.extrinsic.parent_frame = imu_frame;
      in_out_sys_cfg.sensors.wheel_odom.extrinsic.rotation = T_imu_wheel.rotation;
      in_out_sys_cfg.sensors.wheel_odom.extrinsic.translation = T_imu_wheel.translation;
    }
  }

  // 3. GNSS / RTK antenna lever-arm
  const bool need_gnss = in_out_sys_cfg.sensors.gnss.enabled ||
                         in_out_sys_cfg.algorithm.backend.enable_rtk_fusion;
  if (need_gnss) {
    omnicarto::common::Pose3d T_imu_gnss;
    if (resolve_one("gnss", in_out_sys_cfg.sensors.gnss.frame_id, T_imu_gnss)) {
      in_out_sys_cfg.sensors.gnss.parent_frame = imu_frame;
      in_out_sys_cfg.sensors.gnss.lever_arm_in_imu = T_imu_gnss.translation;
    }
  }

  // 4. Optional IMU -> ROS base_frame (for exact vehicle rotation-center TF & odometry output)
  const std::string norm_base = NormalizeTfFrameId(base_frame);
  if (!norm_base.empty() && norm_base != imu_frame) {
    omnicarto::common::Pose3d T_imu_base;
    if (resolve_one("base_frame", norm_base, T_imu_base)) {
      result.T_imu_base = T_imu_base;
    }
  }

  // 5. Re-validate merged SystemConfig through core ConfigValidator
  const auto val = omnicarto::config::ConfigValidator::Validate(in_out_sys_cfg);
  if (!val.ok()) {
    throw ExtrinsicValidationError(
        "Merged SystemConfig after /tf_static resolution failed validation:\n" +
        val.FormatErrors());
  }

  return result;
}

}  // namespace omnicarto_ros2
