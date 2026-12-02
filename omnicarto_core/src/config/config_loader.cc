#include "omnicarto/config/config_loader.h"

#include <algorithm>
#include <cctype>
#include <filesystem>

namespace omnicarto {
namespace config {

namespace {

std::string ToUpperAscii(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return s;
}

PlatformType ParsePlatformType(const std::string& raw) {
  const std::string upper = ToUpperAscii(raw);
  if (upper == "UAV") {
    return PlatformType::kUav;
  }
  if (upper == "UGV" || upper == "AGV" || upper == "UGV_DIFF") {
    return PlatformType::kUgv;
  }
  if (upper == "LEGGED") {
    return PlatformType::kLegged;
  }
  if (upper == "HANDHELD" || upper == "MAPPING") {
    return PlatformType::kHandheld;
  }
  return PlatformType::kUnknown;
}

SlamMode ParseSlamMode(const std::string& raw) {
  const std::string upper = ToUpperAscii(raw);
  if (upper == "MAPPING") {
    return SlamMode::kMapping;
  }
  if (upper == "PURE_LOCALIZATION" || upper == "LOCALIZATION") {
    return SlamMode::kPureLocalization;
  }
  return SlamMode::kUnknown;
}

template <typename ScalarT>
bool ReadOptionalScalar(const YAML::Node& parent,
                        const char* key,
                        const std::string& parent_path,
                        ScalarT& out_value,
                        ValidationResult& result) {
  if (!parent || !parent.IsMap()) {
    return false;
  }
  const YAML::Node node = parent[key];
  if (!node || node.IsNull()) {
    return false;
  }
  const std::string field_path =
      parent_path.empty() ? std::string(key) : (parent_path + "." + key);
  if (!node.IsScalar()) {
    result.AddError(field_path, "Expected scalar value.");
    return false;
  }
  try {
    out_value = node.as<ScalarT>();
    return true;
  } catch (const YAML::Exception& ex) {
    result.AddError(field_path, std::string("Invalid scalar type: ") + ex.what());
    return false;
  }
}

bool ParseVector3d(const YAML::Node& node,
                   const std::string& field_path,
                   Eigen::Vector3d& out_vec,
                   ValidationResult& result) {
  if (!node || !node.IsSequence() || node.size() != 3) {
    result.AddError(field_path, "Expected 3-element numeric sequence [x, y, z].");
    return false;
  }
  try {
    out_vec = Eigen::Vector3d(node[0].as<double>(), node[1].as<double>(), node[2].as<double>());
    return true;
  } catch (const YAML::Exception& ex) {
    result.AddError(field_path, std::string("Invalid numeric entry in 3D vector: ") + ex.what());
    return false;
  }
}

// Parses Hamilton quaternion either from map {w, x, y, z} or 4-element sequence [w, x, y, z].
// Preserves raw norm so ConfigValidator can detect unnormalized quaternions!
bool ParseRawQuaternion(const YAML::Node& node,
                        const std::string& field_path,
                        Eigen::Quaterniond& out_quat,
                        ValidationResult& result) {
  try {
    if (node.IsMap()) {
      if (!node["w"] || !node["x"] || !node["y"] || !node["z"]) {
        result.AddError(field_path, "Quaternion map must contain keys {w, x, y, z}.");
        return false;
      }
      out_quat = Eigen::Quaterniond(node["w"].as<double>(),
                                    node["x"].as<double>(),
                                    node["y"].as<double>(),
                                    node["z"].as<double>());
      return true;
    }
    if (node.IsSequence() && node.size() == 4) {
      out_quat = Eigen::Quaterniond(node[0].as<double>(),
                                    node[1].as<double>(),
                                    node[2].as<double>(),
                                    node[3].as<double>());
      return true;
    }
  } catch (const YAML::Exception& ex) {
    result.AddError(field_path, std::string("Invalid numeric entry in quaternion: ") + ex.what());
    return false;
  }

  result.AddError(field_path,
                  "Expected quaternion as {w, x, y, z} map or 4-element [w, x, y, z] sequence.");
  return false;
}

// Parses 3x3 covariance matrix from:
//   - 9-element row-major sequence [m00, m01, m02, m10, ..., m22], OR
//   - 3x3 nested sequence [[m00, m01, m02], [m10, m11, m12], [m20, m21, m22]], OR
//   - map {diagonal: [vx, vy, vz]}.
bool ParseMatrix3d(const YAML::Node& node,
                   const std::string& field_path,
                   Eigen::Matrix3d& out_mat,
                   ValidationResult& result) {
  try {
    if (node.IsMap() && node["diagonal"]) {
      Eigen::Vector3d diag = Eigen::Vector3d::Zero();
      if (!ParseVector3d(node["diagonal"], field_path + ".diagonal", diag, result)) {
        return false;
      }
      out_mat = diag.asDiagonal();
      return true;
    }

    if (node.IsSequence() && node.size() == 9) {
      for (size_t r = 0; r < 3; ++r) {
        for (size_t c = 0; c < 3; ++c) {
          out_mat(static_cast<Eigen::Index>(r), static_cast<Eigen::Index>(c)) =
              node[r * 3 + c].as<double>();
        }
      }
      return true;
    }

    if (node.IsSequence() && node.size() == 3 && node[0].IsSequence()) {
      for (size_t r = 0; r < 3; ++r) {
        if (!node[r].IsSequence() || node[r].size() != 3) {
          result.AddError(field_path, "Each row of 3x3 matrix must contain 3 numbers.");
          return false;
        }
        for (size_t c = 0; c < 3; ++c) {
          out_mat(static_cast<Eigen::Index>(r), static_cast<Eigen::Index>(c)) =
              node[r][c].as<double>();
        }
      }
      return true;
    }
  } catch (const YAML::Exception& ex) {
    result.AddError(field_path, std::string("Invalid numeric entry in 3x3 matrix: ") + ex.what());
    return false;
  }

  result.AddError(
      field_path,
      "Expected 3x3 covariance as 9-element row-major list, 3x3 nested list, or {diagonal: [x,y,z]}.");
  return false;
}

void ParseExtrinsicNode(const YAML::Node& node,
                        const std::string& field_path,
                        ExtrinsicConfig& out_ext,
                        ValidationResult& result) {
  if (!node || !node.IsMap()) {
    result.AddError(field_path, "Expected extrinsic configuration map.");
    return;
  }
  ReadOptionalScalar(node, "parent_frame", field_path, out_ext.parent_frame, result);
  ReadOptionalScalar(node, "child_frame", field_path, out_ext.child_frame, result);
  ReadOptionalScalar(node, "time_offset_sec", field_path, out_ext.time_offset_sec, result);

  if (node["rotation"]) {
    ParseRawQuaternion(node["rotation"], field_path + ".rotation", out_ext.rotation, result);
  }
  if (node["translation"]) {
    ParseVector3d(node["translation"], field_path + ".translation", out_ext.translation, result);
  }
}

}  // namespace

YAML::Node ConfigLoader::MergeYamlNodes(const YAML::Node& base_node,
                                        const YAML::Node& override_node) {
  if (!override_node.IsDefined() || override_node.IsNull()) {
    return YAML::Clone(base_node);
  }
  if (!base_node.IsDefined() || base_node.IsNull()) {
    return YAML::Clone(override_node);
  }

  if (base_node.IsMap() && override_node.IsMap()) {
    YAML::Node merged(YAML::NodeType::Map);
    for (const auto& kv : base_node) {
      const std::string key = kv.first.as<std::string>();
      merged[key] = YAML::Clone(kv.second);
    }
    for (const auto& kv : override_node) {
      const std::string key = kv.first.as<std::string>();
      if (merged[key] && merged[key].IsMap() && kv.second.IsMap()) {
        merged[key] = MergeYamlNodes(merged[key], kv.second);
      } else {
        merged[key] = YAML::Clone(kv.second);
      }
    }
    return merged;
  }

  return YAML::Clone(override_node);
}

ConfigLoadResult ConfigLoader::LoadFromFiles(const std::string& platform_profile_path,
                                             const std::string& sensor_rig_path,
                                             const std::string& algorithm_preset_path,
                                             double quaternion_norm_tolerance) {
  ConfigLoadResult load_result;

  const auto load_single_file = [&](const std::string& path,
                                    const char* layer_name,
                                    YAML::Node& out_node) -> bool {
    if (!std::filesystem::exists(path)) {
      load_result.validation.AddError(layer_name, "YAML file does not exist: " + path);
      return false;
    }
    try {
      out_node = YAML::LoadFile(path);
      return true;
    } catch (const YAML::Exception& ex) {
      load_result.validation.AddError(
          layer_name, "YAML parse error in '" + path + "': " + ex.what());
      return false;
    }
  };

  YAML::Node platform_node;
  YAML::Node sensor_node;
  YAML::Node preset_node;

  const bool ok1 = load_single_file(platform_profile_path, "file.platform_profile", platform_node);
  const bool ok2 = load_single_file(sensor_rig_path, "file.sensor_rig", sensor_node);
  const bool ok3 = load_single_file(algorithm_preset_path, "file.algorithm_preset", preset_node);

  if (!ok1 || !ok2 || !ok3) {
    return load_result;
  }

  // Strict 3-layer merge order: platform_profile -> sensor_rig -> algorithm_preset
  const YAML::Node after_sensor = MergeYamlNodes(platform_node, sensor_node);
  const YAML::Node merged_root = MergeYamlNodes(after_sensor, preset_node);

  return ParseAndValidate(merged_root, quaternion_norm_tolerance);
}

ConfigLoadResult ConfigLoader::LoadFromSingleFile(const std::string& yaml_path,
                                                  double quaternion_norm_tolerance) {
  ConfigLoadResult load_result;
  if (!std::filesystem::exists(yaml_path)) {
    load_result.validation.AddError("file.config", "YAML file does not exist: " + yaml_path);
    return load_result;
  }
  YAML::Node root_node;
  try {
    root_node = YAML::LoadFile(yaml_path);
  } catch (const YAML::Exception& ex) {
    load_result.validation.AddError("file.config",
                                    "YAML parse error in '" + yaml_path + "': " + ex.what());
    return load_result;
  }
  return ParseAndValidate(root_node, quaternion_norm_tolerance);
}

ConfigLoadResult ConfigLoader::LoadFromYamlStrings(const std::string& platform_profile_yaml,
                                                   const std::string& sensor_rig_yaml,
                                                   const std::string& algorithm_preset_yaml,
                                                   double quaternion_norm_tolerance) {
  ConfigLoadResult load_result;

  YAML::Node platform_node;
  YAML::Node sensor_node;
  YAML::Node preset_node;

  try {
    platform_node = YAML::Load(platform_profile_yaml);
  } catch (const YAML::Exception& ex) {
    load_result.validation.AddError("yaml.platform_profile", ex.what());
    return load_result;
  }
  try {
    sensor_node = YAML::Load(sensor_rig_yaml);
  } catch (const YAML::Exception& ex) {
    load_result.validation.AddError("yaml.sensor_rig", ex.what());
    return load_result;
  }
  try {
    preset_node = YAML::Load(algorithm_preset_yaml);
  } catch (const YAML::Exception& ex) {
    load_result.validation.AddError("yaml.algorithm_preset", ex.what());
    return load_result;
  }

  const YAML::Node after_sensor = MergeYamlNodes(platform_node, sensor_node);
  const YAML::Node merged_root = MergeYamlNodes(after_sensor, preset_node);

  return ParseAndValidate(merged_root, quaternion_norm_tolerance);
}

ConfigLoadResult ConfigLoader::ParseAndValidate(const YAML::Node& merged_root,
                                                double quaternion_norm_tolerance) {
  ConfigLoadResult out;
  if (!merged_root || !merged_root.IsMap()) {
    out.validation.AddError("root", "Merged YAML root must be a map.");
    return out;
  }

  // 1. Parse platform section
  if (const YAML::Node plat = merged_root["platform"]) {
    if (!plat.IsMap()) {
      out.validation.AddError("platform", "Expected 'platform' section to be a map.");
    } else {
      std::string type_str;
      if (ReadOptionalScalar(plat, "type", "platform", type_str, out.validation)) {
        out.config.platform.type = ParsePlatformType(type_str);
      }
      ReadOptionalScalar(plat, "base_frame_id", "platform",
                         out.config.platform.base_frame_id, out.validation);
      ReadOptionalScalar(plat, "enable_non_holonomic_constraint", "platform",
                         out.config.platform.enable_non_holonomic_constraint, out.validation);
      ReadOptionalScalar(plat, "enable_wheel_odometry", "platform",
                         out.config.platform.enable_wheel_odometry, out.validation);
      ReadOptionalScalar(plat, "enable_z_damping", "platform",
                         out.config.platform.enable_z_damping, out.validation);
      ReadOptionalScalar(plat, "enable_gravity_alignment", "platform",
                         out.config.platform.enable_gravity_alignment, out.validation);
      ReadOptionalScalar(plat, "wheel_slip_chi2_threshold", "platform",
                         out.config.platform.wheel_slip_chi2_threshold, out.validation);
    }
  } else {
    out.validation.AddError("platform", "Missing required 'platform' section.");
  }

  // 2. Parse sensors section
  if (const YAML::Node sensors = merged_root["sensors"]) {
    if (!sensors.IsMap()) {
      out.validation.AddError("sensors", "Expected 'sensors' section to be a map.");
    } else {
      // 2a. IMU
      if (const YAML::Node imu = sensors["imu"]) {
        if (!imu.IsMap()) {
          out.validation.AddError("sensors.imu", "Expected 'sensors.imu' to be a map.");
        } else {
          ReadOptionalScalar(imu, "sensor_id", "sensors.imu",
                             out.config.sensors.imu.sensor_id, out.validation);
          ReadOptionalScalar(imu, "frame_id", "sensors.imu",
                             out.config.sensors.imu.frame_id, out.validation);
          ReadOptionalScalar(imu, "rate_hz", "sensors.imu",
                             out.config.sensors.imu.rate_hz, out.validation);
          ReadOptionalScalar(imu, "gravity_norm_mps2", "sensors.imu",
                             out.config.sensors.imu.gravity_norm_mps2, out.validation);
          ReadOptionalScalar(imu, "acc_unit_is_g", "sensors.imu",
                             out.config.sensors.imu.acc_unit_is_g, out.validation);
          ReadOptionalScalar(imu, "imu_acc_unit_is_g", "sensors.imu",
                             out.config.sensors.imu.acc_unit_is_g, out.validation);
          ReadOptionalScalar(imu, "invert_accel", "sensors.imu",
                             out.config.sensors.imu.invert_accel, out.validation);
          ReadOptionalScalar(imu, "acc_scale", "sensors.imu",
                             out.config.sensors.imu.acc_scale, out.validation);
          if (imu["accel_noise_cov"]) {
            ParseMatrix3d(imu["accel_noise_cov"], "sensors.imu.accel_noise_cov",
                          out.config.sensors.imu.accel_noise_cov, out.validation);
          }
          if (imu["gyro_noise_cov"]) {
            ParseMatrix3d(imu["gyro_noise_cov"], "sensors.imu.gyro_noise_cov",
                          out.config.sensors.imu.gyro_noise_cov, out.validation);
          }
          if (imu["accel_bias_rw_cov"]) {
            ParseMatrix3d(imu["accel_bias_rw_cov"], "sensors.imu.accel_bias_rw_cov",
                          out.config.sensors.imu.accel_bias_rw_cov, out.validation);
          }
          if (imu["gyro_bias_rw_cov"]) {
            ParseMatrix3d(imu["gyro_bias_rw_cov"], "sensors.imu.gyro_bias_rw_cov",
                          out.config.sensors.imu.gyro_bias_rw_cov, out.validation);
          }
        }
      } else {
        out.validation.AddError("sensors.imu", "Missing required 'sensors.imu' section.");
      }

      // 2b. LiDAR list
      if (const YAML::Node lidars = sensors["lidars"]) {
        if (!lidars.IsSequence()) {
          out.validation.AddError("sensors.lidars", "Expected 'sensors.lidars' to be a list.");
        } else {
          out.config.sensors.lidars.reserve(lidars.size());
          for (size_t i = 0; i < lidars.size(); ++i) {
            const YAML::Node item = lidars[i];
            const std::string lpath = "sensors.lidars[" + std::to_string(i) + "]";
            if (!item.IsMap()) {
              out.validation.AddError(lpath, "Expected LiDAR entry to be a map.");
              continue;
            }
            LidarSensorConfig lcfg;
            lcfg.extrinsic.parent_frame = out.config.sensors.imu.frame_id;

            if (!item["sensor_id"]) {
              out.validation.AddError(lpath + ".sensor_id", "Missing required 'sensor_id'.");
            } else {
              ReadOptionalScalar(item, "sensor_id", lpath, lcfg.sensor_id, out.validation);
            }
            ReadOptionalScalar(item, "name", lpath, lcfg.name, out.validation);
            ReadOptionalScalar(item, "model", lpath, lcfg.model, out.validation);
            ReadOptionalScalar(item, "scan_rate_hz", lpath, lcfg.scan_rate_hz, out.validation);
            ReadOptionalScalar(item, "min_range_m", lpath, lcfg.min_range_m, out.validation);
            ReadOptionalScalar(item, "max_range_m", lpath, lcfg.max_range_m, out.validation);
            ReadOptionalScalar(item, "range_noise_std_m", lpath,
                               lcfg.range_noise_std_m, out.validation);
            ReadOptionalScalar(item, "angle_noise_std_rad", lpath,
                               lcfg.angle_noise_std_rad, out.validation);
            std::string pt_ref_str;
            if (ReadOptionalScalar(item, "point_time_reference", lpath, pt_ref_str,
                                   out.validation)) {
              const std::string upper = ToUpperAscii(pt_ref_str);
              if (upper == "AUTO") {
                lcfg.point_time_reference = LidarPointTimeRef::kAuto;
              } else if (upper == "START" || upper == "FIRST" || upper == "SCAN_START") {
                lcfg.point_time_reference = LidarPointTimeRef::kScanStart;
              } else if (upper == "END" || upper == "LAST" || upper == "SCAN_END") {
                lcfg.point_time_reference = LidarPointTimeRef::kScanEnd;
              } else {
                out.validation.AddError(
                    lpath + ".point_time_reference",
                    "Invalid point_time_reference '" + pt_ref_str +
                        "'; expected one of {auto, start, end}.");
              }
            }

            if (const YAML::Node box = item["self_occlusion_box"]) {
              const std::string bpath = lpath + ".self_occlusion_box";
              if (!box.IsMap()) {
                out.validation.AddError(bpath, "Expected map for 'self_occlusion_box'.");
              } else {
                ReadOptionalScalar(box, "enabled", bpath,
                                   lcfg.self_occlusion_box.enabled, out.validation);
                if (box["min_bound"]) {
                  ParseVector3d(box["min_bound"], bpath + ".min_bound",
                                lcfg.self_occlusion_box.min_bound, out.validation);
                }
                if (box["max_bound"]) {
                  ParseVector3d(box["max_bound"], bpath + ".max_bound",
                                lcfg.self_occlusion_box.max_bound, out.validation);
                }
              }
            }

            if (item["extrinsic"]) {
              ParseExtrinsicNode(item["extrinsic"], lpath + ".extrinsic",
                                 lcfg.extrinsic, out.validation);
            } else {
              out.validation.AddError(lpath + ".extrinsic", "Missing required 'extrinsic' block.");
            }
            out.config.sensors.lidars.push_back(lcfg);
          }
        }
      } else {
        out.validation.AddError("sensors.lidars", "Missing required 'sensors.lidars' list.");
      }

      // 2c. Wheel Odometry (optional)
      if (const YAML::Node wheel = sensors["wheel_odom"]) {
        if (!wheel.IsMap()) {
          out.validation.AddError("sensors.wheel_odom", "Expected map for 'sensors.wheel_odom'.");
        } else {
          ReadOptionalScalar(wheel, "enabled", "sensors.wheel_odom",
                             out.config.sensors.wheel_odom.enabled, out.validation);
          ReadOptionalScalar(wheel, "sensor_id", "sensors.wheel_odom",
                             out.config.sensors.wheel_odom.sensor_id, out.validation);
          if (wheel["velocity_cov"]) {
            ParseMatrix3d(wheel["velocity_cov"], "sensors.wheel_odom.velocity_cov",
                          out.config.sensors.wheel_odom.velocity_cov, out.validation);
          }
          if (wheel["extrinsic"]) {
            ParseExtrinsicNode(wheel["extrinsic"], "sensors.wheel_odom.extrinsic",
                               out.config.sensors.wheel_odom.extrinsic, out.validation);
          }
        }
      }

      // 2d. GNSS (optional)
      if (const YAML::Node gnss = sensors["gnss"]) {
        if (!gnss.IsMap()) {
          out.validation.AddError("sensors.gnss", "Expected map for 'sensors.gnss'.");
        } else {
          ReadOptionalScalar(gnss, "enabled", "sensors.gnss",
                             out.config.sensors.gnss.enabled, out.validation);
          ReadOptionalScalar(gnss, "sensor_id", "sensors.gnss",
                             out.config.sensors.gnss.sensor_id, out.validation);
          ReadOptionalScalar(gnss, "frame_id", "sensors.gnss",
                             out.config.sensors.gnss.frame_id, out.validation);
          ReadOptionalScalar(gnss, "parent_frame", "sensors.gnss",
                             out.config.sensors.gnss.parent_frame, out.validation);
          ReadOptionalScalar(gnss, "time_offset_sec", "sensors.gnss",
                             out.config.sensors.gnss.time_offset_sec, out.validation);
          ReadOptionalScalar(gnss, "z_cov_scale", "sensors.gnss",
                             out.config.sensors.gnss.z_cov_scale, out.validation);
          ReadOptionalScalar(gnss, "max_hdop", "sensors.gnss",
                             out.config.sensors.gnss.max_hdop, out.validation);
          if (gnss["lever_arm_in_imu"]) {
            ParseVector3d(gnss["lever_arm_in_imu"], "sensors.gnss.lever_arm_in_imu",
                          out.config.sensors.gnss.lever_arm_in_imu, out.validation);
          }
        }
      }

      // 2e. Cameras (optional)
      if (const YAML::Node cams = sensors["cameras"]) {
        if (!cams.IsSequence()) {
          out.validation.AddError("sensors.cameras", "Expected list for 'sensors.cameras'.");
        } else {
          for (size_t i = 0; i < cams.size(); ++i) {
            const YAML::Node cnode = cams[i];
            const std::string cpath = "sensors.cameras[" + std::to_string(i) + "]";
            if (!cnode.IsMap()) {
              out.validation.AddError(cpath, "Expected map for camera entry.");
              continue;
            }
            CameraSensorConfig ccfg;
            ccfg.extrinsic.parent_frame = out.config.sensors.imu.frame_id;
            ReadOptionalScalar(cnode, "sensor_id", cpath, ccfg.sensor_id, out.validation);
            ReadOptionalScalar(cnode, "name", cpath, ccfg.name, out.validation);
            if (cnode["extrinsic"]) {
              ParseExtrinsicNode(cnode["extrinsic"], cpath + ".extrinsic",
                                 ccfg.extrinsic, out.validation);
            } else {
              out.validation.AddError(cpath + ".extrinsic", "Missing required 'extrinsic' block.");
            }
            out.config.sensors.cameras.push_back(ccfg);
          }
        }
      }
    }
  } else {
    out.validation.AddError("sensors", "Missing required 'sensors' section.");
  }

  // 3. Parse algorithm section
  if (const YAML::Node alg = merged_root["algorithm"]) {
    if (!alg.IsMap()) {
      out.validation.AddError("algorithm", "Expected 'algorithm' section to be a map.");
    } else {
      std::string mode_str;
      if (ReadOptionalScalar(alg, "mode", "algorithm", mode_str, out.validation)) {
        out.config.algorithm.mode = ParseSlamMode(mode_str);
      }

      if (const YAML::Node fe = alg["frontend"]) {
        if (!fe.IsMap()) {
          out.validation.AddError("algorithm.frontend", "Expected 'algorithm.frontend' map.");
        } else {
          auto& dst = out.config.algorithm.frontend;
          ReadOptionalScalar(fe, "slice_period_sec", "algorithm.frontend",
                             dst.slice_period_sec, out.validation);
          ReadOptionalScalar(fe, "latency_guard_sec", "algorithm.frontend",
                             dst.latency_guard_sec, out.validation);
          ReadOptionalScalar(fe, "sensor_offline_timeout_sec", "algorithm.frontend",
                             dst.sensor_offline_timeout_sec, out.validation);
          ReadOptionalScalar(fe, "ieskf_max_iterations", "algorithm.frontend",
                             dst.ieskf_max_iterations, out.validation);
          ReadOptionalScalar(fe, "ieskf_convergence_eps", "algorithm.frontend",
                             dst.ieskf_convergence_eps, out.validation);
          ReadOptionalScalar(fe, "estimate_lidar_extrinsics", "algorithm.frontend",
                             dst.estimate_lidar_extrinsics, out.validation);
          ReadOptionalScalar(fe, "ivox_resolution_m", "algorithm.frontend",
                             dst.ivox_resolution_m, out.validation);
          ReadOptionalScalar(fe, "ivox_max_voxels", "algorithm.frontend",
                             dst.ivox_max_voxels, out.validation);
          ReadOptionalScalar(fe, "degeneracy_eigenvalue_threshold", "algorithm.frontend",
                             dst.degeneracy_eigenvalue_threshold, out.validation);
        }
      }

      if (const YAML::Node be = alg["backend"]) {
        if (!be.IsMap()) {
          out.validation.AddError("algorithm.backend", "Expected 'algorithm.backend' map.");
        } else {
          auto& dst = out.config.algorithm.backend;
          ReadOptionalScalar(be, "keyframe_translation_m", "algorithm.backend",
                             dst.keyframe_translation_m, out.validation);
          ReadOptionalScalar(be, "keyframe_rotation_rad", "algorithm.backend",
                             dst.keyframe_rotation_rad, out.validation);
          ReadOptionalScalar(be, "submap_keyframe_count", "algorithm.backend",
                             dst.submap_keyframe_count, out.validation);
          ReadOptionalScalar(be, "enable_loop_closure", "algorithm.backend",
                             dst.enable_loop_closure, out.validation);
          ReadOptionalScalar(be, "enable_rtk_fusion", "algorithm.backend",
                             dst.enable_rtk_fusion, out.validation);
          ReadOptionalScalar(be, "enable_landmark_fusion", "algorithm.backend",
                             dst.enable_landmark_fusion, out.validation);
        }
      }

      if (const YAML::Node loc = alg["localization"]) {
        if (!loc.IsMap()) {
          out.validation.AddError("algorithm.localization",
                                  "Expected 'algorithm.localization' map.");
        } else {
          auto& dst = out.config.algorithm.localization;
          ReadOptionalScalar(loc, "correction_rate_hz", "algorithm.localization",
                             dst.correction_rate_hz, out.validation);
          ReadOptionalScalar(loc, "fixed_lag_window_size", "algorithm.localization",
                             dst.fixed_lag_window_size, out.validation);
          ReadOptionalScalar(loc, "local_map_extract_radius_m", "algorithm.localization",
                             dst.local_map_extract_radius_m, out.validation);
          ReadOptionalScalar(loc, "scan_to_map_truncation_dist_m", "algorithm.localization",
                             dst.scan_to_map_truncation_dist_m, out.validation);
          ReadOptionalScalar(loc, "max_translation_correction_speed_mps", "algorithm.localization",
                             dst.max_translation_correction_speed_mps, out.validation);
          ReadOptionalScalar(loc, "max_rotation_correction_speed_radps", "algorithm.localization",
                             dst.max_rotation_correction_speed_radps, out.validation);
          ReadOptionalScalar(loc, "correction_smoothing_alpha", "algorithm.localization",
                             dst.correction_smoothing_alpha, out.validation);
          ReadOptionalScalar(loc, "tracking_min_inlier_ratio", "algorithm.localization",
                             dst.tracking_min_inlier_ratio, out.validation);
          ReadOptionalScalar(loc, "lost_inlier_ratio_threshold", "algorithm.localization",
                             dst.lost_inlier_ratio_threshold, out.validation);
          ReadOptionalScalar(loc, "lost_consecutive_frames", "algorithm.localization",
                             dst.lost_consecutive_frames, out.validation);
          ReadOptionalScalar(loc, "reloc_descriptor_top_k", "algorithm.localization",
                             dst.reloc_descriptor_top_k, out.validation);
          ReadOptionalScalar(loc, "reloc_significance_ratio", "algorithm.localization",
                             dst.reloc_significance_ratio, out.validation);
        }
      }
    }
  } else {
    out.validation.AddError("algorithm", "Missing required 'algorithm' section.");
  }

  // Run physical & mathematical validator and merge any validation issues
  const ValidationResult phys_validation =
      ConfigValidator::Validate(out.config, quaternion_norm_tolerance);
  for (const auto& issue : phys_validation.issues) {
    out.validation.issues.push_back(issue);
  }

  // Normalize quaternions to machine precision only after unit-norm validation passes
  if (out.validation.ok()) {
    out.config.NormalizeQuaternions();
  }

  return out;
}

}  // namespace config
}  // namespace omnicarto
