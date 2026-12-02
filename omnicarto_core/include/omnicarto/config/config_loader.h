#pragma once

#include <string>

#include <yaml-cpp/yaml.h>

#include "omnicarto/config/config_types.h"
#include "omnicarto/config/config_validator.h"

namespace omnicarto {
namespace config {

struct alignas(16) ConfigLoadResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  SystemConfig config{};
  ValidationResult validation{};

  bool ok() const noexcept { return validation.ok(); }
};

// Hierarchical declarative YAML configuration loader & schema parser.
// Loads in strict order:
//   Layer 1 (Base)    : platform_profile.yaml (kinematic priors & platform defaults)
//   Layer 2 (Overlay) : sensor_rig.yaml       (calibration extrinsics, covariances, sensor list)
//   Layer 3 (Overlay) : algorithm_preset.yaml (SLAM mode, frontend/backend hyperparameters)
//
// Thread-safety: Thread-safe (stateless loader).
class ConfigLoader {
 public:
  // Deep-merges `override_node` onto `base_node` without mutating either input node:
  // - Map + Map: recursively merges keys (override_node wins on leaf collisions).
  // - Scalar / Sequence: override_node replaces base_node.
  static YAML::Node MergeYamlNodes(const YAML::Node& base_node,
                                   const YAML::Node& override_node);

  // Loads and deep-merges the 3 YAML files in order, parses SystemConfig, and runs ConfigValidator.
  static ConfigLoadResult LoadFromFiles(
      const std::string& platform_profile_path,
      const std::string& sensor_rig_path,
      const std::string& algorithm_preset_path,
      double quaternion_norm_tolerance = ConfigValidator::kDefaultQuaternionNormTolerance);

  // In-memory YAML string overload (identical 3-layer merge & validation pipeline).
  static ConfigLoadResult LoadFromYamlStrings(
      const std::string& platform_profile_yaml,
      const std::string& sensor_rig_yaml,
      const std::string& algorithm_preset_yaml,
      double quaternion_norm_tolerance = ConfigValidator::kDefaultQuaternionNormTolerance);

  // Loads and validates a single self-contained YAML file (containing platform, sensors, algorithm).
  static ConfigLoadResult LoadFromSingleFile(
      const std::string& yaml_path,
      double quaternion_norm_tolerance = ConfigValidator::kDefaultQuaternionNormTolerance);

  // Parses an already-merged root YAML::Node and runs ConfigValidator.
  static ConfigLoadResult ParseAndValidate(
      const YAML::Node& merged_root,
      double quaternion_norm_tolerance = ConfigValidator::kDefaultQuaternionNormTolerance);
};

}  // namespace config
}  // namespace omnicarto
