#pragma once

#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/buffer_core.h>

#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto_ros2/ros_conversions.h"

namespace omnicarto_ros2 {

// Exception thrown when a `/tf_static` extrinsic is invalid (NaN/Inf, non-unit quaternion,
// out-of-range translation) or missing in strict `ExtrinsicSource::kTfStatic` mode.
class ExtrinsicValidationError final : public std::runtime_error {
 public:
  explicit ExtrinsicValidationError(const std::string& msg) : std::runtime_error(msg) {}
};

struct ResolvedExtrinsicsResult {
  // Transform from IMU frame to ROS base_frame (T_imu_base). Identity when `base_frame == imu_frame`
  // or when not found in `kAuto` / `kYaml` modes.
  omnicarto::common::Pose3d T_imu_base{omnicarto::common::Pose3d::Identity()};
  size_t resolved_from_tf{0};
  size_t fallback_to_yaml{0};
  std::vector<std::string> warnings;
};

// Strips any leading '/' so TF2 frame names match canonical ROS 2 frame IDs.
std::string NormalizeTfFrameId(const std::string& frame_id);

// Validates a ROS 2 TransformStamped (finite translation/rotation, quaternion norm in [0.99, 1.01],
// translation norm <= max_translation_m) and converts it to a normalized `omnicarto::common::Pose3d`.
// Throws `ExtrinsicValidationError` if any check fails.
omnicarto::common::Pose3d ValidateAndConvertTransform(
    const geometry_msgs::msg::TransformStamped& tf_msg,
    double max_translation_m = 20.0);

// Returns the list of (parent_frame, child_frame) pairs that `ResolveExtrinsicsFromTfBuffer`
// will query for the given `sys_cfg` and `base_frame`.
std::vector<std::pair<std::string, std::string>> CollectRequiredExtrinsicFramePairs(
    const omnicarto::config::SystemConfig& sys_cfg,
    const std::string& base_frame);

// Resolves sensor extrinsics from `tf_buffer` into `in_out_sys_cfg` according to `source`:
//   - `kYaml`     : no-op (returns Identity `T_imu_base`).
//   - `kAuto`     : if a transform exists in `tf_buffer`, strictly validates it (throws
//                   `ExtrinsicValidationError` if invalid!) and overrides `in_out_sys_cfg`;
//                   if missing, keeps the YAML value and records a warning.
//   - `kTfStatic` : requires every enabled sensor transform (and `imu -> base_frame` if distinct)
//                   to exist in `tf_buffer` and pass strict validation; throws
//                   `ExtrinsicValidationError` on any missing or invalid transform.
//
// Also runs `omnicarto::config::ConfigValidator::Validate(in_out_sys_cfg)` after applying overrides.
// Thread-safety: Stateless / Thread-safe (reads `tf_buffer` which is internally synchronized).
ResolvedExtrinsicsResult ResolveExtrinsicsFromTfBuffer(
    const tf2::BufferCore& tf_buffer,
    ExtrinsicSource source,
    const std::string& base_frame,
    double max_translation_m,
    omnicarto::config::SystemConfig& in_out_sys_cfg);

}  // namespace omnicarto_ros2
