#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto/frontend/continuous_deskewer.h"
#include "omnicarto/io/omap_io.h"
#include "omnicarto/map_builder.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto_ros2 {

enum class ExtrinsicSource {
  kYaml = 0,      // Pure YAML extrinsics (default; ignores /tf_static)
  kAuto = 1,      // Prefer /tf_static when present (strict validation), fall back to YAML if missing
  kTfStatic = 2,  // Require valid /tf_static for all enabled sensors; fail if missing or invalid
};

ExtrinsicSource ParseExtrinsicSource(const std::string& raw);
const char* ExtrinsicSourceToString(ExtrinsicSource src) noexcept;

struct LidarTopicBinding {
  uint16_t sensor_id{0};
  std::string topic{"/lidar_0/points"};
  std::string msg_type{"PointCloud2"};  // "PointCloud2" or "LivoxCustomMsg"
};

struct Ros2TopicBindings {
  std::string map_frame{"map"};
  std::string odom_frame{"odom"};
  std::string base_frame{"base_link"};
  bool publish_odom_tf{true};
  double global_map_publish_period_sec{2.0};
  ExtrinsicSource extrinsic_source{ExtrinsicSource::kYaml};
  double tf_lookup_timeout_sec{2.0};
  double max_extrinsic_translation_m{20.0};

  std::string imu_topic{"/imu/data"};
  std::string wheel_odom_topic{"/wheel/odom"};
  std::string gnss_topic{"/rtk/fix"};
  std::string landmark_topic{"/landmarks/observations"};
  std::string initial_pose_topic{"/initialpose"};
  std::vector<LidarTopicBinding> lidar_topics;
};

// Parses the optional `ros2:` section from a YAML file and populates defaults for all configured
// LiDAR channels in `sys_cfg`.
Ros2TopicBindings ParseRos2TopicBindings(const std::string& yaml_path,
                                         const omnicarto::config::SystemConfig& sys_cfg);

// Timestamp & Pose conversions
omnicarto::common::Timestamp RosTimeToTimestampNs(const builtin_interfaces::msg::Time& stamp) noexcept;
builtin_interfaces::msg::Time TimestampNsToRosTime(omnicarto::common::Timestamp ts_ns) noexcept;

omnicarto::common::Pose3d RosPoseToPose3d(const geometry_msgs::msg::Pose& msg);
geometry_msgs::msg::Pose Pose3dToRosPose(const omnicarto::common::Pose3d& pose);

geometry_msgs::msg::TransformStamped MakeTransformStamped(
    omnicarto::common::Timestamp ts_ns,
    const std::string& parent_frame,
    const std::string& child_frame,
    const omnicarto::common::Pose3d& T_parent_child);

// Sensor message -> OmniCarto core type conversions
omnicarto::sensor::PointCloudPacket ConvertPointCloud2ToPacket(
    const sensor_msgs::msg::PointCloud2& msg,
    uint16_t sensor_id,
    omnicarto::config::LidarPointTimeRef time_ref = omnicarto::config::LidarPointTimeRef::kAuto);

// Decodes CDR-serialized `livox_ros_driver2/msg/CustomMsg` without requiring compile-time Livox SDK!
bool ConvertLivoxCustomMsgCdrToPacket(
    const rclcpp::SerializedMessage& serialized_msg,
    uint16_t sensor_id,
    omnicarto::sensor::PointCloudPacket& out_packet);

omnicarto::sensor::ImuData ConvertImuMsg(const sensor_msgs::msg::Imu& msg, uint16_t sensor_id = 0);

omnicarto::sensor::WheelOdomData ConvertOdometryToWheelOdom(
    const nav_msgs::msg::Odometry& msg,
    uint16_t sensor_id = 0);

omnicarto::sensor::GnssData ConvertNavSatFixToGnss(
    const sensor_msgs::msg::NavSatFix& msg,
    uint16_t sensor_id = 0);

std::vector<omnicarto::sensor::LandmarkObservation> ConvertMarkerArrayToLandmarks(
    const visualization_msgs::msg::MarkerArray& msg);

// Core outputs -> ROS2 visualization & navigation messages
nav_msgs::msg::Odometry MakeOdometryMsg(const omnicarto::SystemStateSnapshot& snap,
                                        const std::string& header_frame,
                                        const std::string& child_frame,
                                        const omnicarto::common::Pose3d& pose);

sensor_msgs::msg::PointCloud2 MakePointCloud2FromDeskewed(
    const omnicarto::frontend::DeskewedPointCloud& cloud,
    const std::string& frame_id);

// Packs multi-LiDAR packets transformed into `frame_id` with `x,y,z,intensity,sensor_id(UINT8)`.
sensor_msgs::msg::PointCloud2 MakeMultiLidarPointCloud2(
    omnicarto::common::Timestamp ts_ns,
    const std::string& frame_id,
    const std::vector<std::pair<omnicarto::common::Pose3d, omnicarto::sensor::PointCloudPacket>>&
        transformed_packets);

sensor_msgs::msg::PointCloud2 MakePointCloud2FromOmap(
    const omnicarto::io::OmapData& omap,
    const std::string& frame_id,
    double voxel_leaf_m = 0.35);

// Builds `/omnicarto/health_diagnostics` MarkerArray:
//   - Red/Orange arrows along detected degenerate eigenvectors (or green sphere when healthy)
//   - Floating HUD status text showing mode, tracking state, inlier ratio, RMSE, and RTK status
visualization_msgs::msg::MarkerArray MakeHealthDiagnosticMarkers(
    const omnicarto::SystemStateSnapshot& snap,
    const std::string& map_frame,
    bool rtk_fix_active);

}  // namespace omnicarto_ros2
