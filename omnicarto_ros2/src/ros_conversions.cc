#include "omnicarto_ros2/ros_conversions.h"
#include "omnicarto_ros2/livox_cdr_decoder.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <sstream>
#include <unordered_map>

#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <yaml-cpp/yaml.h>

namespace omnicarto_ros2 {

namespace {

float ReadScalarAsFloat(const uint8_t* ptr, uint8_t datatype) noexcept {
  switch (datatype) {
    case sensor_msgs::msg::PointField::FLOAT32: {
      float v = 0.0f;
      std::memcpy(&v, ptr, sizeof(float));
      return v;
    }
    case sensor_msgs::msg::PointField::FLOAT64: {
      double v = 0.0;
      std::memcpy(&v, ptr, sizeof(double));
      return static_cast<float>(v);
    }
    case sensor_msgs::msg::PointField::UINT8:
      return static_cast<float>(*ptr);
    case sensor_msgs::msg::PointField::UINT16: {
      uint16_t v = 0;
      std::memcpy(&v, ptr, sizeof(uint16_t));
      return static_cast<float>(v);
    }
    case sensor_msgs::msg::PointField::UINT32: {
      uint32_t v = 0;
      std::memcpy(&v, ptr, sizeof(uint32_t));
      return static_cast<float>(v);
    }
    default:
      return 0.0f;
  }
}

uint16_t ReadScalarAsU16(const uint8_t* ptr, uint8_t datatype) noexcept {
  switch (datatype) {
    case sensor_msgs::msg::PointField::UINT8:
      return static_cast<uint16_t>(*ptr);
    case sensor_msgs::msg::PointField::UINT16: {
      uint16_t v = 0;
      std::memcpy(&v, ptr, sizeof(uint16_t));
      return v;
    }
    case sensor_msgs::msg::PointField::INT16: {
      int16_t v = 0;
      std::memcpy(&v, ptr, sizeof(int16_t));
      return static_cast<uint16_t>(std::max<int16_t>(0, v));
    }
    case sensor_msgs::msg::PointField::UINT32: {
      uint32_t v = 0;
      std::memcpy(&v, ptr, sizeof(uint32_t));
      return static_cast<uint16_t>(std::min<uint32_t>(65535u, v));
    }
    default:
      return 0;
  }
}

// Reads per-point timestamp (absolute or relative to `header_ts_ns`) across Ouster/Velodyne/Hesai/Livox.
omnicarto::common::Timestamp ReadPointTimestampNs(
    const uint8_t* ptr,
    uint8_t datatype,
    const std::string& field_name,
    omnicarto::common::Timestamp header_ts_ns) noexcept {
  if (datatype == sensor_msgs::msg::PointField::UINT32) {
    // Ouster `t` or Livox `offset_time` in nanoseconds relative to header stamp
    uint32_t offset_ns = 0;
    std::memcpy(&offset_ns, ptr, sizeof(uint32_t));
    return omnicarto::common::SafeAddTimestamp(
        header_ts_ns, static_cast<omnicarto::common::Timestamp>(offset_ns));
  }
  // In ROS2 Iron/Jazzy PCL2 extensions, INT64=9 and UINT64=10 (Humble PointField stops at FLOAT64=8).
  constexpr uint8_t kPointFieldInt64 = 9;
  constexpr uint8_t kPointFieldUint64 = 10;
  if (datatype == kPointFieldInt64 || datatype == kPointFieldUint64) {
    uint64_t raw_u64 = 0;
    std::memcpy(&raw_u64, ptr, sizeof(uint64_t));
    if (raw_u64 > 10'000'000'000ULL) {
      return static_cast<omnicarto::common::Timestamp>(raw_u64);
    }
    return omnicarto::common::SafeAddTimestamp(
        header_ts_ns, static_cast<omnicarto::common::Timestamp>(raw_u64));
  }
  if (datatype == sensor_msgs::msg::PointField::FLOAT32) {
    float dt_sec = 0.0f;
    std::memcpy(&dt_sec, ptr, sizeof(float));
    if (!std::isfinite(dt_sec)) {
      return header_ts_ns;
    }
    // Livox float offset_time can be in nanoseconds if > 1000
    if (field_name == "offset_time" && dt_sec > 1000.0f) {
      return omnicarto::common::SafeAddTimestamp(
          header_ts_ns, static_cast<omnicarto::common::Timestamp>(std::llround(dt_sec)));
    }
    return omnicarto::common::SafeAddTimestamp(
        header_ts_ns, omnicarto::common::SecondsToTimestamp(static_cast<double>(dt_sec)));
  }
  if (datatype == sensor_msgs::msg::PointField::FLOAT64) {
    double ts_val = 0.0;
    std::memcpy(&ts_val, ptr, sizeof(double));
    if (!std::isfinite(ts_val)) {
      return header_ts_ns;
    }
    // Hesai/RoboSense `timestamp` is often absolute Unix epoch seconds (> 1e6), whereas Velodyne
    // `time` is relative offset seconds (< 10.0)
    if (ts_val > 1.0e5 || (header_ts_ns == 0 && ts_val >= 0.0)) {
      return omnicarto::common::SecondsToTimestamp(ts_val);
    }
    return omnicarto::common::SafeAddTimestamp(
        header_ts_ns, omnicarto::common::SecondsToTimestamp(ts_val));
  }
  return header_ts_ns;
}

}  // namespace

ExtrinsicSource ParseExtrinsicSource(const std::string& raw) {
  std::string lower = raw;
  std::transform(lower.begin(), lower.end(), lower.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (lower == "tf_static" || lower == "tf") {
    return ExtrinsicSource::kTfStatic;
  }
  if (lower == "auto" || lower == "tf_static_with_yaml_fallback") {
    return ExtrinsicSource::kAuto;
  }
  if (lower.empty() || lower == "yaml") {
    return ExtrinsicSource::kYaml;
  }
  throw std::invalid_argument(
      "Invalid ros2.extrinsic_source '" + raw +
      "' (expected one of: 'yaml', 'auto', 'tf_static').");
}

const char* ExtrinsicSourceToString(ExtrinsicSource src) noexcept {
  switch (src) {
    case ExtrinsicSource::kYaml:
      return "yaml";
    case ExtrinsicSource::kAuto:
      return "auto";
    case ExtrinsicSource::kTfStatic:
      return "tf_static";
  }
  return "yaml";
}

Ros2TopicBindings ParseRos2TopicBindings(const std::string& yaml_path,
                                         const omnicarto::config::SystemConfig& sys_cfg) {
  Ros2TopicBindings out;
  out.base_frame = sys_cfg.platform.base_frame_id;

  if (!yaml_path.empty() && std::filesystem::exists(yaml_path)) {
    try {
      const YAML::Node root = YAML::LoadFile(yaml_path);
      if (const YAML::Node r2 = root["ros2"]) {
        if (r2["map_frame"]) {
          out.map_frame = r2["map_frame"].as<std::string>();
        }
        if (r2["odom_frame"]) {
          out.odom_frame = r2["odom_frame"].as<std::string>();
        }
        if (r2["base_frame"]) {
          out.base_frame = r2["base_frame"].as<std::string>();
        }
        if (r2["publish_odom_tf"]) {
          out.publish_odom_tf = r2["publish_odom_tf"].as<bool>();
        }
        if (r2["global_map_publish_period_sec"]) {
          out.global_map_publish_period_sec = r2["global_map_publish_period_sec"].as<double>();
        }
        if (r2["extrinsic_source"]) {
          out.extrinsic_source = ParseExtrinsicSource(r2["extrinsic_source"].as<std::string>());
        }
        if (r2["tf_lookup_timeout_sec"]) {
          out.tf_lookup_timeout_sec = r2["tf_lookup_timeout_sec"].as<double>();
        }
        if (r2["max_extrinsic_translation_m"]) {
          out.max_extrinsic_translation_m = r2["max_extrinsic_translation_m"].as<double>();
        }
        if (r2["imu_topic"]) {
          out.imu_topic = r2["imu_topic"].as<std::string>();
        }
        if (r2["wheel_odom_topic"]) {
          out.wheel_odom_topic = r2["wheel_odom_topic"].as<std::string>();
        }
        if (r2["gnss_topic"]) {
          out.gnss_topic = r2["gnss_topic"].as<std::string>();
        }
        if (r2["landmark_topic"]) {
          out.landmark_topic = r2["landmark_topic"].as<std::string>();
        }
        if (r2["initial_pose_topic"]) {
          out.initial_pose_topic = r2["initial_pose_topic"].as<std::string>();
        }
        if (const YAML::Node lt = r2["lidar_topics"]; lt && lt.IsSequence()) {
          for (const auto& item : lt) {
            LidarTopicBinding b;
            b.sensor_id = static_cast<uint16_t>(item["sensor_id"].as<int>(0));
            b.topic = item["topic"].as<std::string>("/lidar_" + std::to_string(b.sensor_id) + "/points");
            if (item["msg_type"]) {
              b.msg_type = item["msg_type"].as<std::string>();
            }
            out.lidar_topics.push_back(std::move(b));
          }
        }
      }
    } catch (const std::invalid_argument&) {
      throw;
    } catch (const std::exception&) {
      // Fall back to default bindings generated from SystemConfig::sensors::lidars below
    }
  }

  // Auto-populate topic bindings for any LiDAR configured in `sys_cfg` not explicitly listed
  for (const auto& lcfg : sys_cfg.sensors.lidars) {
    const uint16_t sid = static_cast<uint16_t>(lcfg.sensor_id);
    const bool exists = std::any_of(
        out.lidar_topics.begin(), out.lidar_topics.end(),
        [sid](const LidarTopicBinding& b) { return b.sensor_id == sid; });
    if (!exists) {
      LidarTopicBinding b;
      b.sensor_id = sid;
      b.topic = "/" + lcfg.name + "/points";
      b.msg_type = "PointCloud2";
      out.lidar_topics.push_back(std::move(b));
    }
  }

  return out;
}

omnicarto::common::Timestamp RosTimeToTimestampNs(
    const builtin_interfaces::msg::Time& stamp) noexcept {
  return static_cast<omnicarto::common::Timestamp>(stamp.sec) *
             omnicarto::common::kNanosecondsPerSecond +
         static_cast<omnicarto::common::Timestamp>(stamp.nanosec);
}

builtin_interfaces::msg::Time TimestampNsToRosTime(
    omnicarto::common::Timestamp ts_ns) noexcept {
  builtin_interfaces::msg::Time t;
  const omnicarto::common::Timestamp clamped = std::max<omnicarto::common::Timestamp>(0, ts_ns);
  t.sec = static_cast<int32_t>(clamped / omnicarto::common::kNanosecondsPerSecond);
  t.nanosec = static_cast<uint32_t>(clamped % omnicarto::common::kNanosecondsPerSecond);
  return t;
}

omnicarto::common::Pose3d RosPoseToPose3d(const geometry_msgs::msg::Pose& msg) {
  const Eigen::Quaterniond q(msg.orientation.w, msg.orientation.x,
                             msg.orientation.y, msg.orientation.z);
  const Eigen::Vector3d p(msg.position.x, msg.position.y, msg.position.z);
  return omnicarto::common::Pose3d(q, p);
}

geometry_msgs::msg::Pose Pose3dToRosPose(const omnicarto::common::Pose3d& pose) {
  geometry_msgs::msg::Pose msg;
  const Eigen::Quaterniond q = omnicarto::common::NormalizeQuaternionSafe(pose.rotation);
  msg.orientation.w = q.w();
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  msg.position.x = pose.translation.x();
  msg.position.y = pose.translation.y();
  msg.position.z = pose.translation.z();
  return msg;
}

geometry_msgs::msg::TransformStamped MakeTransformStamped(
    omnicarto::common::Timestamp ts_ns,
    const std::string& parent_frame,
    const std::string& child_frame,
    const omnicarto::common::Pose3d& T_parent_child) {
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = TimestampNsToRosTime(ts_ns);
  tf.header.frame_id = parent_frame;
  tf.child_frame_id = child_frame;
  const Eigen::Quaterniond q = omnicarto::common::NormalizeQuaternionSafe(T_parent_child.rotation);
  tf.transform.rotation.w = q.w();
  tf.transform.rotation.x = q.x();
  tf.transform.rotation.y = q.y();
  tf.transform.rotation.z = q.z();
  tf.transform.translation.x = T_parent_child.translation.x();
  tf.transform.translation.y = T_parent_child.translation.y();
  tf.transform.translation.z = T_parent_child.translation.z();
  return tf;
}

omnicarto::sensor::PointCloudPacket ConvertPointCloud2ToPacket(
    const sensor_msgs::msg::PointCloud2& msg,
    uint16_t sensor_id,
    omnicarto::config::LidarPointTimeRef time_ref) {
  omnicarto::sensor::PointCloudPacket pkt;
  const omnicarto::common::Timestamp header_ts_ns = RosTimeToTimestampNs(msg.header.stamp);
  pkt.timestamp_ns = header_ts_ns;
  pkt.sensor_id = sensor_id;
  pkt.frame_id = msg.header.frame_id;

  const size_t num_pts = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
  if (num_pts == 0 || msg.point_step == 0 || msg.data.size() < num_pts * msg.point_step) {
    return pkt;
  }

  int off_x = -1, off_y = -1, off_z = -1, off_inten = -1, off_ring = -1, off_time = -1;
  uint8_t dt_x = 0, dt_y = 0, dt_z = 0, dt_inten = 0, dt_ring = 0, dt_time = 0;
  std::string time_field_name;

  for (const auto& f : msg.fields) {
    if (f.name == "x") {
      off_x = static_cast<int>(f.offset);
      dt_x = f.datatype;
    } else if (f.name == "y") {
      off_y = static_cast<int>(f.offset);
      dt_y = f.datatype;
    } else if (f.name == "z") {
      off_z = static_cast<int>(f.offset);
      dt_z = f.datatype;
    } else if (f.name == "intensity" || f.name == "reflectivity") {
      off_inten = static_cast<int>(f.offset);
      dt_inten = f.datatype;
    } else if (f.name == "ring" || f.name == "line") {
      off_ring = static_cast<int>(f.offset);
      dt_ring = f.datatype;
    } else if (f.name == "t" || f.name == "time" || f.name == "timestamp" ||
               f.name == "offset_time") {
      off_time = static_cast<int>(f.offset);
      dt_time = f.datatype;
      time_field_name = f.name;
    }
  }

  if (off_x < 0 || off_y < 0 || off_z < 0) {
    return pkt;
  }

  pkt.Reserve(num_pts);
  omnicarto::common::Timestamp min_pt_ts = std::numeric_limits<omnicarto::common::Timestamp>::max();
  omnicarto::common::Timestamp max_pt_ts = std::numeric_limits<omnicarto::common::Timestamp>::min();

  for (size_t i = 0; i < num_pts; ++i) {
    const uint8_t* base = msg.data.data() + i * static_cast<size_t>(msg.point_step);
    omnicarto::sensor::UnifiedPoint pt;
    pt.x = ReadScalarAsFloat(base + off_x, dt_x);
    pt.y = ReadScalarAsFloat(base + off_y, dt_y);
    pt.z = ReadScalarAsFloat(base + off_z, dt_z);
    pt.intensity = (off_inten >= 0) ? ReadScalarAsFloat(base + off_inten, dt_inten) : 100.0f;
    pt.ring = (off_ring >= 0) ? ReadScalarAsU16(base + off_ring, dt_ring) : 0;
    pt.sensor_id = sensor_id;
    pt.timestamp_ns = (off_time >= 0)
                          ? ReadPointTimestampNs(base + off_time, dt_time, time_field_name,
                                                 header_ts_ns)
                          : header_ts_ns;
    pt.flags = omnicarto::sensor::kPointFlagValid;
    if (pt.IsFinite()) {
      min_pt_ts = std::min(min_pt_ts, pt.timestamp_ns);
      max_pt_ts = std::max(max_pt_ts, pt.timestamp_ns);
      pkt.points.push_back(pt);
    }
  }

  if (!pkt.points.empty()) {
    if (time_ref == omnicarto::config::LidarPointTimeRef::kScanEnd && off_time >= 0) {
      // If the driver emits positive relative offsets [0, scan_dur] while header.stamp marks
      // scan-end, shift all points by -(max_pt_ts - header_ts_ns) so last point aligns to header.
      const omnicarto::common::Timestamp span_above_header = max_pt_ts - header_ts_ns;
      if (span_above_header > 0 && span_above_header <= 2'000'000'000LL &&
          min_pt_ts >= header_ts_ns - 1'000'000LL) {
        for (auto& pt : pkt.points) {
          pt.timestamp_ns = omnicarto::common::SafeAddTimestamp(pt.timestamp_ns, -span_above_header);
        }
        max_pt_ts = header_ts_ns;
      }
      pkt.timestamp_ns = std::max(header_ts_ns, max_pt_ts);
    } else {
      pkt.timestamp_ns = std::max(header_ts_ns, max_pt_ts);
    }
  }
  return pkt;
}

bool ConvertLivoxCustomMsgCdrToPacket(const rclcpp::SerializedMessage& serialized_msg,
                                      uint16_t sensor_id,
                                      omnicarto::sensor::PointCloudPacket& out_packet) {
  const auto& rcl_msg = serialized_msg.get_rcl_serialized_message();
  return DecodeLivoxCustomMsgCdr(rcl_msg.buffer, rcl_msg.buffer_length, sensor_id, out_packet) ==
         LivoxCdrDecodeStatus::kOk;
}

omnicarto::sensor::ImuData ConvertImuMsg(const sensor_msgs::msg::Imu& msg, uint16_t sensor_id) {
  omnicarto::sensor::ImuData imu;
  imu.timestamp_ns = RosTimeToTimestampNs(msg.header.stamp);
  imu.sensor_id = sensor_id;
  imu.linear_acceleration = Eigen::Vector3d(
      msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z);
  imu.angular_velocity = Eigen::Vector3d(
      msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z);
  if (msg.orientation_covariance[0] >= 0.0) {
    imu.orientation = omnicarto::common::NormalizeQuaternionSafe(
        Eigen::Quaterniond(msg.orientation.w, msg.orientation.x,
                           msg.orientation.y, msg.orientation.z));
    imu.has_orientation = true;
  }
  return imu;
}

omnicarto::sensor::WheelOdomData ConvertOdometryToWheelOdom(
    const nav_msgs::msg::Odometry& msg,
    uint16_t sensor_id) {
  omnicarto::sensor::WheelOdomData wodom;
  wodom.timestamp_ns = RosTimeToTimestampNs(msg.header.stamp);
  wodom.sensor_id = sensor_id;
  wodom.linear_velocity = Eigen::Vector3d(
      msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z);
  wodom.angular_velocity = Eigen::Vector3d(
      msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z);
  wodom.pose = RosPoseToPose3d(msg.pose.pose);
  wodom.has_pose = true;
  return wodom;
}

omnicarto::sensor::GnssData ConvertNavSatFixToGnss(const sensor_msgs::msg::NavSatFix& msg,
                                                   uint16_t sensor_id) {
  omnicarto::sensor::GnssData g;
  g.timestamp_ns = RosTimeToTimestampNs(msg.header.stamp);
  g.sensor_id = sensor_id;
  g.lla = Eigen::Vector3d(msg.latitude, msg.longitude, msg.altitude);

  if (msg.status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
    g.status = omnicarto::sensor::GnssStatus::kNoFix;
  } else if (msg.status.status >= sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX) {
    g.status = omnicarto::sensor::GnssStatus::kRtkFix;
  } else {
    g.status = omnicarto::sensor::GnssStatus::kSingle;
  }

  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      const double v = msg.position_covariance[static_cast<size_t>(r * 3 + c)];
      if (std::isfinite(v) && v > 0.0) {
        g.position_covariance(r, c) = v;
      }
    }
  }
  g.hdop = std::max(0.5, std::sqrt(g.position_covariance(0, 0) + g.position_covariance(1, 1)) * 10.0);
  g.num_satellites = 12;
  return g;
}

std::vector<omnicarto::sensor::LandmarkObservation> ConvertMarkerArrayToLandmarks(
    const visualization_msgs::msg::MarkerArray& msg) {
  std::vector<omnicarto::sensor::LandmarkObservation> out;
  for (const auto& m : msg.markers) {
    const omnicarto::common::Timestamp ts = RosTimeToTimestampNs(m.header.stamp);
    if (m.ns == "landmark_6d" || m.type == visualization_msgs::msg::Marker::CUBE) {
      out.push_back(omnicarto::sensor::LandmarkObservation::Make6DoF(
          ts, 0, m.id, RosPoseToPose3d(m.pose)));
    } else {
      const Eigen::Vector3d pos(m.pose.position.x, m.pose.position.y, m.pose.position.z);
      out.push_back(omnicarto::sensor::LandmarkObservation::Make3DoF(ts, 0, m.id, pos));
    }
  }
  return out;
}

nav_msgs::msg::Odometry MakeOdometryMsg(const omnicarto::SystemStateSnapshot& snap,
                                        const std::string& header_frame,
                                        const std::string& child_frame,
                                        const omnicarto::common::Pose3d& pose) {
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = TimestampNsToRosTime(snap.timestamp_ns);
  odom.header.frame_id = header_frame;
  odom.child_frame_id = child_frame;
  odom.pose.pose = Pose3dToRosPose(pose);
  odom.twist.twist.linear.x = snap.velocity_map.x();
  odom.twist.twist.linear.y = snap.velocity_map.y();
  odom.twist.twist.linear.z = snap.velocity_map.z();
  return odom;
}

namespace {

sensor_msgs::msg::PointCloud2 PackXyzIntensityCloud(
    omnicarto::common::Timestamp ts_ns,
    const std::string& frame_id,
    const std::vector<Eigen::Vector4f>& xyzi) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = TimestampNsToRosTime(ts_ns);
  cloud.header.frame_id = frame_id;
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(xyzi.size());
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.point_step = 16;
  cloud.row_step = cloud.point_step * cloud.width;

  const char* names[4] = {"x", "y", "z", "intensity"};
  cloud.fields.resize(4);
  for (int i = 0; i < 4; ++i) {
    cloud.fields[static_cast<size_t>(i)].name = names[i];
    cloud.fields[static_cast<size_t>(i)].offset = static_cast<uint32_t>(i * 4);
    cloud.fields[static_cast<size_t>(i)].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[static_cast<size_t>(i)].count = 1;
  }

  cloud.data.resize(static_cast<size_t>(cloud.row_step));
  if (!xyzi.empty()) {
    std::memcpy(cloud.data.data(), xyzi.data(), cloud.data.size());
  }
  return cloud;
}

struct PackedXyzISensorPoint {
  float x;
  float y;
  float z;
  float intensity;
  uint8_t sensor_id;
  uint8_t pad[3]{0, 0, 0};
};
static_assert(sizeof(PackedXyzISensorPoint) == 20, "PackedXyzISensorPoint must be 20 bytes");

sensor_msgs::msg::PointCloud2 PackXyzIntensitySensorCloud(
    omnicarto::common::Timestamp ts_ns,
    const std::string& frame_id,
    const std::vector<PackedXyzISensorPoint>& pts) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = TimestampNsToRosTime(ts_ns);
  cloud.header.frame_id = frame_id;
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(pts.size());
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.point_step = sizeof(PackedXyzISensorPoint);
  cloud.row_step = cloud.point_step * cloud.width;

  cloud.fields.resize(5);
  const char* float_names[4] = {"x", "y", "z", "intensity"};
  for (int i = 0; i < 4; ++i) {
    cloud.fields[static_cast<size_t>(i)].name = float_names[i];
    cloud.fields[static_cast<size_t>(i)].offset = static_cast<uint32_t>(i * 4);
    cloud.fields[static_cast<size_t>(i)].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[static_cast<size_t>(i)].count = 1;
  }
  cloud.fields[4].name = "sensor_id";
  cloud.fields[4].offset = 16;
  cloud.fields[4].datatype = sensor_msgs::msg::PointField::UINT8;
  cloud.fields[4].count = 1;

  cloud.data.resize(static_cast<size_t>(cloud.row_step));
  if (!pts.empty()) {
    std::memcpy(cloud.data.data(), pts.data(), cloud.data.size());
  }
  return cloud;
}

}  // namespace

sensor_msgs::msg::PointCloud2 MakePointCloud2FromDeskewed(
    const omnicarto::frontend::DeskewedPointCloud& cloud,
    const std::string& frame_id) {
  std::vector<PackedXyzISensorPoint> pts;
  pts.reserve(cloud.points.size());
  for (const auto& pt : cloud.points) {
    pts.push_back(PackedXyzISensorPoint{
        static_cast<float>(pt.position.x()),
        static_cast<float>(pt.position.y()),
        static_cast<float>(pt.position.z()),
        pt.intensity,
        static_cast<uint8_t>(pt.sensor_id & 0xFFu),
        {0, 0, 0},
    });
  }
  return PackXyzIntensitySensorCloud(cloud.reference_timestamp_ns, frame_id, pts);
}

sensor_msgs::msg::PointCloud2 MakeMultiLidarPointCloud2(
    omnicarto::common::Timestamp ts_ns,
    const std::string& frame_id,
    const std::vector<std::pair<omnicarto::common::Pose3d, omnicarto::sensor::PointCloudPacket>>&
        transformed_packets) {
  size_t total = 0;
  for (const auto& kv : transformed_packets) {
    total += kv.second.points.size();
  }
  std::vector<PackedXyzISensorPoint> pts;
  pts.reserve(total);
  for (const auto& [T_base_lidar, pkt] : transformed_packets) {
    const Eigen::Matrix3f R = T_base_lidar.RotationMatrix().cast<float>();
    const Eigen::Vector3f t = T_base_lidar.translation.cast<float>();
    const uint8_t sid = static_cast<uint8_t>(pkt.sensor_id & 0xFFu);
    for (const auto& raw : pkt.points) {
      const Eigen::Vector3f p_l(raw.x, raw.y, raw.z);
      if (!p_l.allFinite()) {
        continue;
      }
      const Eigen::Vector3f p_b = R * p_l + t;
      pts.push_back(PackedXyzISensorPoint{p_b.x(), p_b.y(), p_b.z(), raw.intensity, sid, {0, 0, 0}});
    }
  }
  return PackXyzIntensitySensorCloud(ts_ns, frame_id, pts);
}

sensor_msgs::msg::PointCloud2 MakePointCloud2FromOmap(const omnicarto::io::OmapData& omap,
                                                      const std::string& frame_id,
                                                      double voxel_leaf_m) {
  std::vector<Eigen::Vector3d> global_pts;
  global_pts.reserve(omap.TotalSubmapPoints());
  for (const auto& sm : omap.submaps) {
    if (!sm.local_cloud) {
      continue;
    }
    for (const auto& p : *sm.local_cloud) {
      global_pts.push_back(sm.T_world_submap * p);
    }
  }
  if (voxel_leaf_m > 0.01) {
    global_pts = omnicarto::backend::VoxelDownsampleCloud(global_pts, voxel_leaf_m);
  }
  std::vector<Eigen::Vector4f> xyzi;
  xyzi.reserve(global_pts.size());
  for (const auto& p : global_pts) {
    xyzi.emplace_back(static_cast<float>(p.x()), static_cast<float>(p.y()),
                      static_cast<float>(p.z()), static_cast<float>(p.z()));
  }
  return PackXyzIntensityCloud(0, frame_id, xyzi);
}

visualization_msgs::msg::MarkerArray MakeHealthDiagnosticMarkers(
    const omnicarto::SystemStateSnapshot& snap,
    const std::string& map_frame,
    bool rtk_fix_active) {
  visualization_msgs::msg::MarkerArray arr;
  const auto stamp = TimestampNsToRosTime(snap.timestamp_ns);
  const Eigen::Vector3d& p_robot = snap.T_map_base.translation;

  // 1. Clear stale degeneracy arrows
  visualization_msgs::msg::Marker clear_m;
  clear_m.header.stamp = stamp;
  clear_m.header.frame_id = map_frame;
  clear_m.ns = "degeneracy_arrows";
  clear_m.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(clear_m);

  // 2. Degeneracy direction arrows (red) or healthy status sphere (green)
  if (snap.frontend_health.IsDegenerate() &&
      !snap.frontend_health.degenerate_translation_directions.empty()) {
    int arrow_id = 0;
    for (const auto& dir_odom : snap.frontend_health.degenerate_translation_directions) {
      const Eigen::Vector3d dir_map = snap.T_map_odom.RotateVector(dir_odom);
      visualization_msgs::msg::Marker arrow;
      arrow.header.stamp = stamp;
      arrow.header.frame_id = map_frame;
      arrow.ns = "degeneracy_arrows";
      arrow.id = arrow_id++;
      arrow.type = visualization_msgs::msg::Marker::ARROW;
      arrow.action = visualization_msgs::msg::Marker::ADD;

      geometry_msgs::msg::Point p0, p1;
      p0.x = p_robot.x();
      p0.y = p_robot.y();
      p0.z = p_robot.z() + 0.6;
      p1.x = p0.x + 2.0 * dir_map.x();
      p1.y = p0.y + 2.0 * dir_map.y();
      p1.z = p0.z + 2.0 * dir_map.z();
      arrow.points = {p0, p1};
      arrow.scale.x = 0.08;
      arrow.scale.y = 0.18;
      arrow.scale.z = 0.22;
      arrow.color.r = 1.0f;
      arrow.color.g = 0.15f;
      arrow.color.b = 0.10f;
      arrow.color.a = 0.95f;
      arr.markers.push_back(arrow);
    }
  } else {
    visualization_msgs::msg::Marker sphere;
    sphere.header.stamp = stamp;
    sphere.header.frame_id = map_frame;
    sphere.ns = "degeneracy_arrows";
    sphere.id = 0;
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.action = visualization_msgs::msg::Marker::ADD;
    sphere.pose.position.x = p_robot.x();
    sphere.pose.position.y = p_robot.y();
    sphere.pose.position.z = p_robot.z() + 0.8;
    sphere.pose.orientation.w = 1.0;
    sphere.scale.x = 0.25;
    sphere.scale.y = 0.25;
    sphere.scale.z = 0.25;
    sphere.color.r = 0.10f;
    sphere.color.g = 0.90f;
    sphere.color.b = 0.30f;
    sphere.color.a = 0.85f;
    arr.markers.push_back(sphere);
  }

  // 3. View-facing HUD text panel (mode, localization state, inlier ratio, RMSE, RTK status)
  visualization_msgs::msg::Marker hud;
  hud.header.stamp = stamp;
  hud.header.frame_id = map_frame;
  hud.ns = "health_hud";
  hud.id = 0;
  hud.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  hud.action = visualization_msgs::msg::Marker::ADD;
  hud.pose.position.x = p_robot.x();
  hud.pose.position.y = p_robot.y();
  hud.pose.position.z = p_robot.z() + 1.5;
  hud.pose.orientation.w = 1.0;
  hud.scale.z = 0.28;
  hud.color.r = 1.0f;
  hud.color.g = 1.0f;
  hud.color.b = 1.0f;
  hud.color.a = 0.95f;

  const char* mode_str =
      (snap.mode == omnicarto::OperatingMode::kMapping)
          ? "MAPPING"
          : ((snap.mode == omnicarto::OperatingMode::kPureLocalization) ? "LOCALIZATION" : "IDLE");
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(1)
      << "[" << mode_str << "] RTK:" << (rtk_fix_active ? "FIX" : "OFF");
  if (snap.mode == omnicarto::OperatingMode::kPureLocalization) {
    oss << " | Inliers:" << (snap.localization_health.inlier_ratio * 100.0)
        << "% | RMSE:" << std::setprecision(2)
        << (snap.localization_health.inlier_rmse_m * 100.0) << "cm";
  } else {
    oss << " | MinEig:" << snap.frontend_health.min_translation_eigenvalue;
  }
  hud.text = oss.str();
  arr.markers.push_back(hud);

  return arr;
}

}  // namespace omnicarto_ros2
