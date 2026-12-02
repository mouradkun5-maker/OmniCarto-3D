#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "omnicarto/config/config_types.h"
#include "omnicarto/io/omap_io.h"
#include "omnicarto/map_builder.h"
#include "omnicarto_ros2/ros_conversions.h"
#include "omnicarto_ros2/srv/save_map.hpp"
#include "omnicarto_ros2/srv/switch_mode.hpp"
#include "omnicarto_ros2/srv/trigger_relocalization.hpp"

namespace omnicarto_ros2 {

// Ultra-thin ROS2 Humble/Jazzy LifecycleNode adapter wrapping pure C++ `omnicarto::MapBuilder`.
//
// Lifecycle state transitions:
//   Unconfigured --(on_configure)--> Inactive --(on_activate)--> Active
//   Active --(on_deactivate)--> Inactive --(on_cleanup)--> Unconfigured
//
// Thread-safety: Thread-safe (delegates all SLAM & localization math to `omnicarto::MapBuilder`).
class OmniCartoNode final : public rclcpp_lifecycle::LifecycleNode {
 public:
  using CallbackReturn =
      rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit OmniCartoNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions{});
  ~OmniCartoNode() override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;

 private:
  void CreateSensorSubscriptions();
  void ResetSensorSubscriptions();

  void OnStateSnapshot(const omnicarto::SystemStateSnapshot& snap);
  void PublishGlobalMapTimerCallback();

  void HandleSaveMap(const std::shared_ptr<srv::SaveMap::Request> req,
                     std::shared_ptr<srv::SaveMap::Response> resp);

  void HandleSwitchMode(const std::shared_ptr<srv::SwitchMode::Request> req,
                        std::shared_ptr<srv::SwitchMode::Response> resp);

  void HandleTriggerReloc(const std::shared_ptr<srv::TriggerRelocalization::Request> req,
                          std::shared_ptr<srv::TriggerRelocalization::Response> resp);

  omnicarto::config::SystemConfig sys_config_{};
  Ros2TopicBindings bindings_{};
  std::string initial_omap_path_;

  std::unique_ptr<omnicarto::MapBuilder> map_builder_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  omnicarto::common::Pose3d T_imu_base_{omnicarto::common::Pose3d::Identity()};

  // Lifecycle publishers
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_map_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr prior_map_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr current_scan_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      health_diag_pub_;

  // Dynamic multi-LiDAR & multi-sensor subscriptions (active only in ACTIVE state)
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> pc2_subs_;
  std::vector<rclcpp::GenericSubscription::SharedPtr> livox_custom_subs_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr landmark_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_sub_;
  rclcpp::TimerBase::SharedPtr global_map_timer_;

  // Runtime control services
  rclcpp::Service<srv::SaveMap>::SharedPtr save_map_srv_;
  rclcpp::Service<srv::SwitchMode>::SharedPtr switch_mode_srv_;
  rclcpp::Service<srv::TriggerRelocalization>::SharedPtr trigger_reloc_srv_;

  mutable std::mutex latest_scan_mutex_;
  mutable std::mutex publish_mutex_;
  omnicarto::common::Timestamp last_published_tf_ts_ns_{omnicarto::common::kInvalidTimestamp};
  nav_msgs::msg::Path trajectory_path_;
  std::map<uint16_t, omnicarto::sensor::PointCloudPacket> latest_lidar_packets_;
  std::optional<omnicarto::io::OmapData> cached_prior_omap_;
  std::atomic<bool> rtk_fix_recent_{false};
};

}  // namespace omnicarto_ros2
