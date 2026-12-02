#include "omnicarto/sensor/extrinsic_tree.h"

#include <algorithm>
#include <limits>
#include <queue>
#include <unordered_set>

namespace omnicarto {
namespace sensor {

namespace {

common::Timestamp SafeNegateTimestamp(common::Timestamp val) {
  constexpr common::Timestamp kMinTs = std::numeric_limits<common::Timestamp>::min() + 1;
  if (val <= kMinTs) {
    return std::numeric_limits<common::Timestamp>::max();
  }
  return -val;
}

}  // namespace

ExtrinsicTree::ExtrinsicTree(std::string reference_imu_frame)
    : reference_imu_frame_(std::move(reference_imu_frame)) {
  if (!reference_imu_frame_.empty()) {
    adjacency_[reference_imu_frame_];
  }
}

std::string ExtrinsicTree::ReferenceImuFrame() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return reference_imu_frame_;
}

void ExtrinsicTree::SetReferenceImuFrame(const std::string& imu_frame) {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  reference_imu_frame_ = imu_frame;
  if (!reference_imu_frame_.empty()) {
    adjacency_[reference_imu_frame_];
  }
  RebuildImuCacheUnlocked();
}

void ExtrinsicTree::Clear() {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  adjacency_.clear();
  sensor_frames_.clear();
  cached_sensor_to_imu_.clear();
  if (!reference_imu_frame_.empty()) {
    adjacency_[reference_imu_frame_];
  }
}

bool ExtrinsicTree::SetTransform(const std::string& parent_frame,
                                 const std::string& child_frame,
                                 const common::Pose3d& T_parent_child,
                                 common::Timestamp time_offset_ns,
                                 std::string* error_msg) {
  if (parent_frame.empty() || child_frame.empty()) {
    if (error_msg != nullptr) {
      *error_msg = "Frame names in ExtrinsicTree must be non-empty.";
    }
    return false;
  }
  if (parent_frame == child_frame) {
    if (error_msg != nullptr) {
      *error_msg = "Self-transform edge '" + parent_frame + "' -> '" + child_frame + "' is forbidden.";
    }
    return false;
  }

  common::Pose3d normalized_pose = T_parent_child;
  normalized_pose.Normalize();
  const common::Pose3d inverse_pose = normalized_pose.Inverse();
  const common::Timestamp neg_offset = SafeNegateTimestamp(time_offset_ns);

  std::unique_lock<std::shared_mutex> lock(mutex_);

  // Check if an edge directly between parent_frame and child_frame already exists (update in place)
  auto& parent_edges = adjacency_[parent_frame];
  auto existing_it = std::find_if(parent_edges.begin(), parent_edges.end(),
                                  [&](const DirectedEdge& e) {
                                    return e.neighbor_frame == child_frame;
                                  });

  if (existing_it != parent_edges.end()) {
    existing_it->T_current_neighbor = normalized_pose;
    existing_it->time_offset_ns = time_offset_ns;

    auto& child_edges = adjacency_[child_frame];
    auto rev_it = std::find_if(child_edges.begin(), child_edges.end(),
                               [&](const DirectedEdge& e) {
                                 return e.neighbor_frame == parent_frame;
                               });
    if (rev_it != child_edges.end()) {
      rev_it->T_current_neighbor = inverse_pose;
      rev_it->time_offset_ns = neg_offset;
    }
    RebuildImuCacheUnlocked();
    return true;
  }

  // Reject cycles: if parent_frame and child_frame are already connected via another path, adding
  // this new edge would create a kinematic loop with potentially inconsistent transforms.
  if (LookupExtrinsicUnlocked(parent_frame, child_frame).has_value()) {
    if (error_msg != nullptr) {
      *error_msg = "Cycle detected in ExtrinsicTree when adding edge '" + parent_frame +
                   "' <-> '" + child_frame + "'.";
    }
    return false;
  }

  DirectedEdge forward_edge;
  forward_edge.neighbor_frame = child_frame;
  forward_edge.T_current_neighbor = normalized_pose;
  forward_edge.time_offset_ns = time_offset_ns;
  parent_edges.push_back(forward_edge);

  DirectedEdge reverse_edge;
  reverse_edge.neighbor_frame = parent_frame;
  reverse_edge.T_current_neighbor = inverse_pose;
  reverse_edge.time_offset_ns = neg_offset;
  adjacency_[child_frame].push_back(reverse_edge);

  RebuildImuCacheUnlocked();
  return true;
}

bool ExtrinsicTree::RegisterSensor(SensorModality modality,
                                   uint16_t sensor_id,
                                   const std::string& sensor_frame,
                                   const std::string& parent_frame,
                                   const common::Pose3d& T_parent_sensor,
                                   common::Timestamp time_offset_ns,
                                   std::string* error_msg) {
  if (sensor_frame.empty()) {
    if (error_msg != nullptr) {
      *error_msg = "Sensor frame_id must be non-empty.";
    }
    return false;
  }

  const SensorKey key{modality, sensor_id};

  // Special case: registering the reference IMU itself (sensor_frame == parent_frame)
  if (sensor_frame == parent_frame) {
    if (!T_parent_sensor.IsApprox(common::Pose3d::Identity(), 1e-6) || time_offset_ns != 0) {
      if (error_msg != nullptr) {
        *error_msg = "Identical sensor_frame and parent_frame '" + sensor_frame +
                     "' must have Identity transform and zero time offset.";
      }
      return false;
    }
    std::unique_lock<std::shared_mutex> lock(mutex_);
    adjacency_[sensor_frame];
    sensor_frames_[key] = sensor_frame;
    RebuildImuCacheUnlocked();
    return true;
  }

  {
    std::unique_lock<std::shared_mutex> lock(mutex_);
    const auto it = sensor_frames_.find(key);
    if (it != sensor_frames_.end() && it->second != sensor_frame) {
      if (error_msg != nullptr) {
        *error_msg = "Sensor ID " + std::to_string(sensor_id) +
                     " already bound to different frame '" + it->second + "'.";
      }
      return false;
    }
    sensor_frames_[key] = sensor_frame;
  }

  if (!SetTransform(parent_frame, sensor_frame, T_parent_sensor, time_offset_ns, error_msg)) {
    std::unique_lock<std::shared_mutex> lock(mutex_);
    sensor_frames_.erase(key);
    RebuildImuCacheUnlocked();
    return false;
  }
  return true;
}

bool ExtrinsicTree::RegisterLidar(uint16_t lidar_id,
                                  const std::string& lidar_frame,
                                  const std::string& parent_frame,
                                  const common::Pose3d& T_parent_lidar,
                                  common::Timestamp time_offset_ns,
                                  std::string* error_msg) {
  return RegisterSensor(SensorModality::kLidar, lidar_id, lidar_frame, parent_frame,
                        T_parent_lidar, time_offset_ns, error_msg);
}

bool ExtrinsicTree::RegisterWheelOdom(uint16_t wheel_id,
                                      const std::string& wheel_frame,
                                      const std::string& parent_frame,
                                      const common::Pose3d& T_parent_wheel,
                                      common::Timestamp time_offset_ns,
                                      std::string* error_msg) {
  return RegisterSensor(SensorModality::kWheelOdom, wheel_id, wheel_frame, parent_frame,
                        T_parent_wheel, time_offset_ns, error_msg);
}

bool ExtrinsicTree::RegisterCamera(uint16_t camera_id,
                                   const std::string& camera_frame,
                                   const std::string& parent_frame,
                                   const common::Pose3d& T_parent_camera,
                                   common::Timestamp time_offset_ns,
                                   std::string* error_msg) {
  return RegisterSensor(SensorModality::kCamera, camera_id, camera_frame, parent_frame,
                        T_parent_camera, time_offset_ns, error_msg);
}

bool ExtrinsicTree::RegisterGnssLeverArm(uint16_t gnss_id,
                                         const std::string& gnss_frame,
                                         const std::string& parent_frame,
                                         const Eigen::Vector3d& lever_arm_in_parent,
                                         common::Timestamp time_offset_ns,
                                         std::string* error_msg) {
  const common::Pose3d T_parent_gnss(Eigen::Quaterniond::Identity(), lever_arm_in_parent);
  return RegisterSensor(SensorModality::kGnss, gnss_id, gnss_frame, parent_frame,
                        T_parent_gnss, time_offset_ns, error_msg);
}

bool ExtrinsicTree::UpdateLidarToImu(uint16_t lidar_id, const common::Pose3d& T_imu_lidar) {
  std::string lidar_frame;
  std::string imu_frame;
  common::Timestamp existing_td = 0;

  {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    const SensorKey key{SensorModality::kLidar, lidar_id};
    const auto frame_it = sensor_frames_.find(key);
    if (frame_it == sensor_frames_.end()) {
      return false;
    }
    lidar_frame = frame_it->second;
    imu_frame = reference_imu_frame_;
    const auto cache_it = cached_sensor_to_imu_.find(key);
    if (cache_it != cached_sensor_to_imu_.end()) {
      existing_td = cache_it->second.time_offset_ns;
    }
  }

  // Only directly connected IMU->LiDAR edges can be updated in place without ambiguity;
  // if chained via an intermediate frame (e.g., base_link), solve T_parent_lidar = T_parent_imu * T_imu_lidar.
  {
    std::unique_lock<std::shared_mutex> lock(mutex_);
    auto adj_it = adjacency_.find(lidar_frame);
    if (adj_it == adjacency_.end() || adj_it->second.size() != 1) {
      // If lidar_frame is directly attached to imu_frame (even with children), update that edge
      auto& imu_edges = adjacency_[imu_frame];
      auto direct_it = std::find_if(imu_edges.begin(), imu_edges.end(),
                                    [&](const DirectedEdge& e) {
                                      return e.neighbor_frame == lidar_frame;
                                    });
      if (direct_it == imu_edges.end()) {
        return false;
      }
    } else {
      const std::string parent_frame = adj_it->second.front().neighbor_frame;
      if (parent_frame != imu_frame) {
        const auto T_parent_imu_opt = LookupExtrinsicUnlocked(parent_frame, imu_frame);
        if (!T_parent_imu_opt.has_value()) {
          return false;
        }
        const common::Pose3d T_parent_lidar =
            T_parent_imu_opt->T_target_source * T_imu_lidar;
        const common::Timestamp edge_td =
            common::SafeAddTimestamp(existing_td, T_parent_imu_opt->time_offset_ns);
        lock.unlock();
        return SetTransform(parent_frame, lidar_frame, T_parent_lidar, edge_td, nullptr);
      }
    }
  }

  return SetTransform(imu_frame, lidar_frame, T_imu_lidar, existing_td, nullptr);
}

std::optional<ExtrinsicCalibration> ExtrinsicTree::LookupExtrinsic(
    const std::string& target_frame, const std::string& source_frame) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return LookupExtrinsicUnlocked(target_frame, source_frame);
}

bool ExtrinsicTree::HasFrame(const std::string& frame_id) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return adjacency_.find(frame_id) != adjacency_.end();
}

std::optional<ExtrinsicCalibration> ExtrinsicTree::GetSensorToImu(SensorModality modality,
                                                                  uint16_t sensor_id) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  const auto it = cached_sensor_to_imu_.find(SensorKey{modality, sensor_id});
  if (it == cached_sensor_to_imu_.end()) {
    return std::nullopt;
  }
  return it->second;
}

std::optional<ExtrinsicCalibration> ExtrinsicTree::GetLidarToImu(uint16_t lidar_id) const {
  return GetSensorToImu(SensorModality::kLidar, lidar_id);
}

std::optional<ExtrinsicCalibration> ExtrinsicTree::GetWheelToImu(uint16_t wheel_id) const {
  return GetSensorToImu(SensorModality::kWheelOdom, wheel_id);
}

std::optional<ExtrinsicCalibration> ExtrinsicTree::GetCameraToImu(uint16_t camera_id) const {
  return GetSensorToImu(SensorModality::kCamera, camera_id);
}

std::optional<Eigen::Vector3d> ExtrinsicTree::GetGnssLeverArmInImu(uint16_t gnss_id) const {
  const auto ext = GetSensorToImu(SensorModality::kGnss, gnss_id);
  if (!ext.has_value()) {
    return std::nullopt;
  }
  return ext->T_target_source.translation;
}

std::optional<common::Timestamp> ExtrinsicTree::SyncTimestampToImu(
    SensorModality modality,
    uint16_t sensor_id,
    common::Timestamp raw_timestamp_ns) const {
  const auto ext = GetSensorToImu(modality, sensor_id);
  if (!ext.has_value()) {
    return std::nullopt;
  }
  return common::SafeAddTimestamp(raw_timestamp_ns, ext->time_offset_ns);
}

std::vector<uint16_t> ExtrinsicTree::RegisteredLidarIds() const {
  std::vector<uint16_t> ids;
  {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    for (const auto& [key, frame] : sensor_frames_) {
      (void)frame;
      if (key.modality == SensorModality::kLidar) {
        ids.push_back(key.sensor_id);
      }
    }
  }
  std::sort(ids.begin(), ids.end());
  return ids;
}

std::optional<ExtrinsicCalibration> ExtrinsicTree::LookupExtrinsicUnlocked(
    const std::string& target_frame, const std::string& source_frame) const {
  if (adjacency_.find(target_frame) == adjacency_.end() ||
      adjacency_.find(source_frame) == adjacency_.end()) {
    return std::nullopt;
  }

  if (target_frame == source_frame) {
    ExtrinsicCalibration identity;
    identity.target_frame = target_frame;
    identity.source_frame = source_frame;
    identity.T_target_source = common::Pose3d::Identity();
    identity.time_offset_ns = 0;
    return identity;
  }

  // BFS from target_frame to source_frame accumulating T_target_node and t_target - t_node:
  // If we have T_target_curr and edge T_curr_next, then T_target_next = T_target_curr * T_curr_next,
  // and (t_target - t_next) = (t_target - t_curr) + (t_curr - t_next).
  struct BfsState {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    std::string frame;
    common::Pose3d T_target_frame;
    common::Timestamp time_offset_ns{0};
  };

  std::queue<BfsState> queue;
  std::unordered_set<std::string> visited;

  BfsState root;
  root.frame = target_frame;
  root.T_target_frame = common::Pose3d::Identity();
  root.time_offset_ns = 0;
  queue.push(root);
  visited.insert(target_frame);

  while (!queue.empty()) {
    const BfsState current = queue.front();
    queue.pop();

    const auto adj_it = adjacency_.find(current.frame);
    if (adj_it == adjacency_.end()) {
      continue;
    }

    for (const auto& edge : adj_it->second) {
      if (visited.count(edge.neighbor_frame) > 0) {
        continue;
      }

      const common::Pose3d composed_pose = current.T_target_frame * edge.T_current_neighbor;
      const common::Timestamp composed_offset =
          common::SafeAddTimestamp(current.time_offset_ns, edge.time_offset_ns);

      if (edge.neighbor_frame == source_frame) {
        ExtrinsicCalibration result;
        result.target_frame = target_frame;
        result.source_frame = source_frame;
        result.T_target_source = composed_pose;
        result.time_offset_ns = composed_offset;
        return result;
      }

      visited.insert(edge.neighbor_frame);
      BfsState next;
      next.frame = edge.neighbor_frame;
      next.T_target_frame = composed_pose;
      next.time_offset_ns = composed_offset;
      queue.push(next);
    }
  }

  return std::nullopt;
}

void ExtrinsicTree::RebuildImuCacheUnlocked() {
  cached_sensor_to_imu_.clear();
  if (reference_imu_frame_.empty()) {
    return;
  }
  for (const auto& [key, sensor_frame] : sensor_frames_) {
    const auto ext_opt = LookupExtrinsicUnlocked(reference_imu_frame_, sensor_frame);
    if (ext_opt.has_value()) {
      cached_sensor_to_imu_[key] = *ext_opt;
    }
  }
}

}  // namespace sensor
}  // namespace omnicarto
