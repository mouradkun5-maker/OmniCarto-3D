#include "omnicarto/backend/submap_manager.h"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <utility>

namespace omnicarto {
namespace backend {

namespace {

struct GridIdxHash {
  size_t operator()(const Eigen::Vector3i& k) const noexcept {
    return (static_cast<size_t>(static_cast<uint32_t>(k.x())) * 73856093u) ^
           (static_cast<size_t>(static_cast<uint32_t>(k.y())) * 19349669u) ^
           (static_cast<size_t>(static_cast<uint32_t>(k.z())) * 83492791u);
  }
};

struct VoxelAccum {
  Eigen::Vector3d sum{Eigen::Vector3d::Zero()};
  size_t count{0};
};

}  // namespace

std::vector<Eigen::Vector3d> VoxelDownsampleCloud(
    const std::vector<Eigen::Vector3d>& input_cloud,
    double leaf_size_m) {
  if (input_cloud.empty()) {
    return {};
  }
  if (!std::isfinite(leaf_size_m) || leaf_size_m <= 1e-4) {
    return input_cloud;
  }

  const double inv_leaf = 1.0 / leaf_size_m;
  std::unordered_map<Eigen::Vector3i, VoxelAccum, GridIdxHash> grid;
  grid.reserve(input_cloud.size() / 2 + 16);

  for (const auto& pt : input_cloud) {
    if (!pt.allFinite()) {
      continue;
    }
    const Eigen::Vector3i key(static_cast<int32_t>(std::floor(pt.x() * inv_leaf)),
                              static_cast<int32_t>(std::floor(pt.y() * inv_leaf)),
                              static_cast<int32_t>(std::floor(pt.z() * inv_leaf)));
    VoxelAccum& acc = grid[key];
    acc.sum += pt;
    ++acc.count;
  }

  std::vector<Eigen::Vector3d> filtered;
  filtered.reserve(grid.size());
  for (const auto& [key, acc] : grid) {
    (void)key;
    if (acc.count > 0) {
      filtered.push_back(acc.sum / static_cast<double>(acc.count));
    }
  }
  return filtered;
}

SubmapManager::SubmapManager(const SubmapManagerConfig& config,
                             std::shared_ptr<GlobalDescriptorInterface> descriptor_extractor)
    : config_(config),
      descriptor_index_(descriptor_extractor ? std::move(descriptor_extractor)
                                             : std::make_shared<ScanContext3D>()) {
  if (config_.submap_keyframe_count < 1) {
    config_.submap_keyframe_count = 10;
  }
}

bool SubmapManager::ShouldCreateKeyframeUnlocked(common::Timestamp timestamp_ns,
                                                 const common::Pose3d& T_odom_imu,
                                                 bool force_external_event) const {
  if (ordered_keyframe_ids_.empty() || force_external_event) {
    return true;
  }

  const Keyframe& last_kf = keyframes_.at(ordered_keyframe_ids_.back());
  const common::Pose3d delta_T = last_kf.T_odom_imu.Inverse() * T_odom_imu;
  const double dist_m = delta_T.translation.norm();
  const double angle_rad = common::LogSO3(delta_T.rotation).norm();
  const double dt_sec = common::SafeDurationSeconds(last_kf.timestamp_ns, timestamp_ns);

  return (dist_m >= config_.keyframe_translation_m) ||
         (angle_rad >= config_.keyframe_rotation_rad) ||
         (config_.keyframe_max_interval_sec > 0.0 &&
          dt_sec >= config_.keyframe_max_interval_sec);
}

bool SubmapManager::ShouldCreateKeyframe(common::Timestamp timestamp_ns,
                                         const common::Pose3d& T_odom_imu,
                                         bool force_external_event) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return ShouldCreateKeyframeUnlocked(timestamp_ns, T_odom_imu, force_external_event);
}

Submap SubmapManager::FinalizeSubmapUnlocked(Submap& submap) {
  submap.state = SubmapState::kFinished;
  if (submap.local_cloud && !submap.local_cloud->empty()) {
    auto downsampled = std::make_shared<std::vector<Eigen::Vector3d>>(
        VoxelDownsampleCloud(*submap.local_cloud, config_.submap_voxel_leaf_size_m));
    submap.local_cloud = std::move(downsampled);
    if (descriptor_index_) {
      submap.descriptor = descriptor_index_->Extract(*submap.local_cloud);
      descriptor_index_->Insert(submap.id, submap.descriptor);
    }
  }
  return submap;
}

KeyframeInsertionResult SubmapManager::TryInsertFrame(
    common::Timestamp timestamp_ns,
    const common::Pose3d& T_odom_imu,
    const common::Pose3d& initial_T_world_imu,
    const Eigen::Matrix<double, 6, 6>& frontend_pose_cov,
    bool is_degenerate,
    const std::vector<Eigen::Vector3d>& cloud_in_imu,
    bool force_external_event) {
  KeyframeInsertionResult out;

  // Downsample keyframe cloud outside exclusive lock to keep critical section minimal
  auto ds_kf_cloud = std::make_shared<const std::vector<Eigen::Vector3d>>(
      VoxelDownsampleCloud(cloud_in_imu, config_.keyframe_voxel_leaf_size_m));

  std::unique_lock<std::shared_mutex> lock(mutex_);
  if (!ShouldCreateKeyframeUnlocked(timestamp_ns, T_odom_imu, force_external_event)) {
    return out;
  }

  // Ensure an active submap exists
  if (!active_submap_id_.has_value()) {
    Submap new_submap;
    new_submap.id = next_submap_id_++;
    new_submap.anchor_keyframe_id = next_keyframe_id_;
    new_submap.start_timestamp_ns = timestamp_ns;
    new_submap.end_timestamp_ns = timestamp_ns;
    new_submap.state = SubmapState::kActive;
    new_submap.T_world_submap = initial_T_world_imu;
    new_submap.T_odom_submap = T_odom_imu;
    new_submap.local_cloud = std::make_shared<std::vector<Eigen::Vector3d>>();

    active_submap_id_ = new_submap.id;
    ordered_submap_ids_.push_back(new_submap.id);
    submaps_.emplace(new_submap.id, std::move(new_submap));
  }

  Submap& active_submap = submaps_.at(*active_submap_id_);

  Keyframe kf;
  kf.id = next_keyframe_id_++;
  kf.submap_id = active_submap.id;
  kf.timestamp_ns = timestamp_ns;
  kf.T_odom_imu = T_odom_imu;
  kf.T_world_imu = initial_T_world_imu;
  kf.frontend_pose_covariance = frontend_pose_cov;
  kf.is_degenerate = is_degenerate;
  kf.cloud_in_imu = std::move(ds_kf_cloud);

  // Transform keyframe points into the rigid local submap frame using odometry relative pose
  const common::Pose3d T_submap_kf = active_submap.T_odom_submap.Inverse() * kf.T_odom_imu;
  const Eigen::Matrix3d R_s_kf = T_submap_kf.RotationMatrix();
  const Eigen::Vector3d t_s_kf = T_submap_kf.translation;
  active_submap.local_cloud->reserve(active_submap.local_cloud->size() + kf.cloud_in_imu->size());
  for (const auto& pt : *kf.cloud_in_imu) {
    active_submap.local_cloud->push_back(R_s_kf * pt + t_s_kf);
  }

  active_submap.keyframe_ids.push_back(kf.id);
  active_submap.end_timestamp_ns = timestamp_ns;

  ordered_keyframe_ids_.push_back(kf.id);
  keyframes_.emplace(kf.id, kf);

  out.keyframe_created = true;
  out.keyframe = kf;

  if (static_cast<int>(active_submap.keyframe_ids.size()) >= config_.submap_keyframe_count) {
    out.finished_submap = FinalizeSubmapUnlocked(active_submap);
    active_submap_id_.reset();
  }

  return out;
}

void SubmapManager::UpdateOptimizedPoses(
    const std::unordered_map<uint64_t, common::Pose3d>& optimized_kf_poses) {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  for (const auto& [kf_id, opt_pose] : optimized_kf_poses) {
    auto it = keyframes_.find(kf_id);
    if (it != keyframes_.end()) {
      it->second.T_world_imu = opt_pose;
    }
  }

  // Update every submap's global pose directly from its anchor keyframe's optimized pose!
  for (auto& [sid, submap] : submaps_) {
    (void)sid;
    const auto anchor_it = keyframes_.find(submap.anchor_keyframe_id);
    if (anchor_it != keyframes_.end()) {
      submap.T_world_submap = anchor_it->second.T_world_imu;
    }
  }
}

std::optional<Submap> SubmapManager::FinishActiveSubmap() {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  if (!active_submap_id_.has_value()) {
    return std::nullopt;
  }
  Submap& active = submaps_.at(*active_submap_id_);
  if (active.keyframe_ids.empty()) {
    active_submap_id_.reset();
    return std::nullopt;
  }
  Submap finished = FinalizeSubmapUnlocked(active);
  active_submap_id_.reset();
  return finished;
}

std::optional<Keyframe> SubmapManager::GetKeyframe(uint64_t kf_id) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  const auto it = keyframes_.find(kf_id);
  if (it == keyframes_.end()) {
    return std::nullopt;
  }
  return it->second;
}

std::optional<Keyframe> SubmapManager::LatestKeyframe() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  if (ordered_keyframe_ids_.empty()) {
    return std::nullopt;
  }
  return keyframes_.at(ordered_keyframe_ids_.back());
}

std::vector<Keyframe> SubmapManager::GetAllKeyframes() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  std::vector<Keyframe> out;
  out.reserve(ordered_keyframe_ids_.size());
  for (uint64_t id : ordered_keyframe_ids_) {
    out.push_back(keyframes_.at(id));
  }
  return out;
}

std::optional<Submap> SubmapManager::GetSubmap(uint64_t submap_id) const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  const auto it = submaps_.find(submap_id);
  if (it == submaps_.end()) {
    return std::nullopt;
  }
  return it->second;
}

std::vector<Submap> SubmapManager::GetFinishedSubmaps() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  std::vector<Submap> out;
  for (uint64_t id : ordered_submap_ids_) {
    const Submap& sm = submaps_.at(id);
    if (sm.state == SubmapState::kFinished) {
      out.push_back(sm);
    }
  }
  return out;
}

std::vector<Submap> SubmapManager::GetAllSubmaps() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  std::vector<Submap> out;
  out.reserve(ordered_submap_ids_.size());
  for (uint64_t id : ordered_submap_ids_) {
    out.push_back(submaps_.at(id));
  }
  return out;
}

size_t SubmapManager::KeyframeCount() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return keyframes_.size();
}

size_t SubmapManager::SubmapCount() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return submaps_.size();
}

void SubmapManager::Clear() {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  keyframes_.clear();
  ordered_keyframe_ids_.clear();
  submaps_.clear();
  ordered_submap_ids_.clear();
  active_submap_id_.reset();
  next_keyframe_id_ = 0;
  next_submap_id_ = 0;
  if (descriptor_index_) {
    descriptor_index_->Clear();
  }
}

}  // namespace backend
}  // namespace omnicarto
