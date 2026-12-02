#include "omnicarto/frontend/spatial_map.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <mutex>

namespace omnicarto {
namespace frontend {

namespace {

constexpr size_t kStackMaxK = 16;

struct NeighborCandidate {
  double sq_dist{std::numeric_limits<double>::infinity()};
  Eigen::Vector3d point{Eigen::Vector3d::Zero()};

  bool operator<(const NeighborCandidate& other) const noexcept {
    return sq_dist < other.sq_dist;
  }
};

}  // namespace

IVoxMap::IVoxMap(const IVoxConfig& config) : config_(config) {
  if (!std::isfinite(config_.resolution_m) || config_.resolution_m <= 1e-6) {
    config_.resolution_m = 0.5;
  }
  if (config_.max_voxels == 0) {
    config_.max_voxels = 100000;
  }
  if (config_.max_points_per_voxel == 0) {
    config_.max_points_per_voxel = 20;
  }
  if (!std::isfinite(config_.min_intra_voxel_point_dist_m) ||
      config_.min_intra_voxel_point_dist_m < 0.0) {
    config_.min_intra_voxel_point_dist_m = 0.0;
  }

  inv_resolution_ = 1.0 / config_.resolution_m;
  min_intra_dist_sq_ =
      config_.min_intra_voxel_point_dist_m * config_.min_intra_voxel_point_dist_m;

  BuildNearbyOffsets();
  voxel_map_.reserve(std::min<size_t>(config_.max_voxels, 65536));
}

IVoxMap::VoxelKey IVoxMap::PointToVoxelKey(const Eigen::Vector3d& pt) const noexcept {
  return VoxelKey(static_cast<int32_t>(std::floor(pt.x() * inv_resolution_)),
                  static_cast<int32_t>(std::floor(pt.y() * inv_resolution_)),
                  static_cast<int32_t>(std::floor(pt.z() * inv_resolution_)));
}

void IVoxMap::BuildNearbyOffsets() {
  nearby_offsets_.clear();

  int max_manhattan = 0;
  switch (config_.nearby_type) {
    case IVoxNearbyType::kCenter:
      max_manhattan = 0;
      break;
    case IVoxNearbyType::kNearby7:
      max_manhattan = 1;
      break;
    case IVoxNearbyType::kNearby19:
      max_manhattan = 2;
      break;
    case IVoxNearbyType::kNearby27:
      max_manhattan = 3;
      break;
  }

  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        const int manhattan = std::abs(dx) + std::abs(dy) + std::abs(dz);
        if (manhattan <= max_manhattan) {
          nearby_offsets_.emplace_back(dx, dy, dz);
        }
      }
    }
  }

  // Sort offsets so closer voxels (center -> face -> edge -> corner) are visited first
  std::sort(nearby_offsets_.begin(), nearby_offsets_.end(),
            [](const VoxelKey& a, const VoxelKey& b) {
              return a.squaredNorm() < b.squaredNorm();
            });
}

void IVoxMap::AddPoints(const std::vector<Eigen::Vector3d>& points) {
  if (points.empty()) {
    return;
  }

  std::unique_lock<std::shared_mutex> lock(mutex_);

  for (const auto& pt : points) {
    if (!pt.allFinite()) {
      continue;
    }

    const VoxelKey key = PointToVoxelKey(pt);
    const auto it = voxel_map_.find(key);

    if (it != voxel_map_.end()) {
      // Promote accessed voxel to MRU front in O(1)
      lru_list_.splice(lru_list_.begin(), lru_list_, it->second);
      auto& voxel_pts = it->second->points;

      if (voxel_pts.size() >= config_.max_points_per_voxel) {
        continue;
      }

      if (min_intra_dist_sq_ > 0.0) {
        bool too_close = false;
        for (const auto& existing : voxel_pts) {
          if ((existing - pt).squaredNorm() < min_intra_dist_sq_) {
            too_close = true;
            break;
          }
        }
        if (too_close) {
          continue;
        }
      }

      voxel_pts.push_back(pt);
      ++total_points_;
    } else {
      // Evict LRU tail voxel(s) if at capacity before inserting new voxel
      while (lru_list_.size() >= config_.max_voxels && !lru_list_.empty()) {
        const VoxelNode& evicted = lru_list_.back();
        total_points_ -= evicted.points.size();
        voxel_map_.erase(evicted.key);
        lru_list_.pop_back();
      }

      VoxelNode node;
      node.key = key;
      node.points.reserve(std::min<size_t>(config_.max_points_per_voxel, 8));
      node.points.push_back(pt);

      lru_list_.push_front(std::move(node));
      voxel_map_.emplace(key, lru_list_.begin());
      ++total_points_;
    }
  }
}

void IVoxMap::FindKNearest(const Eigen::Vector3d& query,
                           size_t k,
                           double max_range,
                           std::vector<Eigen::Vector3d>& out_neighbors,
                           std::vector<double>* out_sq_distances) const {
  out_neighbors.clear();
  if (out_sq_distances != nullptr) {
    out_sq_distances->clear();
  }
  if (k == 0 || !query.allFinite() || !std::isfinite(max_range) || max_range <= 0.0) {
    return;
  }

  const double max_range_sq = max_range * max_range;
  const VoxelKey center_key = PointToVoxelKey(query);

  std::shared_lock<std::shared_mutex> lock(mutex_);
  if (voxel_map_.empty()) {
    return;
  }

  // Zero-heap-allocation fast path on stack for K <= 16 (covers K = 5 in IESKF!)
  if (k <= kStackMaxK) {
    std::array<NeighborCandidate, kStackMaxK> best{};
    size_t count = 0;
    double worst_sq_dist = max_range_sq;
    size_t worst_idx = 0;

    for (const auto& offset : nearby_offsets_) {
      const VoxelKey neighbor_key = center_key + offset;
      const auto vit = voxel_map_.find(neighbor_key);
      if (vit == voxel_map_.end()) {
        continue;
      }

      for (const auto& pt : vit->second->points) {
        const double d_sq = (pt - query).squaredNorm();
        if (d_sq > max_range_sq) {
          continue;
        }

        if (count < k) {
          best[count] = NeighborCandidate{d_sq, pt};
          ++count;
          if (count == k) {
            worst_idx = 0;
            for (size_t j = 1; j < k; ++j) {
              if (best[j].sq_dist > best[worst_idx].sq_dist) {
                worst_idx = j;
              }
            }
            worst_sq_dist = best[worst_idx].sq_dist;
          }
        } else if (d_sq < worst_sq_dist) {
          best[worst_idx] = NeighborCandidate{d_sq, pt};
          worst_idx = 0;
          for (size_t j = 1; j < k; ++j) {
            if (best[j].sq_dist > best[worst_idx].sq_dist) {
              worst_idx = j;
            }
          }
          worst_sq_dist = best[worst_idx].sq_dist;
        }
      }
    }

    if (count == 0) {
      return;
    }

    std::sort(best.begin(), best.begin() + count);
    if (out_neighbors.capacity() < count) {
      out_neighbors.reserve(count);
    }
    if (out_sq_distances != nullptr && out_sq_distances->capacity() < count) {
      out_sq_distances->reserve(count);
    }
    for (size_t i = 0; i < count; ++i) {
      out_neighbors.push_back(best[i].point);
      if (out_sq_distances != nullptr) {
        out_sq_distances->push_back(best[i].sq_dist);
      }
    }
    return;
  }

  // General K > 16 path using max-heap
  std::vector<NeighborCandidate> heap;
  heap.reserve(k + 1);
  for (const auto& offset : nearby_offsets_) {
    const auto vit = voxel_map_.find(center_key + offset);
    if (vit == voxel_map_.end()) {
      continue;
    }
    for (const auto& pt : vit->second->points) {
      const double d_sq = (pt - query).squaredNorm();
      if (d_sq > max_range_sq) {
        continue;
      }
      if (heap.size() < k) {
        heap.push_back(NeighborCandidate{d_sq, pt});
        if (heap.size() == k) {
          std::make_heap(heap.begin(), heap.end());
        }
      } else if (d_sq < heap.front().sq_dist) {
        std::pop_heap(heap.begin(), heap.end());
        heap.back() = NeighborCandidate{d_sq, pt};
        std::push_heap(heap.begin(), heap.end());
      }
    }
  }

  std::sort(heap.begin(), heap.end());
  out_neighbors.reserve(heap.size());
  if (out_sq_distances != nullptr) {
    out_sq_distances->reserve(heap.size());
  }
  for (const auto& item : heap) {
    out_neighbors.push_back(item.point);
    if (out_sq_distances != nullptr) {
      out_sq_distances->push_back(item.sq_dist);
    }
  }
}

void IVoxMap::Clear() {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  voxel_map_.clear();
  lru_list_.clear();
  total_points_ = 0;
}

size_t IVoxMap::Size() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return total_points_;
}

size_t IVoxMap::VoxelCount() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return lru_list_.size();
}

}  // namespace frontend
}  // namespace omnicarto
