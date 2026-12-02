#pragma once

#include <cstddef>
#include <cstdint>
#include <list>
#include <shared_mutex>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Core>

namespace omnicarto {
namespace frontend {

// Abstract pluggable 3D spatial map interface for local frontend scan-to-map registration.
// Thread-safety: Implementations must be Thread-safe for concurrent FindKNearest queries.
class SpatialMapInterface {
 public:
  virtual ~SpatialMapInterface() = default;

  // Inserts a batch of world-frame 3D points into the spatial map.
  virtual void AddPoints(const std::vector<Eigen::Vector3d>& points) = 0;

  // Finds up to `k` nearest points within `max_range` meters of `query`, sorted by ascending
  // squared Euclidean distance. If `out_sq_distances` is non-null, populates squared distances.
  virtual void FindKNearest(const Eigen::Vector3d& query,
                            size_t k,
                            double max_range,
                            std::vector<Eigen::Vector3d>& out_neighbors,
                            std::vector<double>* out_sq_distances = nullptr) const = 0;

  virtual void Clear() = 0;

  // Returns the total number of points currently stored in the spatial map.
  virtual size_t Size() const = 0;
};

enum class IVoxNearbyType : uint8_t {
  kCenter = 1,    // 1 voxel (center only)
  kNearby7 = 7,   // Center + 6 face-adjacent voxels
  kNearby19 = 19, // Center + 6 face + 12 edge-adjacent voxels
  kNearby27 = 27, // Full 3x3x3 neighborhood (27 voxels)
};

struct IVoxConfig {
  double resolution_m{0.5};
  size_t max_voxels{100000};
  size_t max_points_per_voxel{20};
  double min_intra_voxel_point_dist_m{0.05};
  IVoxNearbyType nearby_type{IVoxNearbyType::kNearby19};
};

// Incremental sparse spatial-hash voxel map with O(1) fixed-capacity LRU eviction.
//
// Thread-safety: Thread-safe.
//   - FindKNearest() acquires a shared reader lock (std::shared_lock), performs zero LRU list
//     mutations, and uses a stack-allocated top-K buffer for K <= 16 (zero heap allocations
//     in steady state), enabling lock-contention-free TBB/OpenMP parallel nearest-neighbor search.
//   - AddPoints() and Clear() acquire an exclusive writer lock (std::unique_lock), promote active
//     voxels to the MRU front, and evict stale distant voxels when VoxelCount() > max_voxels.
class IVoxMap final : public SpatialMapInterface {
 public:
  explicit IVoxMap(const IVoxConfig& config = IVoxConfig{});
  ~IVoxMap() override = default;

  IVoxMap(const IVoxMap&) = delete;
  IVoxMap& operator=(const IVoxMap&) = delete;

  void AddPoints(const std::vector<Eigen::Vector3d>& points) override;

  void FindKNearest(const Eigen::Vector3d& query,
                    size_t k,
                    double max_range,
                    std::vector<Eigen::Vector3d>& out_neighbors,
                    std::vector<double>* out_sq_distances = nullptr) const override;

  void Clear() override;

  // Total number of 3D points currently stored across all active voxels.
  size_t Size() const override;

  // Number of active voxels currently resident in the hash table (<= config.max_voxels).
  size_t VoxelCount() const;

  const IVoxConfig& config() const noexcept { return config_; }

 private:
  using VoxelKey = Eigen::Vector3i;

  struct VoxelKeyHash {
    size_t operator()(const VoxelKey& key) const noexcept {
      // Spatial primes hash (Teschner et al.)
      return (static_cast<size_t>(static_cast<uint32_t>(key.x())) * 73856093u) ^
             (static_cast<size_t>(static_cast<uint32_t>(key.y())) * 19349669u) ^
             (static_cast<size_t>(static_cast<uint32_t>(key.z())) * 83492791u);
    }
  };

  struct VoxelNode {
    VoxelKey key{VoxelKey::Zero()};
    std::vector<Eigen::Vector3d> points;
  };

  using LruList = std::list<VoxelNode>;
  using LruIterator = LruList::iterator;

  VoxelKey PointToVoxelKey(const Eigen::Vector3d& pt) const noexcept;
  void BuildNearbyOffsets();

  IVoxConfig config_;
  double inv_resolution_{2.0};
  double min_intra_dist_sq_{0.0025};
  std::vector<VoxelKey> nearby_offsets_;

  mutable std::shared_mutex mutex_;
  LruList lru_list_;
  std::unordered_map<VoxelKey, LruIterator, VoxelKeyHash> voxel_map_;
  size_t total_points_{0};
};

}  // namespace frontend

using frontend::IVoxConfig;
using frontend::IVoxMap;
using frontend::IVoxNearbyType;
using frontend::SpatialMapInterface;

}  // namespace omnicarto
