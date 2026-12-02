#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <shared_mutex>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

namespace omnicarto {
namespace backend {

struct DescriptorMatch {
  uint64_t target_id{0};
  double similarity{0.0};        // Higher is more similar, in [0, 1]
  double estimated_yaw_rad{0.0}; // Relative yaw rotation from target to query [rad]
};

// Polymorphic global 3D point-cloud descriptor payload.
class GlobalDescriptorData {
 public:
  virtual ~GlobalDescriptorData() = default;
};

// Pluggable interface for 3D point-cloud global descriptor extraction and retrieval
// (shared by LoopClosureDetector and Phase 3 GlobalRelocalizer).
// Thread-safety: Implementations must be Thread-safe.
class GlobalDescriptorInterface {
 public:
  virtual ~GlobalDescriptorInterface() = default;

  virtual std::shared_ptr<GlobalDescriptorData> Extract(
      const std::vector<Eigen::Vector3d>& local_cloud) const = 0;

  // Computes similarity score in [0, 1] and optional best relative yaw alignment (rad).
  virtual double ComputeSimilarity(const GlobalDescriptorData& query,
                                   const GlobalDescriptorData& candidate,
                                   double* out_yaw_offset_rad = nullptr) const = 0;

  virtual void Insert(uint64_t id, std::shared_ptr<GlobalDescriptorData> descriptor) = 0;

  virtual void InsertCloud(uint64_t id, const std::vector<Eigen::Vector3d>& local_cloud) {
    Insert(id, Extract(local_cloud));
  }

  // Retrieves up to `top_k` candidates with `similarity >= min_similarity`, excluding any ID
  // in `[exclude_min_id, UINT64_MAX]` (used to skip recent temporally-adjacent submaps).
  virtual std::vector<DescriptorMatch> QueryTopK(
      const GlobalDescriptorData& query,
      size_t top_k,
      double min_similarity,
      uint64_t exclude_ids_at_or_above = UINT64_MAX) const = 0;

  virtual void Clear() = 0;
  virtual size_t Size() const = 0;
};

struct ScanContext3DConfig {
  int num_rings{20};
  int num_sectors{60};
  double max_radius_m{60.0};
  double min_radius_m{1.0};
  double sensor_height_offset_m{2.0};
  size_t ring_key_preselect_candidates{15};
};

class ScanContext3DData final : public GlobalDescriptorData {
 public:
  Eigen::MatrixXd sc_matrix;     // (num_rings x num_sectors) max-height + occupancy matrix
  Eigen::VectorXd ring_key;      // (num_rings x 1) rotation-invariant L1 ring signature
  Eigen::VectorXd sector_norms;  // Precomputed column norms
  int non_empty_bins{0};
};

// Pure C++17 3D ScanContext descriptor with rotation-invariant ring-key pre-filtering and
// column-shifted cosine similarity (supports 360-degree reverse loop detection & yaw estimation).
// Thread-safety: Thread-safe.
class ScanContext3D final : public GlobalDescriptorInterface {
 public:
  explicit ScanContext3D(const ScanContext3DConfig& config = ScanContext3DConfig{});
  ~ScanContext3D() override = default;

  std::shared_ptr<GlobalDescriptorData> Extract(
      const std::vector<Eigen::Vector3d>& local_cloud) const override;

  double ComputeSimilarity(const GlobalDescriptorData& query,
                           const GlobalDescriptorData& candidate,
                           double* out_yaw_offset_rad = nullptr) const override;

  void Insert(uint64_t id, std::shared_ptr<GlobalDescriptorData> descriptor) override;

  std::vector<DescriptorMatch> QueryTopK(
      const GlobalDescriptorData& query,
      size_t top_k,
      double min_similarity,
      uint64_t exclude_ids_at_or_above = UINT64_MAX) const override;

  void Clear() override;
  size_t Size() const override;

  const ScanContext3DConfig& config() const noexcept { return config_; }
  std::unordered_map<uint64_t, ScanContext3DData> ExportDatabase() const;
  void ImportDatabase(const std::unordered_map<uint64_t, ScanContext3DData>& db);

 private:
  ScanContext3DConfig config_;
  mutable std::shared_mutex mutex_;
  std::unordered_map<uint64_t, std::shared_ptr<const ScanContext3DData>> database_;
};

}  // namespace backend
}  // namespace omnicarto
