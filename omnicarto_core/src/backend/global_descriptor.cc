#include "omnicarto/backend/global_descriptor.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <utility>

#include "omnicarto/common/types.h"

namespace omnicarto {
namespace backend {

ScanContext3D::ScanContext3D(const ScanContext3DConfig& config) : config_(config) {
  if (config_.num_rings < 4) {
    config_.num_rings = 20;
  }
  if (config_.num_sectors < 8) {
    config_.num_sectors = 60;
  }
  if (!std::isfinite(config_.max_radius_m) || config_.max_radius_m <= config_.min_radius_m) {
    config_.min_radius_m = 0.5;
    config_.max_radius_m = 60.0;
  }
}

std::shared_ptr<GlobalDescriptorData> ScanContext3D::Extract(
    const std::vector<Eigen::Vector3d>& local_cloud) const {
  auto data = std::make_shared<ScanContext3DData>();
  const int nr = config_.num_rings;
  const int ns = config_.num_sectors;

  constexpr double kEmptySentinel = -1e6;
  Eigen::MatrixXd max_z = Eigen::MatrixXd::Constant(nr, ns, kEmptySentinel);
  Eigen::MatrixXd min_z = Eigen::MatrixXd::Constant(nr, ns, -kEmptySentinel);

  const double radial_span = std::max(1e-3, config_.max_radius_m - config_.min_radius_m);
  const double inv_radial_step = static_cast<double>(nr) / radial_span;
  const double inv_sector_step = static_cast<double>(ns) / (2.0 * common::kPi);

  for (const auto& pt : local_cloud) {
    if (!pt.allFinite()) {
      continue;
    }
    const double r_xy = std::hypot(pt.x(), pt.y());
    if (r_xy < config_.min_radius_m || r_xy >= config_.max_radius_m) {
      continue;
    }

    int ring_idx = static_cast<int>(std::floor((r_xy - config_.min_radius_m) * inv_radial_step));
    ring_idx = std::clamp(ring_idx, 0, nr - 1);

    // Azimuth in [0, 2*pi)
    double angle = std::atan2(pt.y(), pt.x());
    if (angle < 0.0) {
      angle += 2.0 * common::kPi;
    }
    int sector_idx = static_cast<int>(std::floor(angle * inv_sector_step));
    sector_idx = std::clamp(sector_idx, 0, ns - 1);

    if (pt.z() > max_z(ring_idx, sector_idx)) {
      max_z(ring_idx, sector_idx) = pt.z();
    }
    if (pt.z() < min_z(ring_idx, sector_idx)) {
      min_z(ring_idx, sector_idx) = pt.z();
    }
  }

  data->sc_matrix = Eigen::MatrixXd::Zero(nr, ns);
  data->ring_key = Eigen::VectorXd::Zero(nr);
  data->sector_norms = Eigen::VectorXd::Zero(ns);

  int non_empty = 0;
  for (int r = 0; r < nr; ++r) {
    double ring_sum = 0.0;
    for (int s = 0; s < ns; ++s) {
      if (max_z(r, s) > kEmptySentinel * 0.5) {
        // Encode vertical structural relief (max_z - min_z) + above-ground height so pure flat
        // ground planes do not create uniform non-discriminative descriptors!
        const double z_span = std::max(0.0, max_z(r, s) - min_z(r, s));
        const double above_ground = std::max(0.0, max_z(r, s) + config_.sensor_height_offset_m - 1.2);
        const double val = z_span + 0.5 * above_ground;
        if (val > 0.15) {
          data->sc_matrix(r, s) = val;
          ring_sum += val;
          ++non_empty;
        }
      }
    }
    data->ring_key(r) = ring_sum / static_cast<double>(ns);
  }

  for (int s = 0; s < ns; ++s) {
    data->sector_norms(s) = data->sc_matrix.col(s).norm();
  }
  data->non_empty_bins = non_empty;
  return data;
}

double ScanContext3D::ComputeSimilarity(const GlobalDescriptorData& query_base,
                                        const GlobalDescriptorData& candidate_base,
                                        double* out_yaw_offset_rad) const {
  const auto* q = dynamic_cast<const ScanContext3DData*>(&query_base);
  const auto* c = dynamic_cast<const ScanContext3DData*>(&candidate_base);
  if (q == nullptr || c == nullptr || q->non_empty_bins == 0 || c->non_empty_bins == 0 ||
      q->sc_matrix.rows() != c->sc_matrix.rows() ||
      q->sc_matrix.cols() != c->sc_matrix.cols()) {
    if (out_yaw_offset_rad != nullptr) {
      *out_yaw_offset_rad = 0.0;
    }
    return 0.0;
  }

  const int ns = static_cast<int>(q->sc_matrix.cols());
  double best_sim = 0.0;
  int best_shift = 0;

  // Evaluate column-wise cosine similarity across all cyclic sector shifts s in [0, ns)
  for (int shift = 0; shift < ns; ++shift) {
    double col_sim_sum = 0.0;
    int active_cols = 0;
    for (int col = 0; col < ns; ++col) {
      const int shifted_col = (col + shift) % ns;
      const double norm_c = c->sector_norms(shifted_col);
      const double norm_q = q->sector_norms(col);
      if (norm_c <= 1e-9 && norm_q <= 1e-9) {
        continue;
      }
      ++active_cols;
      const double denom = norm_c * norm_q;
      if (denom > 1e-12) {
        col_sim_sum += q->sc_matrix.col(col).dot(c->sc_matrix.col(shifted_col)) / denom;
      }
    }

    const double mean_sim =
        (active_cols > 0) ? (col_sim_sum / static_cast<double>(active_cols)) : 0.0;
    if (mean_sim > best_sim) {
      best_sim = mean_sim;
      best_shift = shift;
    }
  }

  if (out_yaw_offset_rad != nullptr) {
    // Column `col` in query corresponds to `col + best_shift` in candidate:
    // azimuth_cand = azimuth_query + delta_yaw => T_cand_query has yaw = +best_shift * 2*pi/ns.
    double yaw = static_cast<double>(best_shift) * (2.0 * common::kPi / static_cast<double>(ns));
    if (yaw > common::kPi) {
      yaw -= 2.0 * common::kPi;
    }
    *out_yaw_offset_rad = yaw;
  }
  return std::clamp(best_sim, 0.0, 1.0);
}

void ScanContext3D::Insert(uint64_t id, std::shared_ptr<GlobalDescriptorData> descriptor) {
  auto typed = std::dynamic_pointer_cast<const ScanContext3DData>(std::move(descriptor));
  if (!typed) {
    return;
  }
  std::unique_lock<std::shared_mutex> lock(mutex_);
  database_[id] = std::move(typed);
}

std::vector<DescriptorMatch> ScanContext3D::QueryTopK(
    const GlobalDescriptorData& query_base,
    size_t top_k,
    double min_similarity,
    uint64_t exclude_ids_at_or_above) const {
  std::vector<DescriptorMatch> results;
  const auto* q = dynamic_cast<const ScanContext3DData*>(&query_base);
  if (q == nullptr || top_k == 0 || q->non_empty_bins == 0) {
    return results;
  }

  struct RingKeyCand {
    double key_dist_sq{0.0};
    uint64_t id{0};
    std::shared_ptr<const ScanContext3DData> desc;
  };
  std::vector<RingKeyCand> ring_candidates;
  {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    ring_candidates.reserve(database_.size());
    for (const auto& [id, desc] : database_) {
      if (id >= exclude_ids_at_or_above || !desc || desc->non_empty_bins == 0) {
        continue;
      }
      const double d2 = (q->ring_key - desc->ring_key).squaredNorm();
      ring_candidates.push_back(RingKeyCand{d2, id, desc});
    }
  }

  if (ring_candidates.empty()) {
    return results;
  }

  const size_t preselect =
      std::min(ring_candidates.size(),
               std::max(top_k * 3, config_.ring_key_preselect_candidates));
  std::partial_sort(ring_candidates.begin(),
                    ring_candidates.begin() + static_cast<std::ptrdiff_t>(preselect),
                    ring_candidates.end(),
                    [](const RingKeyCand& a, const RingKeyCand& b) {
                      return a.key_dist_sq < b.key_dist_sq;
                    });

  for (size_t i = 0; i < preselect; ++i) {
    double yaw_offset = 0.0;
    const double sim = ComputeSimilarity(*q, *ring_candidates[i].desc, &yaw_offset);
    if (sim >= min_similarity) {
      results.push_back(DescriptorMatch{ring_candidates[i].id, sim, yaw_offset});
    }
  }

  std::sort(results.begin(), results.end(),
            [](const DescriptorMatch& a, const DescriptorMatch& b) {
              return a.similarity > b.similarity;
            });
  if (results.size() > top_k) {
    results.resize(top_k);
  }
  return results;
}

void ScanContext3D::Clear() {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  database_.clear();
}

size_t ScanContext3D::Size() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return database_.size();
}

std::unordered_map<uint64_t, ScanContext3DData> ScanContext3D::ExportDatabase() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  std::unordered_map<uint64_t, ScanContext3DData> out;
  out.reserve(database_.size());
  for (const auto& [id, ptr] : database_) {
    if (ptr) {
      out.emplace(id, *ptr);
    }
  }
  return out;
}

void ScanContext3D::ImportDatabase(const std::unordered_map<uint64_t, ScanContext3DData>& db) {
  std::unique_lock<std::shared_mutex> lock(mutex_);
  database_.clear();
  database_.reserve(db.size());
  for (const auto& [id, data] : db) {
    database_.emplace(id, std::make_shared<ScanContext3DData>(data));
  }
}

}  // namespace backend
}  // namespace omnicarto
