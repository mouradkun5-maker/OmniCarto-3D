#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto/sensor/extrinsic_tree.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {
namespace frontend {

enum class LidarChannelStatus : uint8_t {
  kWaitingFirstPacket = 0,
  kOnline = 1,
  kOffline = 2,
};

struct alignas(16) LidarChannelConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  uint16_t sensor_id{0};
  double min_range_m{0.3};
  double max_range_m{80.0};
  bool enable_self_occlusion_box{false};
  Eigen::Vector3d self_occlusion_min{-0.3, -0.3, -0.3};
  Eigen::Vector3d self_occlusion_max{0.3, 0.3, 0.3};

  static LidarChannelConfig FromSensorConfig(const config::LidarSensorConfig& cfg) {
    LidarChannelConfig out;
    out.sensor_id = static_cast<uint16_t>(cfg.sensor_id);
    out.min_range_m = cfg.min_range_m;
    out.max_range_m = cfg.max_range_m;
    out.enable_self_occlusion_box = cfg.self_occlusion_box.enabled;
    out.self_occlusion_min = cfg.self_occlusion_box.min_bound;
    out.self_occlusion_max = cfg.self_occlusion_box.max_bound;
    return out;
  }
};

struct TimeSlicerConfig {
  double slice_period_sec{0.05};              // Fixed sliding slice duration Delta_t_slice
  double latency_guard_sec{0.01};             // Watermark safety margin for out-of-order arrivals
  double sensor_offline_timeout_sec{0.5};     // Max allowed lag before marking a channel offline
  size_t max_buffered_points_per_channel{250000};
  size_t max_pending_ready_slices{64};
  bool emit_empty_slices{false};

  static TimeSlicerConfig FromFrontendConfig(const config::FrontendAlgorithmConfig& cfg) {
    TimeSlicerConfig out;
    out.slice_period_sec = cfg.slice_period_sec;
    out.latency_guard_sec = cfg.latency_guard_sec;
    out.sensor_offline_timeout_sec = cfg.sensor_offline_timeout_sec;
    return out;
  }
};

// Synchronized multi-LiDAR point slice over half-open time window [start_timestamp_ns, end_timestamp_ns).
// All points have time-offset-compensated timestamps sorted in non-decreasing order.
// Thread-safety: Thread-compatible (value type).
struct MergedPointSlice {
  uint64_t slice_id{0};
  common::Timestamp start_timestamp_ns{0};
  common::Timestamp end_timestamp_ns{0};
  std::vector<sensor::UnifiedPoint> points;
  std::vector<uint16_t> active_sensor_ids;
  std::vector<uint16_t> offline_sensor_ids;

  bool Empty() const noexcept { return points.empty(); }
  size_t Size() const noexcept { return points.size(); }
};

struct TimeSlicerStats {
  uint64_t received_packets{0};
  uint64_t filtered_invalid_points{0};
  uint64_t dropped_late_points{0};
  uint64_t emitted_slices{0};
  uint64_t offline_transitions{0};
  uint64_t recovery_transitions{0};
};

// Streaming multi-LiDAR point-level sliding time-window slicer with watermark synchronization
// and automatic sensor-dropout degradation & recovery.
//
// Thread-safety: Thread-safe.
//   - Per-point filtering, time-offset compensation, and packet sorting execute OUTSIDE the mutex.
//   - Channel buffer insertion and slice watermark extraction execute under a short critical section.
class MultiLidarTimeSlicer {
 public:
  explicit MultiLidarTimeSlicer(const TimeSlicerConfig& config = TimeSlicerConfig{});
  explicit MultiLidarTimeSlicer(const config::SystemConfig& system_config);
  ~MultiLidarTimeSlicer() = default;

  MultiLidarTimeSlicer(const MultiLidarTimeSlicer&) = delete;
  MultiLidarTimeSlicer& operator=(const MultiLidarTimeSlicer&) = delete;

  // Registers or updates an asynchronous LiDAR channel.
  bool RegisterChannel(const LidarChannelConfig& channel_config);

  // Resets buffered points and slice timeline while keeping registered channels.
  void Reset();

  // Ingests a raw PointCloudPacket:
  //   1. Compensates per-point timestamp t_sync = t_raw + t_d via `extrinsics`.
  //   2. Filters NaN/Inf, invalid flags, [min_range, max_range] blindspot, and self-occlusion AABB.
  //   3. Evaluates watermark & dropout timeouts and generates ready [t_{k-1}, t_k) slices.
  // Returns the number of newly generated ready slices.
  size_t AddPacket(const sensor::PointCloudPacket& packet,
                   const sensor::ExtrinsicTree& extrinsics);

  // Pops the oldest ready slice in FIFO order if available.
  std::optional<MergedPointSlice> PopNextSlice();
  bool PopNextSlice(MergedPointSlice& out_slice);

  // Moves all currently ready slices into `out_slices` (appending to `out_slices`).
  size_t PopReadySlices(std::vector<MergedPointSlice>& out_slices);

  size_t ReadySliceCount() const;
  std::optional<LidarChannelStatus> GetChannelStatus(uint16_t sensor_id) const;
  TimeSlicerStats GetStats() const;

 private:
  struct alignas(16) ChannelRuntime {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    LidarChannelConfig config{};
    float min_range_sq{0.0f};
    float max_range_sq{0.0f};
    Eigen::Vector3f box_min{Eigen::Vector3f::Zero()};
    Eigen::Vector3f box_max{Eigen::Vector3f::Zero()};

    LidarChannelStatus status{LidarChannelStatus::kWaitingFirstPacket};
    bool has_received_packet{false};
    common::Timestamp latest_synced_ts{common::kInvalidTimestamp};

    // Contiguous sorted point storage; active range is buffer[read_head .. buffer.size()).
    std::vector<sensor::UnifiedPoint> buffer;
    size_t read_head{0};

    size_t ActiveSize() const noexcept { return buffer.size() - read_head; }
    bool ActiveEmpty() const noexcept { return read_head >= buffer.size(); }

    void ClearBuffer() noexcept {
      buffer.clear();
      read_head = 0;
    }

    void CompactIfNeeded() {
      if (read_head >= 8192 && read_head * 2 >= buffer.size()) {
        const size_t remaining = buffer.size() - read_head;
        for (size_t i = 0; i < remaining; ++i) {
          buffer[i] = buffer[read_head + i];
        }
        buffer.resize(remaining);
        read_head = 0;
      } else if (read_head > 0 && read_head == buffer.size()) {
        buffer.clear();
        read_head = 0;
      }
    }
  };

  void UpdateChannelHealthUnlocked();
  size_t ExtractReadySlicesUnlocked();

  TimeSlicerConfig config_;
  common::Timestamp slice_period_ns_{50'000'000LL};
  common::Timestamp latency_guard_ns_{10'000'000LL};
  common::Timestamp offline_timeout_ns_{500'000'000LL};

  mutable std::mutex mutex_;
  std::unordered_map<uint16_t, ChannelRuntime> channels_;
  std::vector<uint16_t> sorted_channel_ids_;

  bool timeline_initialized_{false};
  uint64_t next_slice_id_{0};
  common::Timestamp initial_system_ts_{0};
  common::Timestamp current_slice_start_ns_{0};
  common::Timestamp max_system_ts_{common::kInvalidTimestamp};

  std::deque<MergedPointSlice> ready_slices_;
  TimeSlicerStats stats_{};
};

}  // namespace frontend

using frontend::LidarChannelConfig;
using frontend::LidarChannelStatus;
using frontend::MergedPointSlice;
using frontend::MultiLidarTimeSlicer;
using frontend::TimeSlicerConfig;

}  // namespace omnicarto
