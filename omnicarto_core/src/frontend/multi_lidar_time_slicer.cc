#include "omnicarto/frontend/multi_lidar_time_slicer.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "omnicarto/common/logger.h"

namespace omnicarto {
namespace frontend {

namespace {

constexpr float kMinPositiveRangeSq = 1e-10f;

bool PointTimestampLess(const sensor::UnifiedPoint& a, const sensor::UnifiedPoint& b) noexcept {
  return a.timestamp_ns < b.timestamp_ns;
}

}  // namespace

MultiLidarTimeSlicer::MultiLidarTimeSlicer(const TimeSlicerConfig& config)
    : config_(config),
      slice_period_ns_(std::max<common::Timestamp>(
          1'000LL, common::SecondsToTimestamp(config.slice_period_sec))),
      latency_guard_ns_(std::max<common::Timestamp>(
          0LL, common::SecondsToTimestamp(config.latency_guard_sec))),
      offline_timeout_ns_(std::max<common::Timestamp>(
          slice_period_ns_, common::SecondsToTimestamp(config.sensor_offline_timeout_sec))) {}

MultiLidarTimeSlicer::MultiLidarTimeSlicer(const config::SystemConfig& system_config)
    : MultiLidarTimeSlicer(
          TimeSlicerConfig::FromFrontendConfig(system_config.algorithm.frontend)) {
  for (const auto& lidar_cfg : system_config.sensors.lidars) {
    RegisterChannel(LidarChannelConfig::FromSensorConfig(lidar_cfg));
  }
}

bool MultiLidarTimeSlicer::RegisterChannel(const LidarChannelConfig& channel_config) {
  if (!std::isfinite(channel_config.min_range_m) ||
      !std::isfinite(channel_config.max_range_m) ||
      channel_config.min_range_m < 0.0 ||
      channel_config.max_range_m <= channel_config.min_range_m) {
    OMNICARTO_LOG_ERROR("[MultiLidarTimeSlicer] Invalid range bounds [{}, {}] for LiDAR {}.",
                        channel_config.min_range_m, channel_config.max_range_m,
                        channel_config.sensor_id);
    return false;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  ChannelRuntime& runtime = channels_[channel_config.sensor_id];
  runtime.config = channel_config;
  runtime.min_range_sq = std::max(
      kMinPositiveRangeSq,
      static_cast<float>(channel_config.min_range_m * channel_config.min_range_m));
  runtime.max_range_sq =
      static_cast<float>(channel_config.max_range_m * channel_config.max_range_m);
  runtime.box_min = channel_config.self_occlusion_min.cast<float>();
  runtime.box_max = channel_config.self_occlusion_max.cast<float>();
  if (runtime.buffer.capacity() < 16384) {
    runtime.buffer.reserve(16384);
  }

  if (std::find(sorted_channel_ids_.begin(), sorted_channel_ids_.end(),
                channel_config.sensor_id) == sorted_channel_ids_.end()) {
    sorted_channel_ids_.push_back(channel_config.sensor_id);
    std::sort(sorted_channel_ids_.begin(), sorted_channel_ids_.end());
  }
  return true;
}

void MultiLidarTimeSlicer::Reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto& [id, ch] : channels_) {
    (void)id;
    ch.status = LidarChannelStatus::kWaitingFirstPacket;
    ch.has_received_packet = false;
    ch.latest_synced_ts = common::kInvalidTimestamp;
    ch.ClearBuffer();
  }
  timeline_initialized_ = false;
  next_slice_id_ = 0;
  initial_system_ts_ = 0;
  current_slice_start_ns_ = 0;
  max_system_ts_ = common::kInvalidTimestamp;
  ready_slices_.clear();
  stats_ = TimeSlicerStats{};
}

size_t MultiLidarTimeSlicer::AddPacket(const sensor::PointCloudPacket& packet,
                                       const sensor::ExtrinsicTree& extrinsics) {
  // 1. Snapshot channel filter config under ultra-brief lock
  float min_range_sq = 0.0f;
  float max_range_sq = 0.0f;
  bool use_box = false;
  Eigen::Vector3f box_min = Eigen::Vector3f::Zero();
  Eigen::Vector3f box_max = Eigen::Vector3f::Zero();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = channels_.find(packet.sensor_id);
    if (it == channels_.end()) {
      OMNICARTO_LOG_WARN("[MultiLidarTimeSlicer] Dropping packet from unregistered LiDAR id={}.",
                         packet.sensor_id);
      return 0;
    }
    min_range_sq = it->second.min_range_sq;
    max_range_sq = it->second.max_range_sq;
    use_box = it->second.config.enable_self_occlusion_box;
    box_min = it->second.box_min;
    box_max = it->second.box_max;
  }

  const auto ext_opt = extrinsics.GetLidarToImu(packet.sensor_id);
  if (!ext_opt.has_value()) {
    OMNICARTO_LOG_WARN(
        "[MultiLidarTimeSlicer] Dropping packet from LiDAR id={}: missing extrinsic to IMU.",
        packet.sensor_id);
    return 0;
  }
  const common::Timestamp time_offset_ns = ext_opt->time_offset_ns;

  // 2. Filter invalid points, apply t_sync = t_i + t_d, and sort OUTSIDE mutex
  thread_local std::vector<sensor::UnifiedPoint> valid_points;
  valid_points.clear();
  if (valid_points.capacity() < packet.points.size()) {
    valid_points.reserve(packet.points.size());
  }

  uint64_t invalid_count = 0;
  bool already_sorted = true;
  common::Timestamp prev_ts = common::kInvalidTimestamp;

  for (const auto& raw_pt : packet.points) {
    if (!raw_pt.IsFinite() || (raw_pt.flags & sensor::kPointFlagOutlier) != 0u ||
        (raw_pt.flags & sensor::kPointFlagValid) == 0u) {
      ++invalid_count;
      continue;
    }

    const float r_sq = raw_pt.x * raw_pt.x + raw_pt.y * raw_pt.y + raw_pt.z * raw_pt.z;
    if (r_sq < min_range_sq || r_sq > max_range_sq) {
      ++invalid_count;
      continue;
    }

    if (use_box &&
        raw_pt.x >= box_min.x() && raw_pt.x <= box_max.x() &&
        raw_pt.y >= box_min.y() && raw_pt.y <= box_max.y() &&
        raw_pt.z >= box_min.z() && raw_pt.z <= box_max.z()) {
      ++invalid_count;
      continue;
    }

    sensor::UnifiedPoint synced_pt = raw_pt;
    synced_pt.sensor_id = packet.sensor_id;
    synced_pt.timestamp_ns = common::SafeAddTimestamp(raw_pt.timestamp_ns, time_offset_ns);
    if (synced_pt.timestamp_ns < prev_ts) {
      already_sorted = false;
    }
    prev_ts = synced_pt.timestamp_ns;
    valid_points.push_back(synced_pt);
  }

  if (!already_sorted) {
    std::sort(valid_points.begin(), valid_points.end(), PointTimestampLess);
  }

  const bool has_pkt_header_ts = (packet.timestamp_ns > 0);
  const common::Timestamp synced_pkt_header_ts =
      has_pkt_header_ts ? common::SafeAddTimestamp(packet.timestamp_ns, time_offset_ns)
                        : common::kInvalidTimestamp;

  if (valid_points.empty() && !has_pkt_header_ts) {
    std::lock_guard<std::mutex> lock(mutex_);
    ++stats_.received_packets;
    stats_.filtered_invalid_points += invalid_count;
    return 0;
  }

  common::Timestamp pkt_latest_ts = synced_pkt_header_ts;
  if (!valid_points.empty()) {
    pkt_latest_ts = has_pkt_header_ts
                        ? std::max(synced_pkt_header_ts, valid_points.back().timestamp_ns)
                        : valid_points.back().timestamp_ns;
  }

  // 3. Commit to channel buffer, update watermark/dropout states, and extract ready slices
  std::lock_guard<std::mutex> lock(mutex_);
  auto ch_it = channels_.find(packet.sensor_id);
  if (ch_it == channels_.end()) {
    return 0;
  }
  ChannelRuntime& ch = ch_it->second;

  ++stats_.received_packets;
  stats_.filtered_invalid_points += invalid_count;

  const common::Timestamp pkt_earliest_ts =
      !valid_points.empty() ? valid_points.front().timestamp_ns : pkt_latest_ts;

  if (!timeline_initialized_) {
    timeline_initialized_ = true;
    initial_system_ts_ = pkt_earliest_ts;
    current_slice_start_ns_ = pkt_earliest_ts;
    max_system_ts_ = pkt_latest_ts;
  } else {
    // Before the very first slice is emitted, allow shifting t_0 slightly backward if an async
    // peer LiDAR delivers its initial scan starting marginally earlier than the first arrival.
    if (next_slice_id_ == 0 && !valid_points.empty() &&
        pkt_earliest_ts < current_slice_start_ns_ &&
        common::SafeDurationSeconds(pkt_earliest_ts, current_slice_start_ns_) <=
            config_.sensor_offline_timeout_sec) {
      current_slice_start_ns_ = pkt_earliest_ts;
      initial_system_ts_ = std::min(initial_system_ts_, pkt_earliest_ts);
    }
    max_system_ts_ = std::max(max_system_ts_, pkt_latest_ts);
  }

  ch.has_received_packet = true;
  ch.latest_synced_ts = (ch.latest_synced_ts == common::kInvalidTimestamp)
                            ? pkt_latest_ts
                            : std::max(ch.latest_synced_ts, pkt_latest_ts);

  if (ch.status == LidarChannelStatus::kWaitingFirstPacket) {
    ch.status = LidarChannelStatus::kOnline;
  } else if (ch.status == LidarChannelStatus::kOffline) {
    const double lag_sec = common::SafeDurationSeconds(ch.latest_synced_ts, max_system_ts_);
    if (lag_sec <= config_.sensor_offline_timeout_sec) {
      ch.status = LidarChannelStatus::kOnline;
      ++stats_.recovery_transitions;
      OMNICARTO_LOG_INFO(
          "[MultiLidarTimeSlicer] LiDAR sensor_id={} recovered and rejoined active fusion.",
          packet.sensor_id);
    }
  }

  // Drop points strictly older than current_slice_start_ns_ (missed already-emitted slices)
  if (!valid_points.empty()) {
    const auto first_in_window =
        std::lower_bound(valid_points.begin(), valid_points.end(), current_slice_start_ns_,
                         [](const sensor::UnifiedPoint& pt, common::Timestamp ts) {
                           return pt.timestamp_ns < ts;
                         });
    stats_.dropped_late_points +=
        static_cast<uint64_t>(std::distance(valid_points.begin(), first_in_window));

    if (first_in_window != valid_points.end()) {
      const bool needs_merge =
          !ch.ActiveEmpty() && (first_in_window->timestamp_ns < ch.buffer.back().timestamp_ns);
      const size_t prev_end_idx = ch.buffer.size();
      ch.buffer.insert(ch.buffer.end(), first_in_window, valid_points.end());
      if (needs_merge) {
        std::inplace_merge(ch.buffer.begin() + static_cast<std::ptrdiff_t>(ch.read_head),
                           ch.buffer.begin() + static_cast<std::ptrdiff_t>(prev_end_idx),
                           ch.buffer.end(),
                           PointTimestampLess);
      }

      // Enforce hard per-channel memory cap
      if (ch.ActiveSize() > config_.max_buffered_points_per_channel) {
        const size_t excess = ch.ActiveSize() - config_.max_buffered_points_per_channel;
        ch.read_head += excess;
        ch.CompactIfNeeded();
      }
    }
  }

  UpdateChannelHealthUnlocked();
  return ExtractReadySlicesUnlocked();
}

void MultiLidarTimeSlicer::UpdateChannelHealthUnlocked() {
  if (!timeline_initialized_ || max_system_ts_ == common::kInvalidTimestamp) {
    return;
  }

  for (uint16_t id : sorted_channel_ids_) {
    ChannelRuntime& ch = channels_[id];
    if (ch.status == LidarChannelStatus::kOnline) {
      const common::Timestamp lag_ns =
          (max_system_ts_ > ch.latest_synced_ts) ? (max_system_ts_ - ch.latest_synced_ts) : 0;
      if (lag_ns > offline_timeout_ns_) {
        ch.status = LidarChannelStatus::kOffline;
        ++stats_.offline_transitions;
        OMNICARTO_LOG_WARN(
            "[MultiLidarTimeSlicer] LiDAR sensor_id={} offline (lag={:.1f} ms > timeout={:.1f} ms); "
            "degrading to remaining online LiDARs.",
            id, common::TimestampToSeconds(lag_ns) * 1e3,
            config_.sensor_offline_timeout_sec * 1e3);
      }
    } else if (ch.status == LidarChannelStatus::kWaitingFirstPacket) {
      const common::Timestamp startup_wait_ns =
          (max_system_ts_ > initial_system_ts_) ? (max_system_ts_ - initial_system_ts_) : 0;
      if (startup_wait_ns > offline_timeout_ns_) {
        ch.status = LidarChannelStatus::kOffline;
        ++stats_.offline_transitions;
        OMNICARTO_LOG_WARN(
            "[MultiLidarTimeSlicer] LiDAR sensor_id={} sent no data within {:.1f} ms of startup; "
            "degrading to active LiDARs.",
            id, config_.sensor_offline_timeout_sec * 1e3);
      }
    }
  }
}

size_t MultiLidarTimeSlicer::ExtractReadySlicesUnlocked() {
  if (!timeline_initialized_ || channels_.empty()) {
    return 0;
  }

  // Compute global watermark across all non-offline channels
  common::Timestamp watermark_ts = std::numeric_limits<common::Timestamp>::max();
  size_t active_count = 0;

  for (uint16_t id : sorted_channel_ids_) {
    const ChannelRuntime& ch = channels_[id];
    if (ch.status == LidarChannelStatus::kWaitingFirstPacket) {
      // Still within initial startup grace window (< offline_timeout_ns): wait for peer channel
      return 0;
    }
    if (ch.status == LidarChannelStatus::kOnline) {
      watermark_ts = std::min(watermark_ts, ch.latest_synced_ts);
      ++active_count;
    }
  }

  if (active_count == 0) {
    return 0;
  }

  std::vector<uint16_t> active_ids;
  std::vector<uint16_t> offline_ids;
  active_ids.reserve(sorted_channel_ids_.size());
  offline_ids.reserve(sorted_channel_ids_.size());
  for (uint16_t id : sorted_channel_ids_) {
    if (channels_[id].status == LidarChannelStatus::kOnline) {
      active_ids.push_back(id);
    } else if (channels_[id].status == LidarChannelStatus::kOffline) {
      offline_ids.push_back(id);
    }
  }

  size_t generated_count = 0;
  while (true) {
    const common::Timestamp slice_start = current_slice_start_ns_;
    const common::Timestamp slice_end =
        common::SafeAddTimestamp(slice_start, slice_period_ns_);
    const common::Timestamp trigger_ts =
        common::SafeAddTimestamp(slice_end, latency_guard_ns_);

    if (watermark_ts < trigger_ts) {
      break;
    }

    // Gather [slice_start, slice_end) ranges across all channels
    size_t total_slice_points = 0;
    struct ChannelSpan {
      ChannelRuntime* ch{nullptr};
      size_t begin_idx{0};
      size_t end_idx{0};
    };
    std::vector<ChannelSpan> spans;
    spans.reserve(sorted_channel_ids_.size());

    for (uint16_t id : sorted_channel_ids_) {
      ChannelRuntime& ch = channels_[id];
      if (ch.ActiveEmpty()) {
        continue;
      }

      const auto active_begin =
          ch.buffer.begin() + static_cast<std::ptrdiff_t>(ch.read_head);
      const auto lower_it = std::lower_bound(
          active_begin, ch.buffer.end(), slice_start,
          [](const sensor::UnifiedPoint& pt, common::Timestamp ts) {
            return pt.timestamp_ns < ts;
          });
      const auto upper_it = std::lower_bound(
          lower_it, ch.buffer.end(), slice_end,
          [](const sensor::UnifiedPoint& pt, common::Timestamp ts) {
            return pt.timestamp_ns < ts;
          });

      const size_t lo_idx =
          static_cast<size_t>(std::distance(ch.buffer.begin(), lower_it));
      const size_t hi_idx =
          static_cast<size_t>(std::distance(ch.buffer.begin(), upper_it));

      if (hi_idx > lo_idx) {
        total_slice_points += (hi_idx - lo_idx);
        spans.push_back(ChannelSpan{&ch, lo_idx, hi_idx});
      } else {
        ch.read_head = hi_idx;
        ch.CompactIfNeeded();
      }
    }

    current_slice_start_ns_ = slice_end;

    if (total_slice_points == 0 && !config_.emit_empty_slices) {
      continue;
    }

    MergedPointSlice slice;
    slice.slice_id = next_slice_id_++;
    slice.start_timestamp_ns = slice_start;
    slice.end_timestamp_ns = slice_end;
    slice.active_sensor_ids = active_ids;
    slice.offline_sensor_ids = offline_ids;
    slice.points.reserve(total_slice_points);

    // Merge pre-sorted per-channel spans into ascending timestamp order, then advance & compact
    for (const auto& span : spans) {
      const size_t prev_size = slice.points.size();
      slice.points.insert(
          slice.points.end(),
          span.ch->buffer.begin() + static_cast<std::ptrdiff_t>(span.begin_idx),
          span.ch->buffer.begin() + static_cast<std::ptrdiff_t>(span.end_idx));
      span.ch->read_head = span.end_idx;
      span.ch->CompactIfNeeded();
      if (prev_size > 0 &&
          slice.points[prev_size].timestamp_ns < slice.points[prev_size - 1].timestamp_ns) {
        std::inplace_merge(slice.points.begin(),
                           slice.points.begin() + static_cast<std::ptrdiff_t>(prev_size),
                           slice.points.end(),
                           PointTimestampLess);
      }
    }

    if (ready_slices_.size() >= config_.max_pending_ready_slices) {
      ready_slices_.pop_front();
    }
    ready_slices_.push_back(std::move(slice));
    ++stats_.emitted_slices;
    ++generated_count;
  }

  return generated_count;
}

std::optional<MergedPointSlice> MultiLidarTimeSlicer::PopNextSlice() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (ready_slices_.empty()) {
    return std::nullopt;
  }
  MergedPointSlice front = std::move(ready_slices_.front());
  ready_slices_.pop_front();
  return front;
}

bool MultiLidarTimeSlicer::PopNextSlice(MergedPointSlice& out_slice) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (ready_slices_.empty()) {
    return false;
  }
  out_slice = std::move(ready_slices_.front());
  ready_slices_.pop_front();
  return true;
}

size_t MultiLidarTimeSlicer::PopReadySlices(std::vector<MergedPointSlice>& out_slices) {
  std::lock_guard<std::mutex> lock(mutex_);
  const size_t n = ready_slices_.size();
  out_slices.reserve(out_slices.size() + n);
  while (!ready_slices_.empty()) {
    out_slices.push_back(std::move(ready_slices_.front()));
    ready_slices_.pop_front();
  }
  return n;
}

size_t MultiLidarTimeSlicer::ReadySliceCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return ready_slices_.size();
}

std::optional<LidarChannelStatus> MultiLidarTimeSlicer::GetChannelStatus(
    uint16_t sensor_id) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = channels_.find(sensor_id);
  if (it == channels_.end()) {
    return std::nullopt;
  }
  return it->second.status;
}

TimeSlicerStats MultiLidarTimeSlicer::GetStats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}

}  // namespace frontend
}  // namespace omnicarto
