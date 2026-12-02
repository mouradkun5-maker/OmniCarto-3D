#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "omnicarto/common/types.h"

namespace omnicarto_tools {

// Bounded sliding-time-window min-heap that re-orders a (mostly-ordered) stream of sensor events
// by hardware timestamp with O(window) memory, independent of total bag size.
//
// Ordering key: (timestamp_ns, priority, arrival_seq) => fully deterministic for identical input.
//
// Watermark rule (pure logical clock; never wall clock):
//   watermark = max_timestamp_seen - window_ns
//   Every buffered event with timestamp_ns <= watermark is released in sorted order.
//   An event arriving with timestamp_ns < last_released_timestamp is LATE (it would violate the
//   monotonic output contract); it is dropped and counted so the operator can enlarge the window.
//
// Thread-safety: Thread-compatible (single producer/consumer, owned by the offline runner thread).
template <typename EventT>
class StreamingEventSorter {
 public:
  struct Stats {
    uint64_t pushed{0};
    uint64_t released{0};
    uint64_t late_dropped{0};
    omnicarto::common::Timestamp max_lateness_ns{0};  // Largest observed (last_released - ts)
    size_t peak_buffered{0};
  };

  explicit StreamingEventSorter(omnicarto::common::Timestamp window_ns)
      : window_ns_(std::max<omnicarto::common::Timestamp>(0, window_ns)) {}

  // Returns false (and drops the event) if it arrives after its slot has already been released.
  bool Push(omnicarto::common::Timestamp timestamp_ns, uint8_t priority, EventT&& event) {
    ++stats_.pushed;
    if (has_released_ && timestamp_ns < last_released_ts_) {
      ++stats_.late_dropped;
      stats_.max_lateness_ns = std::max(stats_.max_lateness_ns, last_released_ts_ - timestamp_ns);
      return false;
    }
    heap_.push_back(Entry{timestamp_ns, priority, next_seq_++, std::move(event)});
    std::push_heap(heap_.begin(), heap_.end(), Later{});
    stats_.peak_buffered = std::max(stats_.peak_buffered, heap_.size());
    if (!has_seen_ || timestamp_ns > max_seen_ts_) {
      max_seen_ts_ = timestamp_ns;
      has_seen_ = true;
    }
    return true;
  }

  // Releases all events at or below the current watermark (ascending order) into `sink(EventT&&)`.
  template <typename SinkFn>
  size_t DrainReady(SinkFn&& sink) {
    if (!has_seen_) {
      return 0;
    }
    const omnicarto::common::Timestamp watermark =
        omnicarto::common::SafeAddTimestamp(max_seen_ts_, -window_ns_);
    return DrainWhile([watermark](const omnicarto::common::Timestamp ts) { return ts <= watermark; },
                      std::forward<SinkFn>(sink));
  }

  // Releases everything (end of stream).
  template <typename SinkFn>
  size_t DrainAll(SinkFn&& sink) {
    return DrainWhile([](const omnicarto::common::Timestamp) { return true; },
                      std::forward<SinkFn>(sink));
  }

  size_t buffered() const noexcept { return heap_.size(); }
  const Stats& stats() const noexcept { return stats_; }
  omnicarto::common::Timestamp window_ns() const noexcept { return window_ns_; }

 private:
  struct Entry {
    omnicarto::common::Timestamp ts{0};
    uint8_t priority{0};
    uint64_t seq{0};
    EventT event;
  };

  // std heap is a max-heap; "Later" puts the EARLIEST key at the front.
  struct Later {
    bool operator()(const Entry& a, const Entry& b) const noexcept {
      if (a.ts != b.ts) {
        return a.ts > b.ts;
      }
      if (a.priority != b.priority) {
        return a.priority > b.priority;
      }
      return a.seq > b.seq;
    }
  };

  template <typename PredFn, typename SinkFn>
  size_t DrainWhile(PredFn&& ready, SinkFn&& sink) {
    size_t n = 0;
    while (!heap_.empty() && ready(heap_.front().ts)) {
      std::pop_heap(heap_.begin(), heap_.end(), Later{});
      Entry e = std::move(heap_.back());
      heap_.pop_back();
      last_released_ts_ = e.ts;
      has_released_ = true;
      ++stats_.released;
      ++n;
      sink(std::move(e.event));
    }
    return n;
  }

  omnicarto::common::Timestamp window_ns_{0};
  std::vector<Entry> heap_;
  uint64_t next_seq_{0};
  bool has_seen_{false};
  bool has_released_{false};
  omnicarto::common::Timestamp max_seen_ts_{0};
  omnicarto::common::Timestamp last_released_ts_{0};
  Stats stats_{};
};

}  // namespace omnicarto_tools
