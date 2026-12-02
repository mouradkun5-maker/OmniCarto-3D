#pragma once

#include <array>
#include <cstddef>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/common/types.h"

namespace omnicarto {
namespace common {

template <typename T>
struct DefaultTimestampExtractor {
  constexpr Timestamp operator()(const T& item) const noexcept {
    return item.timestamp_ns;
  }
};

// Fixed-capacity, zero-dynamic-allocation, thread-safe circular buffer ordered by Timestamp.
//
// Thread-safety: Thread-safe.
//   - Concurrent read queries (ExtractRange, FindBoundingPair, Size, Oldest, Latest)
//     acquire a shared reader lock (std::shared_lock).
//   - Mutating operations (Push, TryPushMonotonic, Clear) acquire a short exclusive lock
//     (std::unique_lock) and perform only in-place memory moves on the pre-allocated std::array.
template <typename T,
          size_t Capacity,
          typename TimestampExtractor = DefaultTimestampExtractor<T>>
class alignas(alignof(T)) RingBuffer {
  static_assert(Capacity > 0, "RingBuffer Capacity must be strictly greater than zero.");

 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  RingBuffer() = default;
  ~RingBuffer() = default;

  RingBuffer(const RingBuffer&) = delete;
  RingBuffer& operator=(const RingBuffer&) = delete;

  static constexpr size_t MaxCapacity() noexcept { return Capacity; }

  // Inserts an element while maintaining non-decreasing timestamp order.
  // - Fast path O(1): if item timestamp >= latest timestamp (standard monotonic sensor stream),
  //   appends at tail and overwrites oldest element when full.
  // - Out-of-order path: if buffer is full and item is older than the oldest element, drops item
  //   and returns false; otherwise inserts in sorted position in-place without heap allocation.
  bool Push(const T& item) {
    T copy = item;
    return PushImpl(std::move(copy));
  }

  bool Push(T&& item) {
    return PushImpl(std::move(item));
  }

  // Strictly monotonic push: rejects any element whose timestamp < LatestTimestamp().
  // Useful for rejecting backward clock jumps in raw hardware streams.
  bool TryPushMonotonic(const T& item) {
    const Timestamp ts = extractor_(item);
    std::unique_lock<std::shared_mutex> lock(mutex_);
    if (size_ > 0 && ts < extractor_(AtLogicalUnlocked(size_ - 1))) {
      return false;
    }
    AppendAtTailUnlocked(T(item));
    return true;
  }

  void Clear() {
    std::unique_lock<std::shared_mutex> lock(mutex_);
    head_ = 0;
    size_ = 0;
  }

  size_t Size() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return size_;
  }

  bool Empty() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return size_ == 0;
  }

  bool Full() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return size_ == Capacity;
  }

  std::optional<T> Oldest() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (size_ == 0) {
      return std::nullopt;
    }
    return AtLogicalUnlocked(0);
  }

  std::optional<T> Latest() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (size_ == 0) {
      return std::nullopt;
    }
    return AtLogicalUnlocked(size_ - 1);
  }

  std::optional<Timestamp> OldestTimestamp() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (size_ == 0) {
      return std::nullopt;
    }
    return extractor_(AtLogicalUnlocked(0));
  }

  std::optional<Timestamp> LatestTimestamp() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (size_ == 0) {
      return std::nullopt;
    }
    return extractor_(AtLogicalUnlocked(size_ - 1));
  }

  // Zero-allocation range extraction into a caller-provided raw buffer [out_buffer, out_buffer + max_out).
  // Uses O(log N) binary search for closed interval [t_start, t_end].
  // Returns the number of elements written.
  size_t ExtractRange(Timestamp t_start,
                      Timestamp t_end,
                      T* out_buffer,
                      size_t max_out) const {
    if (out_buffer == nullptr || max_out == 0 || t_start > t_end) {
      return 0;
    }

    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (size_ == 0) {
      return 0;
    }

    const size_t lo = LowerBoundUnlocked(t_start);
    const size_t hi = UpperBoundUnlocked(t_end);
    if (lo >= hi) {
      return 0;
    }

    const size_t count = std::min(hi - lo, max_out);
    for (size_t i = 0; i < count; ++i) {
      out_buffer[i] = AtLogicalUnlocked(lo + i);
    }
    return count;
  }

  // Extracts all elements with timestamps in closed interval [t_start, t_end] into `out`.
  // Reuses `out`'s existing capacity (zero heap allocation in steady state).
  void ExtractRange(Timestamp t_start, Timestamp t_end, std::vector<T>& out) const {
    out.clear();
    if (t_start > t_end) {
      return;
    }

    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (size_ == 0) {
      return;
    }

    const size_t lo = LowerBoundUnlocked(t_start);
    const size_t hi = UpperBoundUnlocked(t_end);
    if (lo >= hi) {
      return;
    }

    const size_t count = hi - lo;
    if (out.capacity() < count) {
      out.reserve(count);
    }
    for (size_t i = lo; i < hi; ++i) {
      out.push_back(AtLogicalUnlocked(i));
    }
  }

  // Convenience overload returning a std::vector<T> for closed interval [t_start, t_end].
  std::vector<T> ExtractRange(Timestamp t_start, Timestamp t_end) const {
    std::vector<T> result;
    ExtractRange(t_start, t_end, result);
    return result;
  }

  // Zero-copy visitor over closed interval [t_start, t_end] under shared reader lock.
  // Keep `visitor` lightweight (never perform I/O or blocking calls inside `visitor`).
  template <typename Visitor>
  size_t ForEachInRange(Timestamp t_start, Timestamp t_end, Visitor&& visitor) const {
    if (t_start > t_end) {
      return 0;
    }

    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (size_ == 0) {
      return 0;
    }

    const size_t lo = LowerBoundUnlocked(t_start);
    const size_t hi = UpperBoundUnlocked(t_end);
    if (lo >= hi) {
      return 0;
    }

    for (size_t i = lo; i < hi; ++i) {
      visitor(AtLogicalUnlocked(i));
    }
    return hi - lo;
  }

  // Finds tightest bounding elements (out_before.ts <= t_query <= out_after.ts) in O(log N)
  // for continuous-time sensor/pose interpolation. Returns false if t_query is outside [Oldest, Latest].
  bool FindBoundingPair(Timestamp t_query, T& out_before, T& out_after) const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (size_ == 0) {
      return false;
    }

    const Timestamp oldest_ts = extractor_(AtLogicalUnlocked(0));
    const Timestamp latest_ts = extractor_(AtLogicalUnlocked(size_ - 1));
    if (t_query < oldest_ts || t_query > latest_ts) {
      return false;
    }

    const size_t idx = LowerBoundUnlocked(t_query);
    const T& candidate = AtLogicalUnlocked(idx);
    if (extractor_(candidate) == t_query || idx == 0) {
      out_before = candidate;
      out_after = candidate;
      return true;
    }

    out_before = AtLogicalUnlocked(idx - 1);
    out_after = candidate;
    return true;
  }

 private:
  constexpr size_t PhysicalIndex(size_t logical_idx) const noexcept {
    return (head_ + logical_idx) % Capacity;
  }

  const T& AtLogicalUnlocked(size_t logical_idx) const noexcept {
    return storage_[PhysicalIndex(logical_idx)];
  }

  T& AtLogicalUnlocked(size_t logical_idx) noexcept {
    return storage_[PhysicalIndex(logical_idx)];
  }

  void AppendAtTailUnlocked(T&& item) {
    if (size_ < Capacity) {
      storage_[PhysicalIndex(size_)] = std::move(item);
      ++size_;
    } else {
      storage_[head_] = std::move(item);
      head_ = (head_ + 1) % Capacity;
    }
  }

  bool PushImpl(T&& item) {
    const Timestamp ts = extractor_(item);
    std::unique_lock<std::shared_mutex> lock(mutex_);

    // Fast O(1) path for monotonic arrivals (common case)
    if (size_ == 0 || ts >= extractor_(AtLogicalUnlocked(size_ - 1))) {
      AppendAtTailUnlocked(std::move(item));
      return true;
    }

    // If full and older than the oldest buffered sample, reject stale sample
    if (size_ == Capacity && ts < extractor_(AtLogicalUnlocked(0))) {
      return false;
    }

    // Out-of-order insertion in sorted position (maintains binary-search invariant)
    const size_t insert_pos = UpperBoundUnlocked(ts);
    if (size_ < Capacity) {
      ++size_;
      for (size_t i = size_ - 1; i > insert_pos; --i) {
        AtLogicalUnlocked(i) = std::move(AtLogicalUnlocked(i - 1));
      }
      AtLogicalUnlocked(insert_pos) = std::move(item);
    } else {
      // Buffer is full and ts >= oldest (so insert_pos >= 1):
      // Advancing head_ by 1 evicts old logical[0] in O(1) and shifts old logical[1..insert_pos-1]
      // into new logical[0..insert_pos-2] automatically; shift remaining tail right by 1.
      head_ = (head_ + 1) % Capacity;
      const size_t adjusted_pos = insert_pos - 1;
      for (size_t i = Capacity - 1; i > adjusted_pos; --i) {
        AtLogicalUnlocked(i) = std::move(AtLogicalUnlocked(i - 1));
      }
      AtLogicalUnlocked(adjusted_pos) = std::move(item);
    }
    return true;
  }

  // First logical index i in [0, size_) such that ts(AtLogical(i)) >= target_ts.
  size_t LowerBoundUnlocked(Timestamp target_ts) const noexcept {
    size_t left = 0;
    size_t right = size_;
    while (left < right) {
      const size_t mid = left + (right - left) / 2;
      if (extractor_(AtLogicalUnlocked(mid)) < target_ts) {
        left = mid + 1;
      } else {
        right = mid;
      }
    }
    return left;
  }

  // First logical index i in [0, size_) such that ts(AtLogical(i)) > target_ts.
  size_t UpperBoundUnlocked(Timestamp target_ts) const noexcept {
    size_t left = 0;
    size_t right = size_;
    while (left < right) {
      const size_t mid = left + (right - left) / 2;
      if (extractor_(AtLogicalUnlocked(mid)) <= target_ts) {
        left = mid + 1;
      } else {
        right = mid;
      }
    }
    return left;
  }

  mutable std::shared_mutex mutex_;
  std::array<T, Capacity> storage_;
  size_t head_{0};
  size_t size_{0};
  TimestampExtractor extractor_{};
};

}  // namespace common

using common::RingBuffer;

}  // namespace omnicarto
