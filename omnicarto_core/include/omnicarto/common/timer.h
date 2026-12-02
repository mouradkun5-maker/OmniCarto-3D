#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace omnicarto {
namespace common {

struct TimerSummary {
  std::string name;
  size_t count{0};
  double mean_ms{0.0};
  double p95_ms{0.0};
  double max_ms{0.0};
  double min_ms{0.0};
  double last_ms{0.0};
};

// Bounded-memory, thread-safe performance timing collector (non-singleton per AGENTS.md).
//
// Thread-safety: Thread-safe.
// Uses a fixed-size circular reservoir per named timer to compute exact P95 over recent samples
// while guaranteeing strictly bounded memory over multi-day continuous operation.
class TimerCollector {
 public:
  static constexpr size_t kWindowCapacity = 4096;

  TimerCollector() = default;
  ~TimerCollector() = default;

  TimerCollector(const TimerCollector&) = delete;
  TimerCollector& operator=(const TimerCollector&) = delete;

  void Record(std::string_view name, double elapsed_ms);

  TimerSummary GetSummary(std::string_view name) const;

  std::vector<TimerSummary> GetAllSummaries() const;

  void Reset();

  std::string FormatReport() const;

  void LogReport() const;

 private:
  struct MetricBucket {
    size_t total_count{0};
    double total_sum_ms{0.0};
    double max_ms{0.0};
    double min_ms{0.0};
    double last_ms{0.0};
    std::array<double, kWindowCapacity> window{};
    size_t window_write_idx{0};
    size_t window_count{0};
  };

  static TimerSummary ComputeSummaryUnlocked(const std::string& name, const MetricBucket& bucket);

  mutable std::mutex mutex_;
  std::unordered_map<std::string, MetricBucket> metrics_;
};

// Lightweight RAII scoped execution timer.
// Thread-safety: Thread-compatible (bound to a single lexical scope; records into Thread-safe TimerCollector).
class ScopedTimer {
 public:
  ScopedTimer(TimerCollector& collector, std::string_view name) noexcept
      : collector_(&collector),
        name_(name),
        start_time_(std::chrono::steady_clock::now()),
        stopped_(false) {}

  ~ScopedTimer() { Stop(); }

  ScopedTimer(const ScopedTimer&) = delete;
  ScopedTimer& operator=(const ScopedTimer&) = delete;

  double Stop() noexcept {
    if (stopped_) {
      return elapsed_ms_;
    }
    const auto end_time = std::chrono::steady_clock::now();
    elapsed_ms_ =
        std::chrono::duration<double, std::milli>(end_time - start_time_).count();
    stopped_ = true;
    if (collector_ != nullptr) {
      collector_->Record(name_, elapsed_ms_);
    }
    return elapsed_ms_;
  }

 private:
  TimerCollector* collector_{nullptr};
  std::string_view name_;
  std::chrono::steady_clock::time_point start_time_;
  double elapsed_ms_{0.0};
  bool stopped_{false};
};

}  // namespace common

using common::ScopedTimer;
using common::TimerCollector;
using common::TimerSummary;

}  // namespace omnicarto
