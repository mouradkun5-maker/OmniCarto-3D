#include "omnicarto/common/timer.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

#include "omnicarto/common/logger.h"

namespace omnicarto {
namespace common {

void TimerCollector::Record(std::string_view name, double elapsed_ms) {
  if (!std::isfinite(elapsed_ms) || elapsed_ms < 0.0) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  auto& bucket = metrics_[std::string(name)];
  if (bucket.total_count == 0) {
    bucket.min_ms = elapsed_ms;
    bucket.max_ms = elapsed_ms;
  } else {
    bucket.min_ms = std::min(bucket.min_ms, elapsed_ms);
    bucket.max_ms = std::max(bucket.max_ms, elapsed_ms);
  }

  ++bucket.total_count;
  bucket.total_sum_ms += elapsed_ms;
  bucket.last_ms = elapsed_ms;

  bucket.window[bucket.window_write_idx] = elapsed_ms;
  bucket.window_write_idx = (bucket.window_write_idx + 1) % kWindowCapacity;
  if (bucket.window_count < kWindowCapacity) {
    ++bucket.window_count;
  }
}

TimerSummary TimerCollector::ComputeSummaryUnlocked(const std::string& name,
                                                    const MetricBucket& bucket) {
  TimerSummary summary;
  summary.name = name;
  summary.count = bucket.total_count;
  if (bucket.total_count == 0 || bucket.window_count == 0) {
    return summary;
  }

  // Defensive against zero count (already checked above)
  summary.mean_ms = bucket.total_sum_ms / static_cast<double>(bucket.total_count);
  summary.max_ms = bucket.max_ms;
  summary.min_ms = bucket.min_ms;
  summary.last_ms = bucket.last_ms;

  std::vector<double> sorted_samples(bucket.window.begin(),
                                     bucket.window.begin() + bucket.window_count);
  std::sort(sorted_samples.begin(), sorted_samples.end());

  // Continuous 95th percentile interpolation over sorted window
  if (sorted_samples.size() == 1) {
    summary.p95_ms = sorted_samples[0];
  } else {
    const double rank = 0.95 * static_cast<double>(sorted_samples.size() - 1);
    const size_t lo_idx = static_cast<size_t>(std::floor(rank));
    const size_t hi_idx = std::min(sorted_samples.size() - 1, lo_idx + 1);
    const double frac = rank - static_cast<double>(lo_idx);
    summary.p95_ms =
        (1.0 - frac) * sorted_samples[lo_idx] + frac * sorted_samples[hi_idx];
  }

  return summary;
}

TimerSummary TimerCollector::GetSummary(std::string_view name) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = metrics_.find(std::string(name));
  if (it == metrics_.end()) {
    TimerSummary empty;
    empty.name = std::string(name);
    return empty;
  }
  return ComputeSummaryUnlocked(it->first, it->second);
}

std::vector<TimerSummary> TimerCollector::GetAllSummaries() const {
  std::vector<TimerSummary> summaries;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    summaries.reserve(metrics_.size());
    for (const auto& [name, bucket] : metrics_) {
      summaries.push_back(ComputeSummaryUnlocked(name, bucket));
    }
  }
  std::sort(summaries.begin(), summaries.end(),
            [](const TimerSummary& a, const TimerSummary& b) {
              return a.name < b.name;
            });
  return summaries;
}

void TimerCollector::Reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  metrics_.clear();
}

std::string TimerCollector::FormatReport() const {
  const auto summaries = GetAllSummaries();
  std::ostringstream oss;
  oss << "----------------------------------------------------------------------------\n";
  oss << std::left << std::setw(30) << "Timer Metric"
      << std::right << std::setw(10) << "Count"
      << std::setw(12) << "Mean(ms)"
      << std::setw(12) << "P95(ms)"
      << std::setw(12) << "Max(ms)" << "\n";
  oss << "----------------------------------------------------------------------------\n";
  oss << std::fixed << std::setprecision(3);
  for (const auto& s : summaries) {
    oss << std::left << std::setw(30) << s.name
        << std::right << std::setw(10) << s.count
        << std::setw(12) << s.mean_ms
        << std::setw(12) << s.p95_ms
        << std::setw(12) << s.max_ms << "\n";
  }
  oss << "----------------------------------------------------------------------------";
  return oss.str();
}

void TimerCollector::LogReport() const {
  OMNICARTO_LOG_INFO("\n{}", FormatReport());
}

}  // namespace common
}  // namespace omnicarto
