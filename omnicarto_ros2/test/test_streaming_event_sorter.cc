#include <algorithm>
#include <cstdint>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "omnicarto/common/types.h"
#include "streaming_event_sorter.h"

namespace omnicarto_tools {
namespace {

struct MockEvent {
  int64_t timestamp_ns{0};
  uint8_t modality{0};
  uint64_t payload_id{0};
};

TEST(StreamingEventSorterTest, OutOfOrderWithinWindowProducesExactGlobalOrderAndBoundedMemory) {
  // 1.0 s sliding window, 10,000 events spanning 50.0 s (200 Hz) with up to +/- 0.45 s jitter
  // (total jitter span = 0.90 s <= 1.00 s window => ZERO late drops, exact global order, and
  // peak heap size bounded to ~200-250 events << 10,000!).
  constexpr int64_t kWindowNs = 1'000'000'000LL;
  constexpr size_t kTotalEvents = 10'000;
  constexpr int64_t kStepNs = 5'000'000LL;  // 5 ms

  std::mt19937_64 rng(20261130ULL);
  std::uniform_int_distribution<int64_t> jitter_ns(-450'000'000LL, 450'000'000LL);

  // Build out-of-order arrival stream where arrival index i has true timestamp i*5ms + jitter
  // Wait: if event i has +0.45s and event j (j > i) has -0.45s, max inversion is 0.90s <= 1.0s!
  struct RawArrival {
    int64_t ts_ns;
    uint8_t modality;
    uint64_t seq;
  };
  std::vector<RawArrival> arrivals;
  arrivals.reserve(kTotalEvents);
  for (size_t i = 0; i < kTotalEvents; ++i) {
    const int64_t base_ts = 10'000'000'000LL + static_cast<int64_t>(i) * kStepNs;
    const int64_t ts = base_ts + jitter_ns(rng);
    const uint8_t mod = static_cast<uint8_t>(i % 5);
    arrivals.push_back(RawArrival{ts, mod, i});
  }

  StreamingEventSorter<MockEvent> sorter(kWindowNs);
  std::vector<MockEvent> released;
  released.reserve(kTotalEvents);

  for (const auto& a : arrivals) {
    EXPECT_TRUE(sorter.Push(a.ts_ns, a.modality, MockEvent{a.ts_ns, a.modality, a.seq}));
    sorter.DrainReady([&](MockEvent&& ev) { released.push_back(ev); });
    // Bounded memory invariant: at 200 Hz with 1.0s window + 0.45s jitter, buffered <= 400 << 10000
    EXPECT_LT(sorter.buffered(), 500u);
  }
  sorter.DrainAll([&](MockEvent&& ev) { released.push_back(ev); });

  ASSERT_EQ(released.size(), kTotalEvents);
  EXPECT_EQ(sorter.stats().pushed, kTotalEvents);
  EXPECT_EQ(sorter.stats().released, kTotalEvents);
  EXPECT_EQ(sorter.stats().late_dropped, 0u);
  EXPECT_LT(sorter.stats().peak_buffered, 500u);

  // Verify strictly non-decreasing timestamps AND tie-breaking by (modality, arrival_seq)
  for (size_t i = 1; i < released.size(); ++i) {
    ASSERT_LE(released[i - 1].timestamp_ns, released[i].timestamp_ns) << "index " << i;
    if (released[i - 1].timestamp_ns == released[i].timestamp_ns) {
      if (released[i - 1].modality == released[i].modality) {
        EXPECT_LT(released[i - 1].payload_id, released[i].payload_id);
      } else {
        EXPECT_LT(released[i - 1].modality, released[i].modality);
      }
    }
  }
}

TEST(StreamingEventSorterTest, DeterministicTieBreakingMatchesPriorityAndFifoOrder) {
  StreamingEventSorter<MockEvent> sorter(100'000'000LL);
  // Push Lidar (priority 4), WheelOdom (priority 1), and two IMUs (priority 0) at identical ts
  const int64_t kSameTs = 5'000'000'000LL;
  EXPECT_TRUE(sorter.Push(kSameTs, 4, MockEvent{kSameTs, 4, 100}));
  EXPECT_TRUE(sorter.Push(kSameTs, 0, MockEvent{kSameTs, 0, 200}));
  EXPECT_TRUE(sorter.Push(kSameTs, 1, MockEvent{kSameTs, 1, 300}));
  EXPECT_TRUE(sorter.Push(kSameTs, 0, MockEvent{kSameTs, 0, 400}));

  std::vector<uint64_t> ids;
  sorter.DrainAll([&](MockEvent&& ev) { ids.push_back(ev.payload_id); });
  const std::vector<uint64_t> expected = {200, 400, 300, 100};
  EXPECT_EQ(ids, expected);
}

TEST(StreamingEventSorterTest, LateEventBeyondWindowIsCountedAndMonotonicityPreserved) {
  StreamingEventSorter<MockEvent> sorter(500'000'000LL);  // 0.5 s window
  std::vector<int64_t> out_ts;

  EXPECT_TRUE(sorter.Push(1'000'000'000LL, 0, MockEvent{1'000'000'000LL, 0, 1}));
  EXPECT_TRUE(sorter.Push(2'000'000'000LL, 0, MockEvent{2'000'000'000LL, 0, 2}));
  // Watermark = 2.0s - 0.5s = 1.5s => 1.0s event is released!
  sorter.DrainReady([&](MockEvent&& ev) { out_ts.push_back(ev.timestamp_ns); });
  ASSERT_EQ(out_ts.size(), 1u);
  EXPECT_EQ(out_ts[0], 1'000'000'000LL);

  // Now an event arrives at 0.8s (< last_released = 1.0s): must be rejected & counted
  EXPECT_FALSE(sorter.Push(800'000'000LL, 0, MockEvent{800'000'000LL, 0, 3}));
  EXPECT_EQ(sorter.stats().late_dropped, 1u);
  EXPECT_EQ(sorter.stats().max_lateness_ns, 200'000'000LL);

  sorter.DrainAll([&](MockEvent&& ev) { out_ts.push_back(ev.timestamp_ns); });
  ASSERT_EQ(out_ts.size(), 2u);
  EXPECT_LE(out_ts[0], out_ts[1]);
}

}  // namespace
}  // namespace omnicarto_tools
