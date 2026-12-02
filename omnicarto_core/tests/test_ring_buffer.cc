#include <atomic>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "omnicarto/common/ring_buffer.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {
namespace common {
namespace {

TEST(RingBufferTest, FixedCapacityWrapAroundAndBinarySearchRange) {
  RingBuffer<StampedPose, 8> buffer;
  EXPECT_TRUE(buffer.Empty());
  EXPECT_FALSE(buffer.Full());
  EXPECT_EQ(buffer.Size(), 0u);
  EXPECT_FALSE(buffer.Oldest().has_value());
  EXPECT_FALSE(buffer.Latest().has_value());

  // Push 12 elements (timestamps 100, 200, ..., 1200) -> oldest 4 evicted, [500..1200] retained
  for (int i = 1; i <= 12; ++i) {
    const Timestamp ts = static_cast<Timestamp>(i * 100);
    Pose3d pose(Eigen::Quaterniond::Identity(), Eigen::Vector3d(static_cast<double>(i), 0.0, 0.0));
    EXPECT_TRUE(buffer.Push(StampedPose(ts, pose)));
  }

  EXPECT_TRUE(buffer.Full());
  EXPECT_EQ(buffer.Size(), 8u);
  ASSERT_TRUE(buffer.OldestTimestamp().has_value());
  ASSERT_TRUE(buffer.LatestTimestamp().has_value());
  EXPECT_EQ(*buffer.OldestTimestamp(), 500);
  EXPECT_EQ(*buffer.LatestTimestamp(), 1200);

  // Closed interval [650, 1000] -> should return 700, 800, 900, 1000
  std::vector<StampedPose> reusable_out;
  reusable_out.reserve(8);
  const void* initial_data_ptr = reusable_out.data();
  buffer.ExtractRange(650, 1000, reusable_out);
  EXPECT_EQ(reusable_out.data(), initial_data_ptr);  // Zero heap reallocation!
  ASSERT_EQ(reusable_out.size(), 4u);
  EXPECT_EQ(reusable_out[0].timestamp_ns, 700);
  EXPECT_EQ(reusable_out[1].timestamp_ns, 800);
  EXPECT_EQ(reusable_out[2].timestamp_ns, 900);
  EXPECT_EQ(reusable_out[3].timestamp_ns, 1000);

  // Zero-allocation raw stack array extraction
  std::array<StampedPose, 8> stack_slice{};
  const size_t raw_count = buffer.ExtractRange(500, 600, stack_slice.data(), stack_slice.size());
  ASSERT_EQ(raw_count, 2u);
  EXPECT_EQ(stack_slice[0].timestamp_ns, 500);
  EXPECT_EQ(stack_slice[1].timestamp_ns, 600);

  // Invalid / out-of-range intervals
  EXPECT_TRUE(buffer.ExtractRange(900, 700).empty());
  EXPECT_TRUE(buffer.ExtractRange(100, 499).empty());
  EXPECT_TRUE(buffer.ExtractRange(1201, 2000).empty());

  // Bounding pair lookup for continuous-time interpolation
  StampedPose before;
  StampedPose after;
  ASSERT_TRUE(buffer.FindBoundingPair(850, before, after));
  EXPECT_EQ(before.timestamp_ns, 800);
  EXPECT_EQ(after.timestamp_ns, 900);

  ASSERT_TRUE(buffer.FindBoundingPair(800, before, after));
  EXPECT_EQ(before.timestamp_ns, 800);
  EXPECT_EQ(after.timestamp_ns, 800);

  EXPECT_FALSE(buffer.FindBoundingPair(499, before, after));
  EXPECT_FALSE(buffer.FindBoundingPair(1201, before, after));
}

TEST(RingBufferTest, OutOfOrderInsertionAndMonotonicGuard) {
  RingBuffer<sensor::ImuData, 5> buffer;

  auto make_imu = [](Timestamp ts) {
    sensor::ImuData imu;
    imu.timestamp_ns = ts;
    imu.linear_acceleration = Eigen::Vector3d(0.0, 0.0, 9.81);
    return imu;
  };

  EXPECT_TRUE(buffer.Push(make_imu(10)));
  EXPECT_TRUE(buffer.Push(make_imu(30)));
  EXPECT_TRUE(buffer.Push(make_imu(50)));
  // Out-of-order arrival within window
  EXPECT_TRUE(buffer.Push(make_imu(20)));
  EXPECT_TRUE(buffer.Push(make_imu(40)));

  // Buffer is now full: [10, 20, 30, 40, 50]
  // Stale sample older than oldest (5 < 10) must be rejected when full
  EXPECT_FALSE(buffer.Push(make_imu(5)));

  // Out-of-order arrival newer than oldest (35 in [10, 50]) evicts 10 -> [20, 30, 35, 40, 50]
  EXPECT_TRUE(buffer.Push(make_imu(35)));

  const auto all = buffer.ExtractRange(0, 100);
  ASSERT_EQ(all.size(), 5u);
  EXPECT_EQ(all[0].timestamp_ns, 20);
  EXPECT_EQ(all[1].timestamp_ns, 30);
  EXPECT_EQ(all[2].timestamp_ns, 35);
  EXPECT_EQ(all[3].timestamp_ns, 40);
  EXPECT_EQ(all[4].timestamp_ns, 50);

  // Strict monotonic push must reject clock regression
  EXPECT_FALSE(buffer.TryPushMonotonic(make_imu(49)));
  EXPECT_TRUE(buffer.TryPushMonotonic(make_imu(60)));
  EXPECT_EQ(*buffer.LatestTimestamp(), 60);
}

TEST(RingBufferTest, ConcurrentMultiThreadReadWriteStress) {
  constexpr size_t kBufferCap = 512;
  constexpr int kTotalWrites = 10000;
  constexpr int kNumReaders = 4;

  RingBuffer<sensor::UnifiedPoint, kBufferCap> ring_buffer;
  std::atomic<bool> writer_done{false};
  std::atomic<Timestamp> max_written_ts{0};

  std::thread writer([&]() {
    for (int i = 1; i <= kTotalWrites; ++i) {
      sensor::UnifiedPoint pt;
      pt.x = static_cast<float>(i);
      pt.y = static_cast<float>(-i);
      pt.z = 1.0f;
      pt.timestamp_ns = static_cast<Timestamp>(i) * 1000LL;
      pt.sensor_id = static_cast<uint16_t>(i % 2);
      ring_buffer.Push(pt);
      max_written_ts.store(pt.timestamp_ns, std::memory_order_release);
    }
    writer_done.store(true, std::memory_order_release);
  });

  std::vector<std::thread> readers;
  readers.reserve(kNumReaders);
  for (int r = 0; r < kNumReaders; ++r) {
    readers.emplace_back([&, r]() {
      std::vector<sensor::UnifiedPoint> slice;
      slice.reserve(kBufferCap);
      int queries = 0;
      while (!writer_done.load(std::memory_order_acquire) || queries < 50) {
        const Timestamp latest = max_written_ts.load(std::memory_order_acquire);
        if (latest > 50'000LL) {
          const Timestamp t_end = latest;
          const Timestamp t_start = latest - 100'000LL;
          ring_buffer.ExtractRange(t_start, t_end, slice);

          for (size_t i = 0; i < slice.size(); ++i) {
            EXPECT_GE(slice[i].timestamp_ns, t_start);
            EXPECT_LE(slice[i].timestamp_ns, t_end);
            if (i > 0) {
              EXPECT_LE(slice[i - 1].timestamp_ns, slice[i].timestamp_ns);
            }
          }
        }
        ++queries;
        if ((queries + r) % 32 == 0) {
          std::this_thread::yield();
        }
      }
    });
  }

  writer.join();
  for (auto& reader : readers) {
    reader.join();
  }

  EXPECT_EQ(ring_buffer.Size(), kBufferCap);
  EXPECT_EQ(*ring_buffer.LatestTimestamp(), static_cast<Timestamp>(kTotalWrites) * 1000LL);
}

}  // namespace
}  // namespace common
}  // namespace omnicarto
