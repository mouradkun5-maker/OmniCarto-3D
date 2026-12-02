#include <algorithm>
#include <cmath>
#include <random>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "omnicarto/common/logger.h"
#include "omnicarto/common/timer.h"
#include "omnicarto/frontend/spatial_map.h"

namespace omnicarto {
namespace frontend {
namespace {

TEST(IVoxMapTest, NearestNeighborAccuracyMatchesBruteForce) {
  IVoxConfig cfg;
  cfg.resolution_m = 1.0;
  cfg.max_voxels = 10000;
  cfg.max_points_per_voxel = 100;
  cfg.min_intra_voxel_point_dist_m = 0.0;  // Keep all generated points for exact brute-force check
  cfg.nearby_type = IVoxNearbyType::kNearby27;

  IVoxMap ivox(cfg);

  std::mt19937 rng(12345);
  std::uniform_real_distribution<double> coord_dist(-4.0, 4.0);

  std::vector<Eigen::Vector3d> cloud;
  cloud.reserve(3000);
  for (int i = 0; i < 3000; ++i) {
    cloud.emplace_back(coord_dist(rng), coord_dist(rng), coord_dist(rng));
  }
  ivox.AddPoints(cloud);
  EXPECT_EQ(ivox.Size(), 3000u);

  // With kNearby27 and search radius <= resolution_m (1.0m), 3x3x3 neighborhood covers 100% of
  // the Euclidean ball around any query point!
  std::vector<Eigen::Vector3d> ivox_knn;
  std::vector<double> ivox_sq_dists;
  for (int q_idx = 0; q_idx < 100; ++q_idx) {
    const Eigen::Vector3d query(coord_dist(rng) * 0.8, coord_dist(rng) * 0.8, coord_dist(rng) * 0.8);
    ivox.FindKNearest(query, 5, 1.0, ivox_knn, &ivox_sq_dists);

    // Brute-force ground truth within max_range = 1.0m
    std::vector<std::pair<double, Eigen::Vector3d>> bf;
    for (const auto& pt : cloud) {
      const double d2 = (pt - query).squaredNorm();
      if (d2 <= 1.0) {
        bf.emplace_back(d2, pt);
      }
    }
    std::sort(bf.begin(), bf.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    const size_t expected_k = std::min<size_t>(5, bf.size());

    ASSERT_EQ(ivox_knn.size(), expected_k);
    ASSERT_EQ(ivox_sq_dists.size(), expected_k);
    for (size_t k = 0; k < expected_k; ++k) {
      EXPECT_NEAR(ivox_sq_dists[k], bf[k].first, 1e-12);
      EXPECT_NEAR((ivox_knn[k] - bf[k].second).norm(), 0.0, 1e-12);
    }
  }
}

TEST(IVoxMapTest, LruEvictionStrictlyCapsVoxelAndPointMemory) {
  IVoxConfig cfg;
  cfg.resolution_m = 1.0;
  cfg.max_voxels = 50;
  cfg.max_points_per_voxel = 10;
  cfg.min_intra_voxel_point_dist_m = 0.05;
  cfg.nearby_type = IVoxNearbyType::kCenter;

  IVoxMap ivox(cfg);

  // Sweep along X from x = 0.5 to x = 199.5 (200 distinct voxels -> 4x capacity)
  for (int ix = 0; ix < 200; ++ix) {
    std::vector<Eigen::Vector3d> batch;
    batch.emplace_back(static_cast<double>(ix) + 0.5, 0.5, 0.5);
    batch.emplace_back(static_cast<double>(ix) + 0.6, 0.5, 0.5);
    ivox.AddPoints(batch);

    EXPECT_LE(ivox.VoxelCount(), cfg.max_voxels);
    EXPECT_LE(ivox.Size(), cfg.max_voxels * cfg.max_points_per_voxel);
  }

  EXPECT_EQ(ivox.VoxelCount(), 50u);

  // Old voxels [0..149] must have been evicted; recent voxels [150..199] must remain resident
  std::vector<Eigen::Vector3d> neighbors;
  ivox.FindKNearest(Eigen::Vector3d(10.5, 0.5, 0.5), 5, 0.5, neighbors);
  EXPECT_TRUE(neighbors.empty());

  ivox.FindKNearest(Eigen::Vector3d(195.5, 0.5, 0.5), 5, 0.5, neighbors);
  EXPECT_EQ(neighbors.size(), 2u);

  // Touching voxel 150 promotes it to MRU front so inserting 10 more new voxels does NOT evict 150
  ivox.AddPoints({Eigen::Vector3d(150.7, 0.5, 0.5)});
  for (int ix = 200; ix < 210; ++ix) {
    ivox.AddPoints({Eigen::Vector3d(static_cast<double>(ix) + 0.5, 0.5, 0.5)});
  }
  EXPECT_EQ(ivox.VoxelCount(), 50u);
  ivox.FindKNearest(Eigen::Vector3d(150.5, 0.5, 0.5), 5, 0.5, neighbors);
  EXPECT_EQ(neighbors.size(), 3u);

  ivox.Clear();
  EXPECT_EQ(ivox.Size(), 0u);
  EXPECT_EQ(ivox.VoxelCount(), 0u);
}

TEST(IVoxMapTest, ConcurrentMultiThreadedFindKNearestThroughput) {
  IVoxConfig cfg;
  cfg.resolution_m = 0.5;
  cfg.max_voxels = 50000;
  cfg.max_points_per_voxel = 20;
  cfg.nearby_type = IVoxNearbyType::kNearby19;
  IVoxMap ivox(cfg);

  // Populate dense 3D room surfaces (~30,000 points)
  std::vector<Eigen::Vector3d> map_pts;
  map_pts.reserve(30000);
  for (int i = -50; i <= 50; ++i) {
    for (int j = -50; j <= 50; ++j) {
      const double u = i * 0.15;
      const double v = j * 0.15;
      map_pts.emplace_back(u, v, -2.0);
      map_pts.emplace_back(u, -8.0, v * 0.4);
      map_pts.emplace_back(8.0, u, v * 0.4);
    }
  }
  ivox.AddPoints(map_pts);
  ASSERT_GT(ivox.Size(), 5000u);

  constexpr int kNumThreads = 8;
  constexpr int kQueriesPerThread = 5000;
  common::TimerCollector timer_collector;

  {
    common::ScopedTimer timer(timer_collector, "IVox_40k_Concurrent_5NN_Queries");
    std::vector<std::thread> workers;
    workers.reserve(kNumThreads);

    for (int t = 0; t < kNumThreads; ++t) {
      workers.emplace_back([&, t]() {
        std::vector<Eigen::Vector3d> knn;
        std::vector<double> d2;
        knn.reserve(5);
        d2.reserve(5);
        for (int q = 0; q < kQueriesPerThread; ++q) {
          const double x = -5.0 + 10.0 * ((q % 100) / 100.0);
          const double y = -5.0 + 10.0 * (((q / 100) + t) % 50) / 50.0;
          ivox.FindKNearest(Eigen::Vector3d(x, y, -1.98), 5, 1.5, knn, &d2);
          ASSERT_EQ(knn.size(), 5u);
          for (size_t i = 1; i < d2.size(); ++i) {
            EXPECT_LE(d2[i - 1], d2[i]);
          }
        }
      });
    }
    for (auto& w : workers) {
      w.join();
    }
  }

  const auto summary = timer_collector.GetSummary("IVox_40k_Concurrent_5NN_Queries");
  OMNICARTO_LOG_INFO("[IVoxMapBenchmark] {} concurrent 5-NN queries across {} threads took {:.3f} ms.",
                     kNumThreads * kQueriesPerThread, kNumThreads, summary.mean_ms);
}

}  // namespace
}  // namespace frontend
}  // namespace omnicarto
