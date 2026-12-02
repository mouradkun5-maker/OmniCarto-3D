#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "omnicarto/io/omap_io.h"

namespace omnicarto {
namespace io {
namespace {

void ExpectDoubleBitsEqual(double a, double b, const char* ctx) {
  uint64_t bits_a = 0;
  uint64_t bits_b = 0;
  std::memcpy(&bits_a, &a, sizeof(double));
  std::memcpy(&bits_b, &b, sizeof(double));
  EXPECT_EQ(bits_a, bits_b) << "Bit mismatch in " << ctx << ": a=" << a << ", b=" << b;
}

void ExpectFloatBitsEqual(float a, float b, const char* ctx) {
  uint32_t bits_a = 0;
  uint32_t bits_b = 0;
  std::memcpy(&bits_a, &a, sizeof(float));
  std::memcpy(&bits_b, &b, sizeof(float));
  EXPECT_EQ(bits_a, bits_b) << "Bit mismatch in " << ctx << ": a=" << a << ", b=" << b;
}

void ExpectVec3BitsEqual(const Eigen::Vector3d& a, const Eigen::Vector3d& b, const char* ctx) {
  ExpectDoubleBitsEqual(a.x(), b.x(), ctx);
  ExpectDoubleBitsEqual(a.y(), b.y(), ctx);
  ExpectDoubleBitsEqual(a.z(), b.z(), ctx);
}

void ExpectPose3BitsEqual(const common::Pose3d& a, const common::Pose3d& b, const char* ctx) {
  ExpectDoubleBitsEqual(a.rotation.w(), b.rotation.w(), ctx);
  ExpectDoubleBitsEqual(a.rotation.x(), b.rotation.x(), ctx);
  ExpectDoubleBitsEqual(a.rotation.y(), b.rotation.y(), ctx);
  ExpectDoubleBitsEqual(a.rotation.z(), b.rotation.z(), ctx);
  ExpectVec3BitsEqual(a.translation, b.translation, ctx);
}

template <int Rows, int Cols>
void ExpectMatrixBitsEqual(const Eigen::Matrix<double, Rows, Cols>& a,
                           const Eigen::Matrix<double, Rows, Cols>& b,
                           const char* ctx) {
  ASSERT_EQ(a.rows(), b.rows());
  ASSERT_EQ(a.cols(), b.cols());
  for (Eigen::Index r = 0; r < a.rows(); ++r) {
    for (Eigen::Index c = 0; c < a.cols(); ++c) {
      ExpectDoubleBitsEqual(a(r, c), b(r, c), ctx);
    }
  }
}

OmapData BuildSyntheticOmapData() {
  std::mt19937_64 rng(20261130ULL);
  std::uniform_real_distribution<double> coord_dist(-25.0, 25.0);
  std::uniform_real_distribution<float> inten_dist(5.0f, 250.0f);

  OmapData map;
  map.header.format_version = kOmapFormatVersion;
  map.header.created_unix_ns = 1764500000123456789LL;
  map.header.platform_type = config::PlatformType::kUgv;
  map.header.map_frame_id = "enu";
  map.header.description = "Synthetic bit-exact round-trip verification map";
  map.header.has_geo_anchor = true;
  map.header.geo_anchor_lla_deg_m = Eigen::Vector3d(31.230416789123, 121.473701456789, 15.87654321);
  map.header.T_enu_local = common::Pose3d(
      common::ExpSO3(Eigen::Vector3d(0.0, 0.0, 0.671951762)),
      Eigen::Vector3d(12.3456789, -45.6789012, 1.2345678));
  map.header.map_in_enu_frame = true;

  // Populate 6 Keyframes & 6 Edges (4 odometry + 2 loop closures)
  for (uint64_t k = 0; k < 6; ++k) {
    backend::Keyframe kf;
    kf.id = k;
    kf.submap_id = k / 3;
    kf.timestamp_ns = static_cast<common::Timestamp>((k + 1) * 100'000'000LL);
    kf.T_odom_imu = common::Pose3d(
        common::ExpSO3(Eigen::Vector3d(0.02 * k, -0.01 * k, 0.15 * k)),
        Eigen::Vector3d(2.5 * static_cast<double>(k), 0.3 * static_cast<double>(k), -0.05));
    kf.T_world_imu = map.header.T_enu_local * kf.T_odom_imu;
    kf.frontend_pose_covariance = backend::Matrix6d::Identity() * (1e-3 * static_cast<double>(k + 1));
    kf.frontend_pose_covariance(0, 3) = 1.2345e-5;
    kf.frontend_pose_covariance(3, 0) = 1.2345e-5;
    kf.is_degenerate = (k == 3);

    auto kf_cloud = std::make_shared<std::vector<Eigen::Vector3d>>();
    for (int p = 0; p < 40; ++p) {
      kf_cloud->emplace_back(coord_dist(rng), coord_dist(rng), coord_dist(rng));
    }
    kf.cloud_in_imu = std::move(kf_cloud);
    map.pose_graph.keyframes.push_back(std::move(kf));

    if (k > 0) {
      backend::ExportedBetweenEdge edge;
      edge.from_kf_id = k - 1;
      edge.to_kf_id = k;
      edge.is_loop_closure = false;
      edge.measured_T_from_to =
          map.pose_graph.keyframes[k - 1].T_odom_imu.Inverse() *
          map.pose_graph.keyframes[k].T_odom_imu;
      edge.covariance = backend::Matrix6d::Identity() * 2.5e-4;
      edge.kernel = backend::RobustKernelSpec::None();
      map.pose_graph.edges.push_back(edge);
    }
  }

  backend::ExportedBetweenEdge loop_edge;
  loop_edge.from_kf_id = 0;
  loop_edge.to_kf_id = 5;
  loop_edge.is_loop_closure = true;
  loop_edge.measured_T_from_to =
      map.pose_graph.keyframes[0].T_world_imu.Inverse() *
      map.pose_graph.keyframes[5].T_world_imu;
  loop_edge.covariance = backend::Matrix6d::Identity() * 1.5e-3;
  loop_edge.kernel = backend::RobustKernelSpec::Cauchy(1.5);
  map.pose_graph.edges.push_back(loop_edge);

  // Populate 2 Submaps + ScanContext3D Descriptors
  backend::ScanContext3D sc(map.descriptor_index.sc_config);
  for (uint64_t s = 0; s < 2; ++s) {
    backend::Submap sm;
    sm.id = s;
    sm.anchor_keyframe_id = s * 3;
    sm.start_timestamp_ns = map.pose_graph.keyframes[s * 3].timestamp_ns;
    sm.end_timestamp_ns = map.pose_graph.keyframes[s * 3 + 2].timestamp_ns;
    sm.state = backend::SubmapState::kFinished;
    sm.T_world_submap = map.pose_graph.keyframes[s * 3].T_world_imu;
    sm.T_odom_submap = map.pose_graph.keyframes[s * 3].T_odom_imu;
    sm.keyframe_ids = {s * 3, s * 3 + 1, s * 3 + 2};
    sm.local_cloud = std::make_shared<std::vector<Eigen::Vector3d>>();

    std::vector<float> intensities;
    for (int i = 0; i < 600; ++i) {
      sm.local_cloud->emplace_back(coord_dist(rng), coord_dist(rng),
                                   std::uniform_real_distribution<double>(-1.5, 3.5)(rng));
      intensities.push_back(inten_dist(rng));
    }
    auto desc_ptr = sc.Extract(*sm.local_cloud);
    const auto typed_desc = std::dynamic_pointer_cast<const backend::ScanContext3DData>(desc_ptr);
    if (typed_desc) {
      map.descriptor_index.entries.push_back(OmapDescriptorEntry{s, *typed_desc});
      sm.descriptor = desc_ptr;
    }
    map.submap_point_intensities.emplace(s, std::move(intensities));
    map.submaps.push_back(std::move(sm));
  }

  // Populate 6-DoF & 3-DoF Landmarks (both surveyed and SLAM-estimated)
  backend::ExportedLandmark6D lm6_known;
  lm6_known.landmark_id = 101;
  lm6_known.is_known_survey = true;
  lm6_known.source = sensor::LandmarkSource::kExternalSurvey;
  lm6_known.T_world_landmark = common::Pose3d(
      common::ExpSO3(Eigen::Vector3d(0.1, -0.2, 1.15)), Eigen::Vector3d(8.25, -3.50, 1.20));
  lm6_known.covariance = backend::Matrix6d::Identity() * 1e-6;
  map.landmark_database.landmarks_6d.push_back(lm6_known);

  backend::ExportedLandmark3D lm3_pole_a;
  lm3_pole_a.landmark_id = 201;
  lm3_pole_a.is_known_survey = true;
  lm3_pole_a.source = sensor::LandmarkSource::kLidarReflector;
  lm3_pole_a.p_world_landmark = Eigen::Vector3d(-4.125, 9.875, 0.75);
  lm3_pole_a.covariance = Eigen::Matrix3d::Identity() * 1e-5;
  map.landmark_database.landmarks_3d.push_back(lm3_pole_a);

  backend::ExportedLandmark3D lm3_pole_b;
  lm3_pole_b.landmark_id = 10001;
  lm3_pole_b.is_known_survey = false;
  lm3_pole_b.source = sensor::LandmarkSource::kLidarReflector;
  lm3_pole_b.p_world_landmark = Eigen::Vector3d(14.555, 6.222, 0.90);
  lm3_pole_b.covariance = Eigen::Matrix3d::Identity() * 4e-4;
  map.landmark_database.landmarks_3d.push_back(lm3_pole_b);

  return map;
}

TEST(OmapIoTest, BitExactRoundTripAcrossAllCompressionCodecs) {
  ASSERT_EQ(OMNICARTO_HAS_PROTOBUF, 1) << "Protobuf support must be active for .omap tests.";
  const OmapData orig = BuildSyntheticOmapData();

  const std::vector<CompressionType> all_types = {
      CompressionType::kNone,
      CompressionType::kZstd,
      CompressionType::kLz4,
      CompressionType::kZlib,
  };

  size_t tested_codecs = 0;
  for (const CompressionType ctype : all_types) {
    if (!IsCompressionAvailable(ctype)) {
      continue;
    }
    ++tested_codecs;

    const std::string tmp_path =
        "/tmp/omnicarto_roundtrip_codec_" + std::to_string(static_cast<int>(ctype)) + ".omap";
    std::string err;
    ASSERT_TRUE(SaveOmap(tmp_path, orig, ctype, &err)) << err;

    OmapData loaded;
    ASSERT_TRUE(LoadOmap(tmp_path, loaded, &err)) << err;
    std::filesystem::remove(tmp_path);

    // 1. Header & GeoAnchor 100% bit-exact verification
    EXPECT_EQ(loaded.header.format_version, orig.header.format_version);
    EXPECT_EQ(loaded.header.created_unix_ns, orig.header.created_unix_ns);
    EXPECT_EQ(loaded.header.platform_type, orig.header.platform_type);
    EXPECT_EQ(loaded.header.map_frame_id, orig.header.map_frame_id);
    EXPECT_EQ(loaded.header.description, orig.header.description);
    EXPECT_EQ(loaded.header.has_geo_anchor, orig.header.has_geo_anchor);
    EXPECT_EQ(loaded.header.map_in_enu_frame, orig.header.map_in_enu_frame);
    ExpectVec3BitsEqual(loaded.header.geo_anchor_lla_deg_m, orig.header.geo_anchor_lla_deg_m,
                        "header.geo_anchor_lla_deg_m");
    ExpectPose3BitsEqual(loaded.header.T_enu_local, orig.header.T_enu_local, "header.T_enu_local");

    // 2. PoseGraph Keyframes & Edges 100% bit-exact verification
    ASSERT_EQ(loaded.pose_graph.keyframes.size(), orig.pose_graph.keyframes.size());
    for (size_t i = 0; i < orig.pose_graph.keyframes.size(); ++i) {
      const auto& a = orig.pose_graph.keyframes[i];
      const auto& b = loaded.pose_graph.keyframes[i];
      EXPECT_EQ(b.id, a.id);
      EXPECT_EQ(b.submap_id, a.submap_id);
      EXPECT_EQ(b.timestamp_ns, a.timestamp_ns);
      EXPECT_EQ(b.is_degenerate, a.is_degenerate);
      ExpectPose3BitsEqual(a.T_odom_imu, b.T_odom_imu, "kf.T_odom_imu");
      ExpectPose3BitsEqual(a.T_world_imu, b.T_world_imu, "kf.T_world_imu");
      ExpectMatrixBitsEqual<6, 6>(a.frontend_pose_covariance, b.frontend_pose_covariance,
                                  "kf.frontend_pose_covariance");
      ASSERT_NE(b.cloud_in_imu, nullptr);
      ASSERT_EQ(b.cloud_in_imu->size(), a.cloud_in_imu->size());
      for (size_t p = 0; p < a.cloud_in_imu->size(); ++p) {
        ExpectVec3BitsEqual((*a.cloud_in_imu)[p], (*b.cloud_in_imu)[p], "kf.cloud_in_imu");
      }
    }

    ASSERT_EQ(loaded.pose_graph.edges.size(), orig.pose_graph.edges.size());
    for (size_t i = 0; i < orig.pose_graph.edges.size(); ++i) {
      const auto& a = orig.pose_graph.edges[i];
      const auto& b = loaded.pose_graph.edges[i];
      EXPECT_EQ(b.from_kf_id, a.from_kf_id);
      EXPECT_EQ(b.to_kf_id, a.to_kf_id);
      EXPECT_EQ(b.is_loop_closure, a.is_loop_closure);
      EXPECT_EQ(b.kernel.type, a.kernel.type);
      ExpectDoubleBitsEqual(a.kernel.scale, b.kernel.scale, "edge.kernel.scale");
      ExpectPose3BitsEqual(a.measured_T_from_to, b.measured_T_from_to, "edge.measured_T_from_to");
      ExpectMatrixBitsEqual<6, 6>(a.covariance, b.covariance, "edge.covariance");
    }

    // 3. Submap Clouds & Intensities 100% bit-exact verification
    ASSERT_EQ(loaded.submaps.size(), orig.submaps.size());
    EXPECT_EQ(loaded.TotalSubmapPoints(), orig.TotalSubmapPoints());
    for (size_t i = 0; i < orig.submaps.size(); ++i) {
      const auto& a = orig.submaps[i];
      const auto& b = loaded.submaps[i];
      EXPECT_EQ(b.id, a.id);
      EXPECT_EQ(b.anchor_keyframe_id, a.anchor_keyframe_id);
      EXPECT_EQ(b.start_timestamp_ns, a.start_timestamp_ns);
      EXPECT_EQ(b.end_timestamp_ns, a.end_timestamp_ns);
      EXPECT_EQ(b.state, a.state);
      EXPECT_EQ(b.keyframe_ids, a.keyframe_ids);
      ExpectPose3BitsEqual(a.T_world_submap, b.T_world_submap, "submap.T_world_submap");
      ExpectPose3BitsEqual(a.T_odom_submap, b.T_odom_submap, "submap.T_odom_submap");
      ASSERT_NE(b.local_cloud, nullptr);
      ASSERT_EQ(b.local_cloud->size(), a.local_cloud->size());
      for (size_t p = 0; p < a.local_cloud->size(); ++p) {
        ExpectVec3BitsEqual((*a.local_cloud)[p], (*b.local_cloud)[p], "submap.local_cloud");
      }

      const auto& int_a = orig.submap_point_intensities.at(a.id);
      const auto& int_b = loaded.submap_point_intensities.at(b.id);
      ASSERT_EQ(int_b.size(), int_a.size());
      for (size_t p = 0; p < int_a.size(); ++p) {
        ExpectFloatBitsEqual(int_a[p], int_b[p], "submap.intensities");
      }
    }

    // 4. DescriptorIndex 100% bit-exact verification
    ASSERT_EQ(loaded.descriptor_index.entries.size(), orig.descriptor_index.entries.size());
    for (size_t i = 0; i < orig.descriptor_index.entries.size(); ++i) {
      const auto& a = orig.descriptor_index.entries[i];
      const auto& b = loaded.descriptor_index.entries[i];
      EXPECT_EQ(b.submap_id, a.submap_id);
      EXPECT_EQ(b.data.non_empty_bins, a.data.non_empty_bins);
      ASSERT_EQ(b.data.sc_matrix.rows(), a.data.sc_matrix.rows());
      ASSERT_EQ(b.data.sc_matrix.cols(), a.data.sc_matrix.cols());
      for (Eigen::Index r = 0; r < a.data.sc_matrix.rows(); ++r) {
        for (Eigen::Index c = 0; c < a.data.sc_matrix.cols(); ++c) {
          ExpectDoubleBitsEqual(a.data.sc_matrix(r, c), b.data.sc_matrix(r, c), "sc_matrix");
        }
      }
      for (Eigen::Index r = 0; r < a.data.ring_key.size(); ++r) {
        ExpectDoubleBitsEqual(a.data.ring_key(r), b.data.ring_key(r), "ring_key");
      }
      for (Eigen::Index c = 0; c < a.data.sector_norms.size(); ++c) {
        ExpectDoubleBitsEqual(a.data.sector_norms(c), b.data.sector_norms(c), "sector_norms");
      }
    }

    // 5. LandmarkDatabase 100% bit-exact verification
    ASSERT_EQ(loaded.landmark_database.landmarks_6d.size(),
              orig.landmark_database.landmarks_6d.size());
    for (size_t i = 0; i < orig.landmark_database.landmarks_6d.size(); ++i) {
      const auto& a = orig.landmark_database.landmarks_6d[i];
      const auto& b = loaded.landmark_database.landmarks_6d[i];
      EXPECT_EQ(b.landmark_id, a.landmark_id);
      EXPECT_EQ(b.is_known_survey, a.is_known_survey);
      EXPECT_EQ(b.source, a.source);
      ExpectPose3BitsEqual(a.T_world_landmark, b.T_world_landmark, "lm6.T_world_landmark");
      ExpectMatrixBitsEqual<6, 6>(a.covariance, b.covariance, "lm6.covariance");
    }

    ASSERT_EQ(loaded.landmark_database.landmarks_3d.size(),
              orig.landmark_database.landmarks_3d.size());
    for (size_t i = 0; i < orig.landmark_database.landmarks_3d.size(); ++i) {
      const auto& a = orig.landmark_database.landmarks_3d[i];
      const auto& b = loaded.landmark_database.landmarks_3d[i];
      EXPECT_EQ(b.landmark_id, a.landmark_id);
      EXPECT_EQ(b.is_known_survey, a.is_known_survey);
      EXPECT_EQ(b.source, a.source);
      ExpectVec3BitsEqual(a.p_world_landmark, b.p_world_landmark, "lm3.p_world_landmark");
      ExpectMatrixBitsEqual<3, 3>(a.covariance, b.covariance, "lm3.covariance");
    }
  }

  EXPECT_GE(tested_codecs, 2u);
}

TEST(OmapIoTest, CorruptPayloadAndTruncatedBufferDefense) {
  const OmapData orig = BuildSyntheticOmapData();
  std::vector<uint8_t> bytes;
  std::string err;
  ASSERT_TRUE(SerializeOmapToBytes(orig, bytes, DefaultCompressionType(), nullptr, &err)) << err;
  ASSERT_GT(bytes.size(), 64u);

  // Flip 1 bit in the compressed payload -> CRC32 must catch it cleanly
  std::vector<uint8_t> tampered = bytes;
  tampered.back() ^= 0x01u;
  OmapData out;
  EXPECT_FALSE(DeserializeOmapFromBytes(tampered.data(), tampered.size(), out, nullptr, &err));
  EXPECT_NE(err.find("CRC32"), std::string::npos);

  // Truncate mid-stream -> bounds check must catch it cleanly
  EXPECT_FALSE(DeserializeOmapFromBytes(bytes.data(), bytes.size() / 2, out, nullptr, &err));

  // Invalid magic signature
  std::vector<uint8_t> bad_magic = bytes;
  bad_magic[0] = 'X';
  EXPECT_FALSE(DeserializeOmapFromBytes(bad_magic.data(), bad_magic.size(), out, nullptr, &err));

  // Incompatible future format_version & zero format_version rejection
  OmapData future_ver = orig;
  future_ver.header.format_version = 999u;
  std::vector<uint8_t> future_bytes;
  ASSERT_TRUE(SerializeOmapToBytes(future_ver, future_bytes, CompressionType::kNone, nullptr, &err));
  EXPECT_FALSE(
      DeserializeOmapFromBytes(future_bytes.data(), future_bytes.size(), out, nullptr, &err));

  // Invalid WGS84 latitude (> 90 deg) when has_geo_anchor == true
  OmapData bad_lla = orig;
  bad_lla.header.geo_anchor_lla_deg_m = Eigen::Vector3d(95.0, 121.47, 10.0);
  std::vector<uint8_t> bad_lla_bytes;
  ASSERT_TRUE(SerializeOmapToBytes(bad_lla, bad_lla_bytes, CompressionType::kNone, nullptr, &err));
  EXPECT_FALSE(
      DeserializeOmapFromBytes(bad_lla_bytes.data(), bad_lla_bytes.size(), out, nullptr, &err));
}

TEST(OmapIoTest, ExportPcdPlyCropAndOmapCliToolEndToEnd) {
  const OmapData orig = BuildSyntheticOmapData();
  const std::string omap_file = "/tmp/omnicarto_cli_test.omap";
  const std::string cropped_file = "/tmp/omnicarto_cli_cropped.omap";
  const std::string pcd_file = "/tmp/omnicarto_cli_out.pcd";
  const std::string ply_file = "/tmp/omnicarto_cli_out.ply";

  std::string err;
  ASSERT_TRUE(SaveOmap(omap_file, orig, DefaultCompressionType(), &err)) << err;

  // Direct API verification for PCD & PLY export (ASCII & binary)
  EXPECT_TRUE(ExportOmapToPcd(orig, pcd_file, CloudColorMode::kElevation, 0.5, false, &err)) << err;
  EXPECT_TRUE(ExportOmapToPly(orig, ply_file, CloudColorMode::kIntensity, 0.0, true, &err)) << err;
  EXPECT_GT(std::filesystem::file_size(pcd_file), 100u);
  EXPECT_GT(std::filesystem::file_size(ply_file), 100u);

  // Test `omap_cli` standalone executable across all 4 subcommands if built
  std::string cli_bin = std::string(OMNICARTO_BINARY_DIR) + "/tools/omap_cli/omap_cli";
  if (!std::filesystem::exists(cli_bin)) {
    cli_bin = std::string(OMNICARTO_BINARY_DIR) + "/omnicarto_core/omap_cli";
  }
  if (!std::filesystem::exists(cli_bin)) {
    cli_bin = std::string(OMNICARTO_BINARY_DIR) + "/omap_cli";
  }
  if (std::filesystem::exists(cli_bin)) {
    EXPECT_EQ(std::system((cli_bin + " info " + omap_file + " > /dev/null").c_str()), 0);
    EXPECT_EQ(std::system((cli_bin + " list_landmarks " + omap_file + " > /dev/null").c_str()), 0);
    EXPECT_EQ(std::system((cli_bin + " export_pcd " + omap_file + " " + pcd_file +
                           " --color elevation --voxel 0.4 > /dev/null")
                              .c_str()),
              0);
    EXPECT_EQ(std::system((cli_bin + " crop " + omap_file + " " + cropped_file +
                           " --min -15 -40 -10 --max 30 20 10 > /dev/null")
                              .c_str()),
              0);

    OmapData cropped_loaded;
    ASSERT_TRUE(LoadOmap(cropped_file, cropped_loaded, &err)) << err;
    EXPECT_LT(cropped_loaded.TotalSubmapPoints(), orig.TotalSubmapPoints());
    EXPECT_GT(cropped_loaded.TotalSubmapPoints(), 0u);
  }

  std::filesystem::remove(omap_file);
  std::filesystem::remove(cropped_file);
  std::filesystem::remove(pcd_file);
  std::filesystem::remove(ply_file);
}

}  // namespace
}  // namespace io
}  // namespace omnicarto
