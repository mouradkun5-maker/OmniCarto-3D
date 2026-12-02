#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/backend/factor_graph_optimizer.h"
#include "omnicarto/backend/global_descriptor.h"
#include "omnicarto/backend/landmark_manager.h"
#include "omnicarto/backend/pose_graph_backend.h"
#include "omnicarto/backend/submap_manager.h"
#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"

namespace omnicarto {
namespace io {

inline constexpr uint32_t kOmapFormatVersion = 1u;

enum class CompressionType : uint8_t {
  kNone = 0,
  kZstd = 1,
  kLz4 = 2,
  kZlib = 3,
};

// Pluggable lossless byte-block compression codec interface for `.omap` streams.
// Thread-safety: Implementations must be Thread-safe (stateless per call).
class CompressionCodecInterface {
 public:
  virtual ~CompressionCodecInterface() = default;

  virtual CompressionType type() const noexcept = 0;
  virtual const char* name() const noexcept = 0;

  virtual bool Compress(const uint8_t* input,
                        size_t input_size,
                        std::vector<uint8_t>& output,
                        std::string* error_msg = nullptr) const = 0;

  virtual bool Decompress(const uint8_t* input,
                          size_t input_size,
                          size_t expected_uncompressed_size,
                          std::vector<uint8_t>& output,
                          std::string* error_msg = nullptr) const = 0;
};

// Returns true if the requested compression codec was linked at compile time.
bool IsCompressionAvailable(CompressionType type) noexcept;

// Selects the highest-throughput lossless codec available in the build (Zstd -> LZ4 -> Zlib -> Raw).
CompressionType DefaultCompressionType() noexcept;

// Factory creating a concrete lossless codec instance; returns nullptr if unavailable.
std::unique_ptr<CompressionCodecInterface> CreateCompressionCodec(CompressionType type);

// -----------------------------------------------------------------------------
// Self-Contained `.omap` Data Model (analogous to Cartographer `.pbstream`)
// Thread-safety: Thread-compatible (value semantics).
// -----------------------------------------------------------------------------

struct alignas(16) OmapHeader {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  uint32_t format_version{kOmapFormatVersion};
  int64_t created_unix_ns{0};
  config::PlatformType platform_type{config::PlatformType::kUgv};
  std::string map_frame_id{"map"};
  std::string description;

  bool has_geo_anchor{false};
  Eigen::Vector3d geo_anchor_lla_deg_m{Eigen::Vector3d::Zero()};  // WGS84 [lat_deg, lon_deg, alt_m]
  common::Pose3d T_enu_local{};
  bool map_in_enu_frame{false};
};

struct OmapPoseGraph {
  std::vector<backend::Keyframe> keyframes;
  std::vector<backend::ExportedBetweenEdge> edges;
};

struct OmapDescriptorEntry {
  uint64_t submap_id{0};
  backend::ScanContext3DData data{};
};

struct OmapDescriptorIndex {
  backend::ScanContext3DConfig sc_config{};
  std::vector<OmapDescriptorEntry> entries;
};

struct OmapLandmarkDatabase {
  std::vector<backend::ExportedLandmark6D> landmarks_6d;
  std::vector<backend::ExportedLandmark3D> landmarks_3d;
};

struct alignas(16) OmapData {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  OmapHeader header{};
  OmapPoseGraph pose_graph{};
  std::vector<backend::Submap> submaps;
  std::unordered_map<uint64_t, std::vector<float>> submap_point_intensities;
  OmapDescriptorIndex descriptor_index{};
  OmapLandmarkDatabase landmark_database{};

  size_t TotalSubmapPoints() const noexcept;
};

// Extracts a complete self-contained OmapData snapshot from a live/finished PoseGraphBackend.
OmapData ExportOmapFromBackend(
    const backend::PoseGraphBackend& backend,
    config::PlatformType platform_type = config::PlatformType::kUgv,
    const std::string& description = "");

// Reconstructs a ready-to-query ScanContext3D descriptor index from `OmapData::descriptor_index`.
std::shared_ptr<backend::ScanContext3D> BuildDescriptorIndexFromOmap(const OmapData& map);

// Serializes `OmapData` into an in-memory `.omap` binary buffer using Protobuf + chunk compression.
bool SerializeOmapToBytes(const OmapData& data,
                          std::vector<uint8_t>& out_bytes,
                          CompressionType compression = DefaultCompressionType(),
                          const CompressionCodecInterface* custom_codec = nullptr,
                          std::string* error_msg = nullptr);

// Deserializes `OmapData` from an in-memory `.omap` binary buffer (verifying magic & CRC32).
bool DeserializeOmapFromBytes(const uint8_t* bytes,
                              size_t num_bytes,
                              OmapData& out_data,
                              const CompressionCodecInterface* custom_codec = nullptr,
                              std::string* error_msg = nullptr);

// Writes `OmapData` atomically to a `.omap` binary file on disk.
bool SaveOmap(const std::string& file_path,
              const OmapData& data,
              CompressionType compression = DefaultCompressionType(),
              std::string* error_msg = nullptr);

// Loads `OmapData` from a `.omap` binary file on disk.
bool LoadOmap(const std::string& file_path,
              OmapData& out_data,
              std::string* error_msg = nullptr);

// -----------------------------------------------------------------------------
// Colored Point Cloud Export (PCD / PLY) & Spatial Cropping Utilities
// -----------------------------------------------------------------------------

enum class CloudColorMode : uint8_t {
  kElevation = 0,
  kIntensity = 1,
};

// Exports the global merged map point cloud to a standard PCL v0.7 `.pcd` file colored by
// elevation (Jet colormap) or intensity. If `voxel_downsample_m > 0`, applies voxel filtering.
bool ExportOmapToPcd(const OmapData& map,
                     const std::string& pcd_path,
                     CloudColorMode color_mode = CloudColorMode::kElevation,
                     double voxel_downsample_m = 0.0,
                     bool binary_format = false,
                     std::string* error_msg = nullptr);

// Exports the global merged map point cloud to a standard `.ply` mesh/cloud file colored by
// elevation or intensity.
bool ExportOmapToPly(const OmapData& map,
                     const std::string& ply_path,
                     CloudColorMode color_mode = CloudColorMode::kElevation,
                     double voxel_downsample_m = 0.0,
                     bool binary_little_endian = false,
                     std::string* error_msg = nullptr);

// Crops submap point clouds, keyframes, edges, descriptors, and landmarks to an axis-aligned
// bounding box `[min_bound, max_bound]` in the global map frame.
OmapData CropOmapByBounds(const OmapData& map,
                          const Eigen::Vector3d& min_bound,
                          const Eigen::Vector3d& max_bound);

}  // namespace io
}  // namespace omnicarto
