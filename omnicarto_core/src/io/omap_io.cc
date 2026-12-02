#include "omnicarto/io/omap_io.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <unordered_set>

#if OMNICARTO_HAS_ZSTD
#include <zstd.h>
#endif

#if OMNICARTO_HAS_LZ4
#include <lz4.h>
#endif

#if OMNICARTO_HAS_ZLIB
#include <zlib.h>
#endif

#if OMNICARTO_HAS_PROTOBUF
#include "omap.pb.h"
#endif

namespace omnicarto {
namespace io {

namespace {

// 8-byte binary magic signature: "OMAP3D\x00\x01"
constexpr std::array<uint8_t, 8> kOmapFileMagic = {'O', 'M', 'A', 'P', '3', 'D', 0x00, 0x01};

enum class ChunkTag : uint8_t {
  kHeader = 1,
  kPoseGraph = 2,
  kSubmapCollection = 3,
  kDescriptorIndex = 4,
  kLandmarkDatabase = 5,
};

// Standard IEEE 802.3 CRC32 for bit-corruption verification of compressed `.omap` blocks.
uint32_t ComputeCrc32(const uint8_t* data, size_t len) noexcept {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint32_t>(data[i]);
    for (int bit = 0; bit < 8; ++bit) {
      const uint32_t mask = -(crc & 1u);
      crc = (crc >> 1) ^ (0xEDB88320u & mask);
    }
  }
  return ~crc;
}

void AppendLeU32(std::vector<uint8_t>& buf, uint32_t v) {
  for (int i = 0; i < 4; ++i) {
    buf.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFu));
  }
}

void AppendLeU64(std::vector<uint8_t>& buf, uint64_t v) {
  for (int i = 0; i < 8; ++i) {
    buf.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFu));
  }
}

bool ReadLeU32(const uint8_t* data, size_t size, size_t& offset, uint32_t& out) noexcept {
  if (offset + 4 > size) {
    return false;
  }
  uint32_t v = 0;
  for (int i = 0; i < 4; ++i) {
    v |= static_cast<uint32_t>(data[offset + static_cast<size_t>(i)]) << (8 * i);
  }
  offset += 4;
  out = v;
  return true;
}

bool ReadLeU64(const uint8_t* data, size_t size, size_t& offset, uint64_t& out) noexcept {
  if (offset + 8 > size) {
    return false;
  }
  uint64_t v = 0;
  for (int i = 0; i < 8; ++i) {
    v |= static_cast<uint64_t>(data[offset + static_cast<size_t>(i)]) << (8 * i);
  }
  offset += 8;
  out = v;
  return true;
}

// -----------------------------------------------------------------------------
// Concrete Lossless Compression Codecs
// -----------------------------------------------------------------------------

class RawCompressionCodec final : public CompressionCodecInterface {
 public:
  CompressionType type() const noexcept override { return CompressionType::kNone; }
  const char* name() const noexcept override { return "raw"; }

  bool Compress(const uint8_t* input,
                size_t input_size,
                std::vector<uint8_t>& output,
                std::string* /*error_msg*/) const override {
    output.assign(input, input + input_size);
    return true;
  }

  bool Decompress(const uint8_t* input,
                  size_t input_size,
                  size_t expected_uncompressed_size,
                  std::vector<uint8_t>& output,
                  std::string* error_msg) const override {
    if (input_size != expected_uncompressed_size) {
      if (error_msg != nullptr) {
        *error_msg = "Raw codec size mismatch.";
      }
      return false;
    }
    output.assign(input, input + input_size);
    return true;
  }
};

#if OMNICARTO_HAS_ZSTD
class ZstdCompressionCodec final : public CompressionCodecInterface {
 public:
  CompressionType type() const noexcept override { return CompressionType::kZstd; }
  const char* name() const noexcept override { return "zstd"; }

  bool Compress(const uint8_t* input,
                size_t input_size,
                std::vector<uint8_t>& output,
                std::string* error_msg) const override {
    const size_t bound = ZSTD_compressBound(input_size);
    output.resize(bound);
    const size_t written = ZSTD_compress(output.data(), output.size(), input, input_size, 3);
    if (ZSTD_isError(written)) {
      if (error_msg != nullptr) {
        *error_msg = std::string("ZSTD_compress failed: ") + ZSTD_getErrorName(written);
      }
      return false;
    }
    output.resize(written);
    return true;
  }

  bool Decompress(const uint8_t* input,
                  size_t input_size,
                  size_t expected_uncompressed_size,
                  std::vector<uint8_t>& output,
                  std::string* error_msg) const override {
    output.resize(expected_uncompressed_size);
    if (expected_uncompressed_size == 0) {
      return true;
    }
    const size_t decoded =
        ZSTD_decompress(output.data(), output.size(), input, input_size);
    if (ZSTD_isError(decoded) || decoded != expected_uncompressed_size) {
      if (error_msg != nullptr) {
        *error_msg = ZSTD_isError(decoded)
                         ? (std::string("ZSTD_decompress failed: ") + ZSTD_getErrorName(decoded))
                         : "ZSTD_decompress size mismatch.";
      }
      return false;
    }
    return true;
  }
};
#endif  // OMNICARTO_HAS_ZSTD

#if OMNICARTO_HAS_LZ4
class Lz4CompressionCodec final : public CompressionCodecInterface {
 public:
  CompressionType type() const noexcept override { return CompressionType::kLz4; }
  const char* name() const noexcept override { return "lz4"; }

  bool Compress(const uint8_t* input,
                size_t input_size,
                std::vector<uint8_t>& output,
                std::string* error_msg) const override {
    if (input_size > static_cast<size_t>(LZ4_MAX_INPUT_SIZE)) {
      if (error_msg != nullptr) {
        *error_msg = "Input exceeds LZ4_MAX_INPUT_SIZE.";
      }
      return false;
    }
    const int bound = LZ4_compressBound(static_cast<int>(input_size));
    output.resize(static_cast<size_t>(std::max(0, bound)));
    const int written = LZ4_compress_default(
        reinterpret_cast<const char*>(input),
        reinterpret_cast<char*>(output.data()),
        static_cast<int>(input_size),
        bound);
    if (written <= 0 && input_size > 0) {
      if (error_msg != nullptr) {
        *error_msg = "LZ4_compress_default failed.";
      }
      return false;
    }
    output.resize(static_cast<size_t>(std::max(0, written)));
    return true;
  }

  bool Decompress(const uint8_t* input,
                  size_t input_size,
                  size_t expected_uncompressed_size,
                  std::vector<uint8_t>& output,
                  std::string* error_msg) const override {
    if (expected_uncompressed_size == 0) {
      output.clear();
      return true;
    }
    if (input_size > static_cast<size_t>(std::numeric_limits<int>::max()) ||
        expected_uncompressed_size > static_cast<size_t>(std::numeric_limits<int>::max())) {
      if (error_msg != nullptr) {
        *error_msg = "LZ4 block size exceeds 32-bit int limit.";
      }
      return false;
    }
    output.resize(expected_uncompressed_size);
    const int decoded = LZ4_decompress_safe(
        reinterpret_cast<const char*>(input),
        reinterpret_cast<char*>(output.data()),
        static_cast<int>(input_size),
        static_cast<int>(expected_uncompressed_size));
    if (decoded < 0 || static_cast<size_t>(decoded) != expected_uncompressed_size) {
      if (error_msg != nullptr) {
        *error_msg = "LZ4_decompress_safe failed or size mismatch.";
      }
      return false;
    }
    return true;
  }
};
#endif  // OMNICARTO_HAS_LZ4

#if OMNICARTO_HAS_ZLIB
class ZlibCompressionCodec final : public CompressionCodecInterface {
 public:
  CompressionType type() const noexcept override { return CompressionType::kZlib; }
  const char* name() const noexcept override { return "zlib"; }

  bool Compress(const uint8_t* input,
                size_t input_size,
                std::vector<uint8_t>& output,
                std::string* error_msg) const override {
    uLongf dest_len = compressBound(static_cast<uLong>(input_size));
    output.resize(static_cast<size_t>(dest_len));
    const int rc = compress2(output.data(), &dest_len, input,
                             static_cast<uLong>(input_size), Z_BEST_SPEED);
    if (rc != Z_OK) {
      if (error_msg != nullptr) {
        *error_msg = "zlib compress2 failed with code " + std::to_string(rc);
      }
      return false;
    }
    output.resize(static_cast<size_t>(dest_len));
    return true;
  }

  bool Decompress(const uint8_t* input,
                  size_t input_size,
                  size_t expected_uncompressed_size,
                  std::vector<uint8_t>& output,
                  std::string* error_msg) const override {
    output.resize(expected_uncompressed_size);
    if (expected_uncompressed_size == 0) {
      return true;
    }
    uLongf dest_len = static_cast<uLongf>(expected_uncompressed_size);
    const int rc = uncompress(output.data(), &dest_len, input, static_cast<uLong>(input_size));
    if (rc != Z_OK || static_cast<size_t>(dest_len) != expected_uncompressed_size) {
      if (error_msg != nullptr) {
        *error_msg = "zlib uncompress failed with code " + std::to_string(rc);
      }
      return false;
    }
    return true;
  }
};
#endif  // OMNICARTO_HAS_ZLIB

#if OMNICARTO_HAS_PROTOBUF

void ToProtoVec3(const Eigen::Vector3d& v, proto::Vector3dProto* dst) {
  dst->set_x(v.x());
  dst->set_y(v.y());
  dst->set_z(v.z());
}

Eigen::Vector3d FromProtoVec3(const proto::Vector3dProto& src) {
  return Eigen::Vector3d(src.x(), src.y(), src.z());
}

void ToProtoPose3(const common::Pose3d& p, proto::Pose3dProto* dst) {
  auto* q = dst->mutable_rotation();
  q->set_w(p.rotation.w());
  q->set_x(p.rotation.x());
  q->set_y(p.rotation.y());
  q->set_z(p.rotation.z());
  ToProtoVec3(p.translation, dst->mutable_translation());
}

common::Pose3d FromProtoPose3(const proto::Pose3dProto& src) {
  common::Pose3d out;
  if (src.has_rotation()) {
    const Eigen::Quaterniond q(src.rotation().w(),
                               src.rotation().x(),
                               src.rotation().y(),
                               src.rotation().z());
    // Preserve IEEE-754 bit-exact quaternion components when already unit-normalized;
    // normalize only if untrusted input deviates beyond floating-point tolerance.
    if (q.coeffs().allFinite() && std::abs(q.norm() - 1.0) <= 1e-6) {
      out.rotation = q;
    } else {
      out.rotation = common::NormalizeQuaternionSafe(q);
    }
  }
  if (src.has_translation()) {
    out.translation = FromProtoVec3(src.translation());
  }
  return out;
}

void ToProtoMat3(const Eigen::Matrix3d& m, proto::Matrix3dProto* dst) {
  dst->mutable_values()->Reserve(9);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      dst->add_values(m(r, c));
    }
  }
}

Eigen::Matrix3d FromProtoMat3(const proto::Matrix3dProto& src) {
  if (src.values_size() != 9) {
    return Eigen::Matrix3d::Identity();
  }
  Eigen::Matrix3d m;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      m(r, c) = src.values(r * 3 + c);
    }
  }
  return m;
}

void ToProtoMat6(const backend::Matrix6d& m, proto::Matrix6dProto* dst) {
  dst->mutable_values()->Reserve(36);
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      dst->add_values(m(r, c));
    }
  }
}

backend::Matrix6d FromProtoMat6(const proto::Matrix6dProto& src) {
  if (src.values_size() != 36) {
    return backend::Matrix6d::Identity();
  }
  backend::Matrix6d m;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      m(r, c) = src.values(r * 6 + c);
    }
  }
  return m;
}

#endif  // OMNICARTO_HAS_PROTOBUF

struct ColoredPoint {
  Eigen::Vector3d pos{Eigen::Vector3d::Zero()};
  float intensity{0.0f};
  uint8_t r{255};
  uint8_t g{255};
  uint8_t b{255};
};

// Classic scientific Jet colormap for normalized scalar t in [0, 1].
void JetColormap(double t_raw, uint8_t& r, uint8_t& g, uint8_t& b) noexcept {
  const double t = std::clamp(t_raw, 0.0, 1.0);
  const double rf = std::clamp(1.5 - std::abs(4.0 * t - 3.0), 0.0, 1.0);
  const double gf = std::clamp(1.5 - std::abs(4.0 * t - 2.0), 0.0, 1.0);
  const double bf = std::clamp(1.5 - std::abs(4.0 * t - 1.0), 0.0, 1.0);
  r = static_cast<uint8_t>(std::lround(rf * 255.0));
  g = static_cast<uint8_t>(std::lround(gf * 255.0));
  b = static_cast<uint8_t>(std::lround(bf * 255.0));
}

std::vector<ColoredPoint> BuildGlobalColoredCloud(const OmapData& map,
                                                  CloudColorMode color_mode,
                                                  double voxel_downsample_m) {
  struct RawAccumPoint {
    Eigen::Vector3d pos;
    float intensity{0.0f};
  };
  std::vector<RawAccumPoint> global_pts;
  global_pts.reserve(map.TotalSubmapPoints());

  for (const auto& submap : map.submaps) {
    if (!submap.local_cloud || submap.local_cloud->empty()) {
      continue;
    }
    const auto int_it = map.submap_point_intensities.find(submap.id);
    const bool has_intensities =
        (int_it != map.submap_point_intensities.end() &&
         int_it->second.size() == submap.local_cloud->size());

    for (size_t i = 0; i < submap.local_cloud->size(); ++i) {
      const Eigen::Vector3d p_w = submap.T_world_submap * (*submap.local_cloud)[i];
      if (!p_w.allFinite()) {
        continue;
      }
      const float inten = has_intensities ? int_it->second[i] : static_cast<float>(p_w.z());
      global_pts.push_back(RawAccumPoint{p_w, inten});
    }
  }

  if (global_pts.empty()) {
    return {};
  }

  // Optional spatial voxel centroid + intensity averaging
  if (std::isfinite(voxel_downsample_m) && voxel_downsample_m > 1e-4) {
    struct VKey {
      int64_t x{0};
      int64_t y{0};
      int64_t z{0};
      bool operator==(const VKey& o) const noexcept {
        return x == o.x && y == o.y && z == o.z;
      }
    };
    struct VKeyHash {
      size_t operator()(const VKey& k) const noexcept {
        return (static_cast<size_t>(k.x) * 73856093u) ^
               (static_cast<size_t>(k.y) * 19349669u) ^
               (static_cast<size_t>(k.z) * 83492791u);
      }
    };
    struct VAccum {
      Eigen::Vector3d sum_pos{Eigen::Vector3d::Zero()};
      double sum_intensity{0.0};
      size_t count{0};
    };

    const double inv_leaf = 1.0 / voxel_downsample_m;
    std::unordered_map<VKey, VAccum, VKeyHash> grid;
    grid.reserve(global_pts.size() / 2 + 1);

    for (const auto& pt : global_pts) {
      const VKey key{
          static_cast<int64_t>(std::floor(pt.pos.x() * inv_leaf)),
          static_cast<int64_t>(std::floor(pt.pos.y() * inv_leaf)),
          static_cast<int64_t>(std::floor(pt.pos.z() * inv_leaf)),
      };
      auto& acc = grid[key];
      acc.sum_pos += pt.pos;
      acc.sum_intensity += static_cast<double>(pt.intensity);
      ++acc.count;
    }

    global_pts.clear();
    global_pts.reserve(grid.size());
    for (const auto& [k, acc] : grid) {
      if (acc.count > 0) {
        const double inv_n = 1.0 / static_cast<double>(acc.count);
        global_pts.push_back(RawAccumPoint{
            acc.sum_pos * inv_n,
            static_cast<float>(acc.sum_intensity * inv_n)});
      }
    }
  }

  double min_scalar = std::numeric_limits<double>::infinity();
  double max_scalar = -std::numeric_limits<double>::infinity();
  for (const auto& pt : global_pts) {
    const double s = (color_mode == CloudColorMode::kElevation)
                         ? pt.pos.z()
                         : static_cast<double>(pt.intensity);
    min_scalar = std::min(min_scalar, s);
    max_scalar = std::max(max_scalar, s);
  }
  const double inv_span =
      (max_scalar - min_scalar > 1e-6) ? (1.0 / (max_scalar - min_scalar)) : 0.0;

  std::vector<ColoredPoint> out;
  out.reserve(global_pts.size());
  for (const auto& pt : global_pts) {
    const double s = (color_mode == CloudColorMode::kElevation)
                         ? pt.pos.z()
                         : static_cast<double>(pt.intensity);
    const double norm_s = (inv_span > 0.0) ? ((s - min_scalar) * inv_span) : 0.5;
    ColoredPoint cp;
    cp.pos = pt.pos;
    cp.intensity = pt.intensity;
    if (color_mode == CloudColorMode::kElevation) {
      JetColormap(norm_s, cp.r, cp.g, cp.b);
    } else {
      const uint8_t gray = static_cast<uint8_t>(std::lround(std::clamp(norm_s, 0.0, 1.0) * 255.0));
      cp.r = gray;
      cp.g = gray;
      cp.b = gray;
    }
    out.push_back(cp);
  }
  return out;
}

}  // namespace

// -----------------------------------------------------------------------------
// Compression Codec Factory
// -----------------------------------------------------------------------------

bool IsCompressionAvailable(CompressionType type) noexcept {
  switch (type) {
    case CompressionType::kNone:
      return true;
    case CompressionType::kZstd:
#if OMNICARTO_HAS_ZSTD
      return true;
#else
      return false;
#endif
    case CompressionType::kLz4:
#if OMNICARTO_HAS_LZ4
      return true;
#else
      return false;
#endif
    case CompressionType::kZlib:
#if OMNICARTO_HAS_ZLIB
      return true;
#else
      return false;
#endif
  }
  return false;
}

CompressionType DefaultCompressionType() noexcept {
#if OMNICARTO_HAS_ZSTD
  return CompressionType::kZstd;
#elif OMNICARTO_HAS_LZ4
  return CompressionType::kLz4;
#elif OMNICARTO_HAS_ZLIB
  return CompressionType::kZlib;
#else
  return CompressionType::kNone;
#endif
}

std::unique_ptr<CompressionCodecInterface> CreateCompressionCodec(CompressionType type) {
  switch (type) {
    case CompressionType::kNone:
      return std::make_unique<RawCompressionCodec>();
#if OMNICARTO_HAS_ZSTD
    case CompressionType::kZstd:
      return std::make_unique<ZstdCompressionCodec>();
#endif
#if OMNICARTO_HAS_LZ4
    case CompressionType::kLz4:
      return std::make_unique<Lz4CompressionCodec>();
#endif
#if OMNICARTO_HAS_ZLIB
    case CompressionType::kZlib:
      return std::make_unique<ZlibCompressionCodec>();
#endif
    default:
      return nullptr;
  }
}

// -----------------------------------------------------------------------------
// OmapData & Backend Export Helpers
// -----------------------------------------------------------------------------

size_t OmapData::TotalSubmapPoints() const noexcept {
  size_t total = 0;
  for (const auto& sm : submaps) {
    if (sm.local_cloud) {
      total += sm.local_cloud->size();
    }
  }
  return total;
}

OmapData ExportOmapFromBackend(const backend::PoseGraphBackend& backend,
                               config::PlatformType platform_type,
                               const std::string& description) {
  OmapData out;
  const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::system_clock::now().time_since_epoch())
                          .count();

  out.header.format_version = kOmapFormatVersion;
  out.header.created_unix_ns = static_cast<int64_t>(now_ns);
  out.header.platform_type = platform_type;
  out.header.description = description;

  if (const auto lla = backend.rtk_manager().GetEnuOriginLla()) {
    out.header.has_geo_anchor = backend.rtk_manager().IsGeoAnchorLocked();
    out.header.geo_anchor_lla_deg_m = *lla;
    if (const auto T_enu = backend.rtk_manager().GetLocalToEnuTransform()) {
      out.header.T_enu_local = *T_enu;
      out.header.map_in_enu_frame = true;
      out.header.map_frame_id = "enu";
    }
  }

  out.pose_graph.keyframes = backend.GetOptimizedKeyframes();
  out.pose_graph.edges = backend.optimizer().ExportKeyframeEdges();
  out.submaps = backend.GetSubmaps();

  if (const auto sc = std::dynamic_pointer_cast<const backend::ScanContext3D>(
          backend.submap_manager().descriptor_index())) {
    out.descriptor_index.sc_config = sc->config();
    const auto exported_db = sc->ExportDatabase();
    out.descriptor_index.entries.reserve(exported_db.size());
    for (const auto& [sm_id, sc_data] : exported_db) {
      out.descriptor_index.entries.push_back(OmapDescriptorEntry{sm_id, sc_data});
    }
    std::sort(out.descriptor_index.entries.begin(),
              out.descriptor_index.entries.end(),
              [](const OmapDescriptorEntry& a, const OmapDescriptorEntry& b) {
                return a.submap_id < b.submap_id;
              });
  }

  const auto snap = backend.optimizer().GetLatestSnapshot();
  backend.landmark_manager().ExportLandmarks(
      snap, out.landmark_database.landmarks_6d, out.landmark_database.landmarks_3d);

  return out;
}

std::shared_ptr<backend::ScanContext3D> BuildDescriptorIndexFromOmap(const OmapData& map) {
  auto index = std::make_shared<backend::ScanContext3D>(map.descriptor_index.sc_config);
  if (!map.descriptor_index.entries.empty()) {
    std::unordered_map<uint64_t, backend::ScanContext3DData> db;
    db.reserve(map.descriptor_index.entries.size());
    for (const auto& entry : map.descriptor_index.entries) {
      db.emplace(entry.submap_id, entry.data);
    }
    index->ImportDatabase(db);
  } else {
    for (const auto& sm : map.submaps) {
      if (sm.local_cloud && !sm.local_cloud->empty()) {
        index->InsertCloud(sm.id, *sm.local_cloud);
      }
    }
  }
  return index;
}

// -----------------------------------------------------------------------------
// `.omap` Binary Container Serialization & Deserialization
// -----------------------------------------------------------------------------

bool SerializeOmapToBytes(const OmapData& data,
                          std::vector<uint8_t>& out_bytes,
                          CompressionType compression,
                          const CompressionCodecInterface* custom_codec,
                          std::string* error_msg) {
#if !OMNICARTO_HAS_PROTOBUF
  (void)data;
  (void)out_bytes;
  (void)compression;
  (void)custom_codec;
  if (error_msg != nullptr) {
    *error_msg = "omnicarto_core was compiled without Protobuf support (OMNICARTO_HAS_PROTOBUF=0).";
  }
  return false;
#else
  std::unique_ptr<CompressionCodecInterface> owned_codec;
  const CompressionCodecInterface* codec = custom_codec;
  if (codec == nullptr) {
    owned_codec = CreateCompressionCodec(compression);
    if (!owned_codec) {
      if (error_msg != nullptr) {
        *error_msg = "Requested compression codec is not available in this build.";
      }
      return false;
    }
    codec = owned_codec.get();
  }

  out_bytes.clear();
  out_bytes.reserve(4096);
  for (const uint8_t b : kOmapFileMagic) {
    out_bytes.push_back(b);
  }

  std::string serialized_proto;
  std::vector<uint8_t> compressed_buf;

  const auto write_chunk = [&](ChunkTag tag, const google::protobuf::Message& msg) -> bool {
    serialized_proto.clear();
    if (!msg.SerializeToString(&serialized_proto)) {
      if (error_msg != nullptr) {
        *error_msg = "Failed to serialize Protobuf message for chunk tag " +
                     std::to_string(static_cast<int>(tag));
      }
      return false;
    }

    compressed_buf.clear();
    if (!codec->Compress(reinterpret_cast<const uint8_t*>(serialized_proto.data()),
                         serialized_proto.size(), compressed_buf, error_msg)) {
      return false;
    }

    const uint32_t crc = ComputeCrc32(compressed_buf.data(), compressed_buf.size());
    out_bytes.push_back(static_cast<uint8_t>(tag));
    out_bytes.push_back(static_cast<uint8_t>(codec->type()));
    AppendLeU64(out_bytes, static_cast<uint64_t>(serialized_proto.size()));
    AppendLeU64(out_bytes, static_cast<uint64_t>(compressed_buf.size()));
    AppendLeU32(out_bytes, crc);
    out_bytes.insert(out_bytes.end(), compressed_buf.begin(), compressed_buf.end());
    return true;
  };

  // 1. HeaderProto
  proto::HeaderProto header_pb;
  header_pb.set_format_version(data.header.format_version);
  header_pb.set_created_unix_ns(data.header.created_unix_ns);
  header_pb.set_platform_type(static_cast<uint32_t>(data.header.platform_type));
  header_pb.set_map_frame_id(data.header.map_frame_id);
  header_pb.set_description(data.header.description);
  header_pb.set_has_geo_anchor(data.header.has_geo_anchor);
  ToProtoVec3(data.header.geo_anchor_lla_deg_m, header_pb.mutable_geo_anchor_lla_deg_m());
  ToProtoPose3(data.header.T_enu_local, header_pb.mutable_t_enu_local());
  header_pb.set_map_in_enu_frame(data.header.map_in_enu_frame);
  if (!write_chunk(ChunkTag::kHeader, header_pb)) {
    return false;
  }

  // 2. PoseGraphProto
  proto::PoseGraphProto pg_pb;
  for (const auto& kf : data.pose_graph.keyframes) {
    auto* kf_pb = pg_pb.add_keyframes();
    kf_pb->set_id(kf.id);
    kf_pb->set_submap_id(kf.submap_id);
    kf_pb->set_timestamp_ns(kf.timestamp_ns);
    ToProtoPose3(kf.T_odom_imu, kf_pb->mutable_t_odom_imu());
    ToProtoPose3(kf.T_world_imu, kf_pb->mutable_t_world_imu());
    ToProtoMat6(kf.frontend_pose_covariance, kf_pb->mutable_frontend_pose_covariance());
    kf_pb->set_is_degenerate(kf.is_degenerate);
    if (kf.cloud_in_imu && !kf.cloud_in_imu->empty()) {
      kf_pb->mutable_cloud_in_imu_xyz()->Reserve(static_cast<int>(kf.cloud_in_imu->size() * 3));
      for (const auto& pt : *kf.cloud_in_imu) {
        kf_pb->add_cloud_in_imu_xyz(pt.x());
        kf_pb->add_cloud_in_imu_xyz(pt.y());
        kf_pb->add_cloud_in_imu_xyz(pt.z());
      }
    }
  }
  for (const auto& edge : data.pose_graph.edges) {
    auto* e_pb = pg_pb.add_edges();
    e_pb->set_from_kf_id(edge.from_kf_id);
    e_pb->set_to_kf_id(edge.to_kf_id);
    e_pb->set_is_loop_closure(edge.is_loop_closure);
    ToProtoPose3(edge.measured_T_from_to, e_pb->mutable_measured_t_from_to());
    ToProtoMat6(edge.covariance, e_pb->mutable_covariance());
    e_pb->set_robust_kernel_type(static_cast<uint32_t>(edge.kernel.type));
    e_pb->set_robust_kernel_scale(edge.kernel.scale);
  }
  if (!write_chunk(ChunkTag::kPoseGraph, pg_pb)) {
    return false;
  }

  // 3. SubmapCollectionProto
  proto::SubmapCollectionProto sm_col_pb;
  for (const auto& sm : data.submaps) {
    auto* sm_pb = sm_col_pb.add_submaps();
    sm_pb->set_id(sm.id);
    sm_pb->set_anchor_keyframe_id(sm.anchor_keyframe_id);
    sm_pb->set_start_timestamp_ns(sm.start_timestamp_ns);
    sm_pb->set_end_timestamp_ns(sm.end_timestamp_ns);
    sm_pb->set_state(static_cast<uint32_t>(sm.state));
    ToProtoPose3(sm.T_world_submap, sm_pb->mutable_t_world_submap());
    ToProtoPose3(sm.T_odom_submap, sm_pb->mutable_t_odom_submap());
    for (const uint64_t kfid : sm.keyframe_ids) {
      sm_pb->add_keyframe_ids(kfid);
    }
    if (sm.local_cloud && !sm.local_cloud->empty()) {
      sm_pb->mutable_local_cloud_xyz()->Reserve(static_cast<int>(sm.local_cloud->size() * 3));
      for (const auto& pt : *sm.local_cloud) {
        sm_pb->add_local_cloud_xyz(pt.x());
        sm_pb->add_local_cloud_xyz(pt.y());
        sm_pb->add_local_cloud_xyz(pt.z());
      }
    }
    const auto int_it = data.submap_point_intensities.find(sm.id);
    if (int_it != data.submap_point_intensities.end()) {
      sm_pb->mutable_local_intensities()->Reserve(static_cast<int>(int_it->second.size()));
      for (const float inten : int_it->second) {
        sm_pb->add_local_intensities(inten);
      }
    }
  }
  if (!write_chunk(ChunkTag::kSubmapCollection, sm_col_pb)) {
    return false;
  }

  // 4. DescriptorIndexProto
  proto::DescriptorIndexProto desc_pb;
  desc_pb.set_num_rings(data.descriptor_index.sc_config.num_rings);
  desc_pb.set_num_sectors(data.descriptor_index.sc_config.num_sectors);
  desc_pb.set_max_radius_m(data.descriptor_index.sc_config.max_radius_m);
  desc_pb.set_min_radius_m(data.descriptor_index.sc_config.min_radius_m);
  desc_pb.set_sensor_height_offset_m(data.descriptor_index.sc_config.sensor_height_offset_m);
  desc_pb.set_ring_key_preselect_candidates(
      static_cast<uint64_t>(data.descriptor_index.sc_config.ring_key_preselect_candidates));

  for (const auto& entry : data.descriptor_index.entries) {
    auto* e_pb = desc_pb.add_entries();
    const int rows = static_cast<int>(entry.data.sc_matrix.rows());
    const int cols = static_cast<int>(entry.data.sc_matrix.cols());
    e_pb->set_submap_id(entry.submap_id);
    e_pb->set_rows(rows);
    e_pb->set_cols(cols);
    e_pb->set_non_empty_bins(entry.data.non_empty_bins);

    e_pb->mutable_sc_matrix()->Reserve(rows * cols);
    for (int r = 0; r < rows; ++r) {
      for (int c = 0; c < cols; ++c) {
        e_pb->add_sc_matrix(entry.data.sc_matrix(r, c));
      }
    }
    for (Eigen::Index i = 0; i < entry.data.ring_key.size(); ++i) {
      e_pb->add_ring_key(entry.data.ring_key(i));
    }
    for (Eigen::Index i = 0; i < entry.data.sector_norms.size(); ++i) {
      e_pb->add_sector_norms(entry.data.sector_norms(i));
    }
  }
  if (!write_chunk(ChunkTag::kDescriptorIndex, desc_pb)) {
    return false;
  }

  // 5. LandmarkDatabaseProto
  proto::LandmarkDatabaseProto lm_pb;
  for (const auto& lm6 : data.landmark_database.landmarks_6d) {
    auto* p = lm_pb.add_landmarks_6d();
    p->set_landmark_id(lm6.landmark_id);
    p->set_is_known_survey(lm6.is_known_survey);
    p->set_source(static_cast<uint32_t>(lm6.source));
    ToProtoPose3(lm6.T_world_landmark, p->mutable_t_world_landmark());
    ToProtoMat6(lm6.covariance, p->mutable_covariance());
  }
  for (const auto& lm3 : data.landmark_database.landmarks_3d) {
    auto* p = lm_pb.add_landmarks_3d();
    p->set_landmark_id(lm3.landmark_id);
    p->set_is_known_survey(lm3.is_known_survey);
    p->set_source(static_cast<uint32_t>(lm3.source));
    ToProtoVec3(lm3.p_world_landmark, p->mutable_p_world_landmark());
    ToProtoMat3(lm3.covariance, p->mutable_covariance());
  }
  if (!write_chunk(ChunkTag::kLandmarkDatabase, lm_pb)) {
    return false;
  }

  return true;
#endif  // OMNICARTO_HAS_PROTOBUF
}

bool DeserializeOmapFromBytes(const uint8_t* bytes,
                              size_t num_bytes,
                              OmapData& out_data,
                              const CompressionCodecInterface* custom_codec,
                              std::string* error_msg) {
#if !OMNICARTO_HAS_PROTOBUF
  (void)bytes;
  (void)num_bytes;
  (void)out_data;
  (void)custom_codec;
  if (error_msg != nullptr) {
    *error_msg = "omnicarto_core was compiled without Protobuf support (OMNICARTO_HAS_PROTOBUF=0).";
  }
  return false;
#else
  if (bytes == nullptr || num_bytes < kOmapFileMagic.size()) {
    if (error_msg != nullptr) {
      *error_msg = "Invalid `.omap` buffer: shorter than 8-byte magic header.";
    }
    return false;
  }
  if (std::memcmp(bytes, kOmapFileMagic.data(), kOmapFileMagic.size()) != 0) {
    if (error_msg != nullptr) {
      *error_msg = "Invalid `.omap` magic signature.";
    }
    return false;
  }

  out_data = OmapData{};
  size_t offset = kOmapFileMagic.size();
  bool saw_header = false;

  std::vector<uint8_t> uncompressed_buf;

  while (offset < num_bytes) {
    if (offset + 2 > num_bytes) {
      if (error_msg != nullptr) {
        *error_msg = "Truncated `.omap` chunk header.";
      }
      return false;
    }
    const uint8_t tag_raw = bytes[offset++];
    const uint8_t codec_raw = bytes[offset++];

    uint64_t uncompressed_size = 0;
    uint64_t compressed_size = 0;
    uint32_t expected_crc = 0;
    if (!ReadLeU64(bytes, num_bytes, offset, uncompressed_size) ||
        !ReadLeU64(bytes, num_bytes, offset, compressed_size) ||
        !ReadLeU32(bytes, num_bytes, offset, expected_crc)) {
      if (error_msg != nullptr) {
        *error_msg = "Truncated `.omap` chunk size/checksum metadata.";
      }
      return false;
    }

    if (compressed_size > num_bytes - offset) {
      if (error_msg != nullptr) {
        *error_msg = "Truncated `.omap` chunk payload.";
      }
      return false;
    }

    const uint8_t* payload_ptr = bytes + offset;
    offset += static_cast<size_t>(compressed_size);

    const uint32_t actual_crc =
        ComputeCrc32(payload_ptr, static_cast<size_t>(compressed_size));
    if (actual_crc != expected_crc) {
      if (error_msg != nullptr) {
        *error_msg = "CRC32 checksum mismatch in `.omap` chunk (corrupted data).";
      }
      return false;
    }

    std::unique_ptr<CompressionCodecInterface> owned_codec;
    const CompressionCodecInterface* codec = nullptr;
    if (custom_codec != nullptr &&
        static_cast<uint8_t>(custom_codec->type()) == codec_raw) {
      codec = custom_codec;
    } else {
      owned_codec = CreateCompressionCodec(static_cast<CompressionType>(codec_raw));
      codec = owned_codec.get();
    }
    if (codec == nullptr) {
      if (error_msg != nullptr) {
        *error_msg = "Unsupported or unlinked compression codec ID=" +
                     std::to_string(static_cast<int>(codec_raw));
      }
      return false;
    }

    uncompressed_buf.clear();
    if (!codec->Decompress(payload_ptr,
                           static_cast<size_t>(compressed_size),
                           static_cast<size_t>(uncompressed_size),
                           uncompressed_buf,
                           error_msg)) {
      return false;
    }

    const int proto_len = static_cast<int>(uncompressed_buf.size());
    switch (static_cast<ChunkTag>(tag_raw)) {
      case ChunkTag::kHeader: {
        proto::HeaderProto header_pb;
        if (!header_pb.ParseFromArray(uncompressed_buf.data(), proto_len)) {
          if (error_msg != nullptr) {
            *error_msg = "Failed to parse HeaderProto.";
          }
          return false;
        }
        if (header_pb.format_version() == 0u ||
            header_pb.format_version() > kOmapFormatVersion) {
          if (error_msg != nullptr) {
            *error_msg = "Unsupported `.omap` format version " +
                         std::to_string(header_pb.format_version()) +
                         " (expected 1.." + std::to_string(kOmapFormatVersion) + ").";
          }
          return false;
        }
        out_data.header.format_version = header_pb.format_version();
        out_data.header.created_unix_ns = header_pb.created_unix_ns();
        out_data.header.platform_type =
            static_cast<config::PlatformType>(header_pb.platform_type());
        out_data.header.map_frame_id = header_pb.map_frame_id();
        out_data.header.description = header_pb.description();
        out_data.header.has_geo_anchor = header_pb.has_geo_anchor();
        if (header_pb.has_geo_anchor_lla_deg_m()) {
          out_data.header.geo_anchor_lla_deg_m =
              FromProtoVec3(header_pb.geo_anchor_lla_deg_m());
          if (out_data.header.has_geo_anchor) {
            const auto& lla = out_data.header.geo_anchor_lla_deg_m;
            if (!lla.allFinite() || std::abs(lla.x()) > 90.0 || std::abs(lla.y()) > 180.0) {
              if (error_msg != nullptr) {
                *error_msg = "Invalid WGS84 GeoAnchor LLA coordinates in `.omap` header.";
              }
              return false;
            }
          }
        }
        if (header_pb.has_t_enu_local()) {
          out_data.header.T_enu_local = FromProtoPose3(header_pb.t_enu_local());
        }
        out_data.header.map_in_enu_frame = header_pb.map_in_enu_frame();
        saw_header = true;
        break;
      }

      case ChunkTag::kPoseGraph: {
        proto::PoseGraphProto pg_pb;
        if (!pg_pb.ParseFromArray(uncompressed_buf.data(), proto_len)) {
          if (error_msg != nullptr) {
            *error_msg = "Failed to parse PoseGraphProto.";
          }
          return false;
        }
        out_data.pose_graph.keyframes.reserve(static_cast<size_t>(pg_pb.keyframes_size()));
        for (const auto& kf_pb : pg_pb.keyframes()) {
          backend::Keyframe kf;
          kf.id = kf_pb.id();
          kf.submap_id = kf_pb.submap_id();
          kf.timestamp_ns = kf_pb.timestamp_ns();
          if (kf_pb.has_t_odom_imu()) {
            kf.T_odom_imu = FromProtoPose3(kf_pb.t_odom_imu());
          }
          if (kf_pb.has_t_world_imu()) {
            kf.T_world_imu = FromProtoPose3(kf_pb.t_world_imu());
          }
          if (kf_pb.has_frontend_pose_covariance()) {
            kf.frontend_pose_covariance = FromProtoMat6(kf_pb.frontend_pose_covariance());
          }
          kf.is_degenerate = kf_pb.is_degenerate();
          const int n_xyz = kf_pb.cloud_in_imu_xyz_size();
          if (n_xyz >= 3 && (n_xyz % 3) == 0) {
            auto cloud = std::make_shared<std::vector<Eigen::Vector3d>>();
            cloud->reserve(static_cast<size_t>(n_xyz / 3));
            for (int i = 0; i < n_xyz; i += 3) {
              cloud->emplace_back(kf_pb.cloud_in_imu_xyz(i),
                                  kf_pb.cloud_in_imu_xyz(i + 1),
                                  kf_pb.cloud_in_imu_xyz(i + 2));
            }
            kf.cloud_in_imu = std::move(cloud);
          }
          out_data.pose_graph.keyframes.push_back(std::move(kf));
        }

        out_data.pose_graph.edges.reserve(static_cast<size_t>(pg_pb.edges_size()));
        for (const auto& e_pb : pg_pb.edges()) {
          backend::ExportedBetweenEdge edge;
          edge.from_kf_id = e_pb.from_kf_id();
          edge.to_kf_id = e_pb.to_kf_id();
          edge.is_loop_closure = e_pb.is_loop_closure();
          if (e_pb.has_measured_t_from_to()) {
            edge.measured_T_from_to = FromProtoPose3(e_pb.measured_t_from_to());
          }
          if (e_pb.has_covariance()) {
            edge.covariance = FromProtoMat6(e_pb.covariance());
          }
          edge.kernel.type =
              static_cast<backend::RobustKernelType>(e_pb.robust_kernel_type());
          edge.kernel.scale = e_pb.robust_kernel_scale();
          out_data.pose_graph.edges.push_back(edge);
        }
        break;
      }

      case ChunkTag::kSubmapCollection: {
        proto::SubmapCollectionProto sm_col_pb;
        if (!sm_col_pb.ParseFromArray(uncompressed_buf.data(), proto_len)) {
          if (error_msg != nullptr) {
            *error_msg = "Failed to parse SubmapCollectionProto.";
          }
          return false;
        }
        out_data.submaps.reserve(static_cast<size_t>(sm_col_pb.submaps_size()));
        for (const auto& sm_pb : sm_col_pb.submaps()) {
          backend::Submap sm;
          sm.id = sm_pb.id();
          sm.anchor_keyframe_id = sm_pb.anchor_keyframe_id();
          sm.start_timestamp_ns = sm_pb.start_timestamp_ns();
          sm.end_timestamp_ns = sm_pb.end_timestamp_ns();
          sm.state = static_cast<backend::SubmapState>(sm_pb.state());
          if (sm_pb.has_t_world_submap()) {
            sm.T_world_submap = FromProtoPose3(sm_pb.t_world_submap());
          }
          if (sm_pb.has_t_odom_submap()) {
            sm.T_odom_submap = FromProtoPose3(sm_pb.t_odom_submap());
          }
          sm.keyframe_ids.reserve(static_cast<size_t>(sm_pb.keyframe_ids_size()));
          for (const uint64_t kfid : sm_pb.keyframe_ids()) {
            sm.keyframe_ids.push_back(kfid);
          }

          sm.local_cloud = std::make_shared<std::vector<Eigen::Vector3d>>();
          const int n_xyz = sm_pb.local_cloud_xyz_size();
          if (n_xyz >= 3 && (n_xyz % 3) == 0) {
            sm.local_cloud->reserve(static_cast<size_t>(n_xyz / 3));
            for (int i = 0; i < n_xyz; i += 3) {
              sm.local_cloud->emplace_back(sm_pb.local_cloud_xyz(i),
                                           sm_pb.local_cloud_xyz(i + 1),
                                           sm_pb.local_cloud_xyz(i + 2));
            }
          }

          if (sm_pb.local_intensities_size() > 0) {
            std::vector<float> intensities;
            intensities.reserve(static_cast<size_t>(sm_pb.local_intensities_size()));
            for (const float inten : sm_pb.local_intensities()) {
              intensities.push_back(inten);
            }
            out_data.submap_point_intensities.emplace(sm.id, std::move(intensities));
          }

          out_data.submaps.push_back(std::move(sm));
        }
        break;
      }

      case ChunkTag::kDescriptorIndex: {
        proto::DescriptorIndexProto desc_pb;
        if (!desc_pb.ParseFromArray(uncompressed_buf.data(), proto_len)) {
          if (error_msg != nullptr) {
            *error_msg = "Failed to parse DescriptorIndexProto.";
          }
          return false;
        }
        out_data.descriptor_index.sc_config.num_rings = desc_pb.num_rings();
        out_data.descriptor_index.sc_config.num_sectors = desc_pb.num_sectors();
        out_data.descriptor_index.sc_config.max_radius_m = desc_pb.max_radius_m();
        out_data.descriptor_index.sc_config.min_radius_m = desc_pb.min_radius_m();
        out_data.descriptor_index.sc_config.sensor_height_offset_m =
            desc_pb.sensor_height_offset_m();
        out_data.descriptor_index.sc_config.ring_key_preselect_candidates =
            static_cast<size_t>(desc_pb.ring_key_preselect_candidates());

        out_data.descriptor_index.entries.reserve(static_cast<size_t>(desc_pb.entries_size()));
        for (const auto& e_pb : desc_pb.entries()) {
          OmapDescriptorEntry entry;
          entry.submap_id = e_pb.submap_id();
          const int rows = e_pb.rows();
          const int cols = e_pb.cols();
          entry.data.non_empty_bins = e_pb.non_empty_bins();
          if (rows > 0 && cols > 0 && e_pb.sc_matrix_size() == rows * cols) {
            entry.data.sc_matrix.resize(rows, cols);
            for (int r = 0; r < rows; ++r) {
              for (int c = 0; c < cols; ++c) {
                entry.data.sc_matrix(r, c) = e_pb.sc_matrix(r * cols + c);
              }
            }
          }
          entry.data.ring_key.resize(e_pb.ring_key_size());
          for (int i = 0; i < e_pb.ring_key_size(); ++i) {
            entry.data.ring_key(i) = e_pb.ring_key(i);
          }
          entry.data.sector_norms.resize(e_pb.sector_norms_size());
          for (int i = 0; i < e_pb.sector_norms_size(); ++i) {
            entry.data.sector_norms(i) = e_pb.sector_norms(i);
          }
          out_data.descriptor_index.entries.push_back(std::move(entry));
        }
        break;
      }

      case ChunkTag::kLandmarkDatabase: {
        proto::LandmarkDatabaseProto lm_pb;
        if (!lm_pb.ParseFromArray(uncompressed_buf.data(), proto_len)) {
          if (error_msg != nullptr) {
            *error_msg = "Failed to parse LandmarkDatabaseProto.";
          }
          return false;
        }
        out_data.landmark_database.landmarks_6d.reserve(
            static_cast<size_t>(lm_pb.landmarks_6d_size()));
        for (const auto& p : lm_pb.landmarks_6d()) {
          backend::ExportedLandmark6D lm6;
          lm6.landmark_id = p.landmark_id();
          lm6.is_known_survey = p.is_known_survey();
          lm6.source = static_cast<sensor::LandmarkSource>(p.source());
          if (p.has_t_world_landmark()) {
            lm6.T_world_landmark = FromProtoPose3(p.t_world_landmark());
          }
          if (p.has_covariance()) {
            lm6.covariance = FromProtoMat6(p.covariance());
          }
          out_data.landmark_database.landmarks_6d.push_back(lm6);
        }

        out_data.landmark_database.landmarks_3d.reserve(
            static_cast<size_t>(lm_pb.landmarks_3d_size()));
        for (const auto& p : lm_pb.landmarks_3d()) {
          backend::ExportedLandmark3D lm3;
          lm3.landmark_id = p.landmark_id();
          lm3.is_known_survey = p.is_known_survey();
          lm3.source = static_cast<sensor::LandmarkSource>(p.source());
          if (p.has_p_world_landmark()) {
            lm3.p_world_landmark = FromProtoVec3(p.p_world_landmark());
          }
          if (p.has_covariance()) {
            lm3.covariance = FromProtoMat3(p.covariance());
          }
          out_data.landmark_database.landmarks_3d.push_back(lm3);
        }
        break;
      }

      default:
        // Forward compatibility: safely skip unknown future optional chunk tags after CRC check.
        break;
    }
  }

  if (!saw_header) {
    if (error_msg != nullptr) {
      *error_msg = "Invalid `.omap` file: missing required HeaderProto chunk.";
    }
    return false;
  }

  // Link each submap's in-memory descriptor pointer if present in DescriptorIndex
  std::unordered_map<uint64_t, std::shared_ptr<backend::GlobalDescriptorData>> desc_lookup;
  for (const auto& entry : out_data.descriptor_index.entries) {
    desc_lookup.emplace(entry.submap_id,
                        std::make_shared<backend::ScanContext3DData>(entry.data));
  }
  for (auto& sm : out_data.submaps) {
    const auto it = desc_lookup.find(sm.id);
    if (it != desc_lookup.end()) {
      sm.descriptor = it->second;
    }
  }

  return true;
#endif  // OMNICARTO_HAS_PROTOBUF
}

bool SaveOmap(const std::string& file_path,
              const OmapData& data,
              CompressionType compression,
              std::string* error_msg) {
  std::vector<uint8_t> bytes;
  if (!SerializeOmapToBytes(data, bytes, compression, nullptr, error_msg)) {
    return false;
  }
  std::ofstream ofs(file_path, std::ios::binary | std::ios::trunc);
  if (!ofs.is_open()) {
    if (error_msg != nullptr) {
      *error_msg = "Failed to open output `.omap` file for writing: " + file_path;
    }
    return false;
  }
  ofs.write(reinterpret_cast<const char*>(bytes.data()),
            static_cast<std::streamsize>(bytes.size()));
  if (!ofs.good()) {
    if (error_msg != nullptr) {
      *error_msg = "I/O write error while saving `.omap` file: " + file_path;
    }
    return false;
  }
  return true;
}

bool LoadOmap(const std::string& file_path,
              OmapData& out_data,
              std::string* error_msg) {
  std::ifstream ifs(file_path, std::ios::binary | std::ios::ate);
  if (!ifs.is_open()) {
    if (error_msg != nullptr) {
      *error_msg = "Failed to open `.omap` file for reading: " + file_path;
    }
    return false;
  }
  const std::streampos end_pos = ifs.tellg();
  if (end_pos < 0) {
    if (error_msg != nullptr) {
      *error_msg = "Failed to determine file size of `.omap` file: " + file_path;
    }
    return false;
  }
  std::vector<uint8_t> bytes(static_cast<size_t>(end_pos));
  ifs.seekg(0, std::ios::beg);
  if (!bytes.empty()) {
    ifs.read(reinterpret_cast<char*>(bytes.data()),
             static_cast<std::streamsize>(bytes.size()));
    if (!ifs) {
      if (error_msg != nullptr) {
        *error_msg = "I/O read error while loading `.omap` file: " + file_path;
      }
      return false;
    }
  }
  return DeserializeOmapFromBytes(bytes.data(), bytes.size(), out_data, nullptr, error_msg);
}

// -----------------------------------------------------------------------------
// Colored PCD / PLY Export & Spatial Map Cropping
// -----------------------------------------------------------------------------

bool ExportOmapToPcd(const OmapData& map,
                     const std::string& pcd_path,
                     CloudColorMode color_mode,
                     double voxel_downsample_m,
                     bool binary_format,
                     std::string* error_msg) {
  const auto points = BuildGlobalColoredCloud(map, color_mode, voxel_downsample_m);
  std::ofstream ofs(pcd_path,
                    binary_format ? (std::ios::binary | std::ios::trunc) : std::ios::trunc);
  if (!ofs.is_open()) {
    if (error_msg != nullptr) {
      *error_msg = "Failed to open PCD file for writing: " + pcd_path;
    }
    return false;
  }

  ofs << "# .PCD v0.7 - Point Cloud Data file format (OmniCarto-3D)\n"
      << "VERSION 0.7\n"
      << "FIELDS x y z intensity rgb\n"
      << "SIZE 4 4 4 4 4\n"
      << "TYPE F F F F F\n"
      << "COUNT 1 1 1 1 1\n"
      << "WIDTH " << points.size() << "\n"
      << "HEIGHT 1\n"
      << "VIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << points.size() << "\n"
      << "DATA " << (binary_format ? "binary\n" : "ascii\n");

  if (binary_format) {
    for (const auto& pt : points) {
      const float fx = static_cast<float>(pt.pos.x());
      const float fy = static_cast<float>(pt.pos.y());
      const float fz = static_cast<float>(pt.pos.z());
      const uint32_t rgb_u32 = (static_cast<uint32_t>(pt.r) << 16) |
                               (static_cast<uint32_t>(pt.g) << 8) |
                               static_cast<uint32_t>(pt.b);
      float rgb_float = 0.0f;
      std::memcpy(&rgb_float, &rgb_u32, sizeof(float));
      ofs.write(reinterpret_cast<const char*>(&fx), sizeof(float));
      ofs.write(reinterpret_cast<const char*>(&fy), sizeof(float));
      ofs.write(reinterpret_cast<const char*>(&fz), sizeof(float));
      ofs.write(reinterpret_cast<const char*>(&pt.intensity), sizeof(float));
      ofs.write(reinterpret_cast<const char*>(&rgb_float), sizeof(float));
    }
  } else {
    ofs << std::fixed << std::setprecision(5);
    for (const auto& pt : points) {
      const uint32_t rgb_u32 = (static_cast<uint32_t>(pt.r) << 16) |
                               (static_cast<uint32_t>(pt.g) << 8) |
                               static_cast<uint32_t>(pt.b);
      float rgb_float = 0.0f;
      std::memcpy(&rgb_float, &rgb_u32, sizeof(float));
      ofs << pt.pos.x() << " " << pt.pos.y() << " " << pt.pos.z() << " "
          << pt.intensity << " " << std::scientific << std::setprecision(8)
          << rgb_float << std::fixed << std::setprecision(5) << "\n";
    }
  }

  return ofs.good();
}

bool ExportOmapToPly(const OmapData& map,
                     const std::string& ply_path,
                     CloudColorMode color_mode,
                     double voxel_downsample_m,
                     bool binary_little_endian,
                     std::string* error_msg) {
  const auto points = BuildGlobalColoredCloud(map, color_mode, voxel_downsample_m);
  std::ofstream ofs(ply_path,
                    binary_little_endian ? (std::ios::binary | std::ios::trunc) : std::ios::trunc);
  if (!ofs.is_open()) {
    if (error_msg != nullptr) {
      *error_msg = "Failed to open PLY file for writing: " + ply_path;
    }
    return false;
  }

  ofs << "ply\n"
      << "format " << (binary_little_endian ? "binary_little_endian" : "ascii") << " 1.0\n"
      << "comment Generated by OmniCarto-3D\n"
      << "element vertex " << points.size() << "\n"
      << "property float x\n"
      << "property float y\n"
      << "property float z\n"
      << "property float intensity\n"
      << "property uchar red\n"
      << "property uchar green\n"
      << "property uchar blue\n"
      << "end_header\n";

  if (binary_little_endian) {
    for (const auto& pt : points) {
      const float fx = static_cast<float>(pt.pos.x());
      const float fy = static_cast<float>(pt.pos.y());
      const float fz = static_cast<float>(pt.pos.z());
      ofs.write(reinterpret_cast<const char*>(&fx), sizeof(float));
      ofs.write(reinterpret_cast<const char*>(&fy), sizeof(float));
      ofs.write(reinterpret_cast<const char*>(&fz), sizeof(float));
      ofs.write(reinterpret_cast<const char*>(&pt.intensity), sizeof(float));
      ofs.write(reinterpret_cast<const char*>(&pt.r), 1);
      ofs.write(reinterpret_cast<const char*>(&pt.g), 1);
      ofs.write(reinterpret_cast<const char*>(&pt.b), 1);
    }
  } else {
    ofs << std::fixed << std::setprecision(5);
    for (const auto& pt : points) {
      ofs << pt.pos.x() << " " << pt.pos.y() << " " << pt.pos.z() << " "
          << pt.intensity << " "
          << static_cast<int>(pt.r) << " "
          << static_cast<int>(pt.g) << " "
          << static_cast<int>(pt.b) << "\n";
    }
  }

  return ofs.good();
}

OmapData CropOmapByBounds(const OmapData& map,
                          const Eigen::Vector3d& min_bound,
                          const Eigen::Vector3d& max_bound) {
  OmapData cropped;
  cropped.header = map.header;
  cropped.descriptor_index.sc_config = map.descriptor_index.sc_config;

  const auto in_box = [&](const Eigen::Vector3d& p) noexcept -> bool {
    return p.allFinite() &&
           (p.array() >= min_bound.array()).all() &&
           (p.array() <= max_bound.array()).all();
  };

  std::unordered_set<uint64_t> kept_submap_ids;
  backend::ScanContext3D sc_rebuilder(cropped.descriptor_index.sc_config);

  for (const auto& sm : map.submaps) {
    if (!sm.local_cloud) {
      continue;
    }
    auto new_cloud = std::make_shared<std::vector<Eigen::Vector3d>>();
    std::vector<float> new_intensities;
    const auto int_it = map.submap_point_intensities.find(sm.id);
    const bool has_int =
        (int_it != map.submap_point_intensities.end() &&
         int_it->second.size() == sm.local_cloud->size());

    for (size_t i = 0; i < sm.local_cloud->size(); ++i) {
      const Eigen::Vector3d& p_loc = (*sm.local_cloud)[i];
      const Eigen::Vector3d p_world = sm.T_world_submap * p_loc;
      if (in_box(p_world)) {
        new_cloud->push_back(p_loc);
        if (has_int) {
          new_intensities.push_back(int_it->second[i]);
        }
      }
    }

    if (!new_cloud->empty()) {
      backend::Submap kept = sm;
      kept.local_cloud = std::move(new_cloud);
      auto extracted = sc_rebuilder.Extract(*kept.local_cloud);
      if (const auto typed =
              std::dynamic_pointer_cast<const backend::ScanContext3DData>(extracted)) {
        cropped.descriptor_index.entries.push_back(OmapDescriptorEntry{kept.id, *typed});
        kept.descriptor = extracted;
      }
      if (!new_intensities.empty()) {
        cropped.submap_point_intensities.emplace(kept.id, std::move(new_intensities));
      }
      kept_submap_ids.insert(kept.id);
      cropped.submaps.push_back(std::move(kept));
    }
  }

  std::unordered_set<uint64_t> kept_kf_ids;
  for (const auto& kf : map.pose_graph.keyframes) {
    if (in_box(kf.T_world_imu.translation) ||
        kept_submap_ids.find(kf.submap_id) != kept_submap_ids.end()) {
      cropped.pose_graph.keyframes.push_back(kf);
      kept_kf_ids.insert(kf.id);
    }
  }

  for (const auto& edge : map.pose_graph.edges) {
    if (kept_kf_ids.find(edge.from_kf_id) != kept_kf_ids.end() &&
        kept_kf_ids.find(edge.to_kf_id) != kept_kf_ids.end()) {
      cropped.pose_graph.edges.push_back(edge);
    }
  }

  for (const auto& lm6 : map.landmark_database.landmarks_6d) {
    if (in_box(lm6.T_world_landmark.translation)) {
      cropped.landmark_database.landmarks_6d.push_back(lm6);
    }
  }
  for (const auto& lm3 : map.landmark_database.landmarks_3d) {
    if (in_box(lm3.p_world_landmark)) {
      cropped.landmark_database.landmarks_3d.push_back(lm3);
    }
  }

  return cropped;
}

}  // namespace io
}  // namespace omnicarto
