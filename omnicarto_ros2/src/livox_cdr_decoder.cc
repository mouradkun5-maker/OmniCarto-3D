#include "omnicarto_ros2/livox_cdr_decoder.h"

#include <algorithm>
#include <cstring>
#include <limits>
#include <utility>

#include "omnicarto/common/types.h"

namespace omnicarto_ros2 {

namespace {

// XCDR1 encapsulation identifiers (OMG DDS-XTypes 1.3, Table 60)
constexpr uint8_t kEncapCdrBe = 0x00;
constexpr uint8_t kEncapCdrLe = 0x01;
constexpr size_t kEncapsulationHeaderBytes = 4;

// Minimal bounds-checked XCDR1 cursor. Alignment is computed relative to `origin_` (the first byte
// after the encapsulation header), exactly as Fast-CDR / Cyclone DDS do for plain CDR.
// Thread-safety: Thread-compatible (single-use stack object).
class Xcdr1Cursor {
 public:
  Xcdr1Cursor(const uint8_t* data, size_t size, size_t origin, bool little_endian) noexcept
      : data_(data), size_(size), offset_(origin), origin_(origin), little_endian_(little_endian) {}

  size_t offset() const noexcept { return offset_; }
  size_t remaining() const noexcept { return (offset_ <= size_) ? (size_ - offset_) : 0; }

  bool Align(size_t alignment) noexcept {
    const size_t rem = (offset_ - origin_) % alignment;
    if (rem != 0) {
      const size_t pad = alignment - rem;
      if (pad > remaining()) {
        return false;
      }
      offset_ += pad;
    }
    return true;
  }

  bool ReadU8(uint8_t& out) noexcept {
    if (remaining() < 1) {
      return false;
    }
    out = data_[offset_++];
    return true;
  }

  bool ReadU32(uint32_t& out) noexcept {
    if (!Align(4) || remaining() < 4) {
      return false;
    }
    out = LoadUnsigned<uint32_t>(data_ + offset_);
    offset_ += 4;
    return true;
  }

  bool ReadI32(int32_t& out) noexcept {
    uint32_t u = 0;
    if (!ReadU32(u)) {
      return false;
    }
    std::memcpy(&out, &u, sizeof(out));
    return true;
  }

  bool ReadU64(uint64_t& out) noexcept {
    if (!Align(8) || remaining() < 8) {
      return false;
    }
    out = LoadUnsigned<uint64_t>(data_ + offset_);
    offset_ += 8;
    return true;
  }

  bool ReadF32(float& out) noexcept {
    uint32_t u = 0;
    if (!ReadU32(u)) {
      return false;
    }
    std::memcpy(&out, &u, sizeof(out));
    return true;
  }

  // CDR string: uint32 length INCLUDING the trailing '\0', followed by the bytes.
  bool ReadString(std::string& out) noexcept {
    uint32_t len = 0;
    if (!ReadU32(len) || len > remaining()) {
      return false;
    }
    if (len == 0) {
      out.clear();  // Tolerate non-conformant writers that omit the terminator for empty strings
    } else {
      const char* begin = reinterpret_cast<const char*>(data_ + offset_);
      // Stop at the first '\0' (defensive against embedded terminators)
      const void* nul = std::memchr(begin, '\0', len);
      const size_t n = (nul != nullptr)
                           ? static_cast<size_t>(static_cast<const char*>(nul) - begin)
                           : static_cast<size_t>(len - 1);
      out.assign(begin, std::min<size_t>(n, len - 1));
    }
    offset_ += len;
    return true;
  }

  bool Skip(size_t n) noexcept {
    if (n > remaining()) {
      return false;
    }
    offset_ += n;
    return true;
  }

 private:
  template <typename UIntT>
  UIntT LoadUnsigned(const uint8_t* p) const noexcept {
    UIntT v = 0;
    if (little_endian_) {
      for (size_t i = 0; i < sizeof(UIntT); ++i) {
        v |= static_cast<UIntT>(p[i]) << (8u * i);
      }
    } else {
      for (size_t i = 0; i < sizeof(UIntT); ++i) {
        v = static_cast<UIntT>((v << 8u) | static_cast<UIntT>(p[i]));
      }
    }
    return v;
  }

  const uint8_t* data_{nullptr};
  size_t size_{0};
  size_t offset_{0};
  size_t origin_{0};
  bool little_endian_{true};
};

}  // namespace

const char* LivoxCdrDecodeStatusToString(LivoxCdrDecodeStatus status) noexcept {
  switch (status) {
    case LivoxCdrDecodeStatus::kOk:
      return "OK";
    case LivoxCdrDecodeStatus::kBufferTooSmall:
      return "BUFFER_TOO_SMALL";
    case LivoxCdrDecodeStatus::kUnsupportedEncapsulation:
      return "UNSUPPORTED_ENCAPSULATION";
    case LivoxCdrDecodeStatus::kTruncatedHeader:
      return "TRUNCATED_HEADER";
    case LivoxCdrDecodeStatus::kInvalidPointCount:
      return "INVALID_POINT_COUNT";
    case LivoxCdrDecodeStatus::kTruncatedPoints:
      return "TRUNCATED_POINTS";
  }
  return "UNKNOWN";
}

LivoxCdrDecodeStatus DecodeLivoxCustomMsgCdr(const uint8_t* data,
                                             size_t size,
                                             uint16_t sensor_id,
                                             omnicarto::sensor::PointCloudPacket& out_packet,
                                             LivoxCustomMsgMeta* out_meta) {
  out_packet.points.clear();
  out_packet.sensor_id = sensor_id;

  if (data == nullptr || size < kEncapsulationHeaderBytes) {
    return LivoxCdrDecodeStatus::kBufferTooSmall;
  }
  // Encapsulation id is big-endian uint16 {data[0], data[1]}; only plain CDR (XCDR1) BE/LE accepted
  if (data[0] != 0x00 || (data[1] != kEncapCdrBe && data[1] != kEncapCdrLe)) {
    return LivoxCdrDecodeStatus::kUnsupportedEncapsulation;
  }
  const bool little_endian = (data[1] == kEncapCdrLe);
  Xcdr1Cursor cdr(data, size, kEncapsulationHeaderBytes, little_endian);

  LivoxCustomMsgMeta meta;
  uint8_t rsvd[3] = {0, 0, 0};
  if (!cdr.ReadI32(meta.stamp_sec) || !cdr.ReadU32(meta.stamp_nanosec) ||
      !cdr.ReadString(meta.frame_id) || !cdr.Align(8)) {
    return LivoxCdrDecodeStatus::kTruncatedHeader;
  }
  meta.timebase_offset = cdr.offset();
  if (!cdr.ReadU64(meta.timebase_ns) || !cdr.ReadU32(meta.point_num) ||
      !cdr.ReadU8(meta.lidar_id) || !cdr.ReadU8(rsvd[0]) || !cdr.ReadU8(rsvd[1]) ||
      !cdr.ReadU8(rsvd[2]) || !cdr.ReadU32(meta.sequence_length)) {
    return LivoxCdrDecodeStatus::kTruncatedHeader;
  }
  meta.points_begin_offset = cdr.offset();

  // Bound the sequence length BEFORE allocating: n points occupy >= (n-1)*20 + 19 bytes.
  const size_t n = meta.sequence_length;
  if (n > 0) {
    const size_t rem = cdr.remaining();
    if (rem < kLivoxCustomPointPayloadBytes ||
        (n - 1) > (rem - kLivoxCustomPointPayloadBytes) / kLivoxCustomPointStrideBytes) {
      return LivoxCdrDecodeStatus::kInvalidPointCount;
    }
  }

  const omnicarto::common::Timestamp base_ts =
      (meta.timebase_ns > 0 &&
       meta.timebase_ns <= static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
          ? static_cast<omnicarto::common::Timestamp>(meta.timebase_ns)
          : omnicarto::common::SafeAddTimestamp(
                static_cast<omnicarto::common::Timestamp>(meta.stamp_sec) *
                    omnicarto::common::kNanosecondsPerSecond,
                static_cast<omnicarto::common::Timestamp>(meta.stamp_nanosec));

  out_packet.frame_id = meta.frame_id;
  out_packet.Reserve(n);
  omnicarto::common::Timestamp max_ts = base_ts;

  for (size_t i = 0; i < n; ++i) {
    uint32_t offset_time = 0;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    uint8_t refl = 0;
    uint8_t tag = 0;
    uint8_t line = 0;
    if (!cdr.ReadU32(offset_time) || !cdr.ReadF32(x) || !cdr.ReadF32(y) || !cdr.ReadF32(z) ||
        !cdr.ReadU8(refl) || !cdr.ReadU8(tag) || !cdr.ReadU8(line)) {
      out_packet.points.clear();
      return LivoxCdrDecodeStatus::kTruncatedPoints;
    }
    omnicarto::sensor::UnifiedPoint pt;
    pt.x = x;
    pt.y = y;
    pt.z = z;
    pt.intensity = static_cast<float>(refl);
    pt.ring = static_cast<uint16_t>(line);
    pt.sensor_id = sensor_id;
    pt.timestamp_ns = omnicarto::common::SafeAddTimestamp(
        base_ts, static_cast<omnicarto::common::Timestamp>(offset_time));
    pt.flags = omnicarto::sensor::kPointFlagValid;
    if (pt.IsFinite()) {
      max_ts = std::max(max_ts, pt.timestamp_ns);
      out_packet.points.push_back(pt);
    } else {
      ++meta.dropped_non_finite;
    }
  }
  meta.consumed_bytes = cdr.offset();
  out_packet.timestamp_ns = max_ts;
  if (out_meta != nullptr) {
    *out_meta = std::move(meta);
  }
  return LivoxCdrDecodeStatus::kOk;
}

}  // namespace omnicarto_ros2
