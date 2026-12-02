#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto_ros2 {

// -----------------------------------------------------------------------------
// Vendor-SDK-free decoder for `livox_ros_driver2/msg/CustomMsg` serialized in plain XCDR1
// (the encoding used by rmw_fastrtps / rmw_cyclonedds in ROS 2 Humble and Jazzy).
//
// Wire layout (offsets relative to the alignment origin, i.e. byte 4 after encapsulation):
//
//   [0..3]   encapsulation header {0x00, 0x00|0x01 (BE|LE), options(2)}  -- NOT part of alignment
//   std_msgs/Header header
//     int32   stamp.sec                      align 4
//     uint32  stamp.nanosec                  align 4
//     string  frame_id                       uint32 len (incl. '\0') + bytes
//   uint64    timebase                       align 8  (0..7 padding bytes after frame_id!)
//   uint32    point_num                      align 4
//   uint8     lidar_id
//   uint8[3]  rsvd
//   sequence<CustomPoint> points             uint32 count, align 4
//     CustomPoint (19 payload bytes, 20-byte stride due to 4-byte alignment of next offset_time):
//       uint32  offset_time [ns, relative to timebase]
//       float32 x, y, z
//       uint8   reflectivity, tag, line
//
// XCDR2 (encapsulation 0x0006..0x000b) uses a max alignment of 4 plus DHEADERs and PL_CDR uses
// parameter lists; both are explicitly REJECTED instead of being silently misdecoded.
//
// Thread-safety: Stateless pure functions; thread-safe.
// -----------------------------------------------------------------------------

enum class LivoxCdrDecodeStatus : uint8_t {
  kOk = 0,
  kBufferTooSmall = 1,
  kUnsupportedEncapsulation = 2,
  kTruncatedHeader = 3,
  kInvalidPointCount = 4,
  kTruncatedPoints = 5,
};

const char* LivoxCdrDecodeStatusToString(LivoxCdrDecodeStatus status) noexcept;

struct LivoxCustomMsgMeta {
  int32_t stamp_sec{0};
  uint32_t stamp_nanosec{0};
  std::string frame_id;
  uint64_t timebase_ns{0};
  uint32_t point_num{0};
  uint8_t lidar_id{0};
  uint32_t sequence_length{0};
  size_t timebase_offset{0};      // Absolute byte offset of `timebase` in the buffer (diagnostics)
  size_t points_begin_offset{0};  // Absolute byte offset of points[0].offset_time
  size_t consumed_bytes{0};       // Absolute offset just after the last decoded point
  size_t dropped_non_finite{0};
};

// Smallest on-wire footprint of `n` CustomPoints (19 bytes payload, 20-byte stride).
constexpr size_t kLivoxCustomPointPayloadBytes = 19;
constexpr size_t kLivoxCustomPointStrideBytes = 20;

// Decodes a raw XCDR1 buffer (including the 4-byte encapsulation header).
// Point timestamps are `timebase + offset_time` (falls back to header stamp if timebase == 0).
// On failure `out_packet` is left cleared and the status explains the reason.
LivoxCdrDecodeStatus DecodeLivoxCustomMsgCdr(const uint8_t* data,
                                             size_t size,
                                             uint16_t sensor_id,
                                             omnicarto::sensor::PointCloudPacket& out_packet,
                                             LivoxCustomMsgMeta* out_meta = nullptr);

}  // namespace omnicarto_ros2
