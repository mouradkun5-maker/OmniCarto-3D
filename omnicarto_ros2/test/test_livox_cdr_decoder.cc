// Independent XCDR1 conformance tests for the vendor-SDK-free Livox CustomMsg decoder.
//
// Two independent encoders produce the wire bytes:
//   (1) SpecXcdr1Writer: a hand-written encoder implementing the XCDR1 alignment rules directly
//       from the spec. Every padding byte is filled with 0xCD and recorded, so a decoder that
//       accidentally consumes padding as payload produces garbage and fails the test.
//   (2) eProsima Fast-CDR 1.0.x in DDS_CDR mode, i.e. the exact serializer rmw_fastrtps uses.
// The two streams must be byte-identical outside padding positions, and both must decode to the
// exact same points with zero byte misalignment.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <fastcdr/Cdr.h>
#include <fastcdr/FastBuffer.h>
#include <gtest/gtest.h>
#include <rclcpp/serialized_message.hpp>

#include "omnicarto_ros2/livox_cdr_decoder.h"
#include "omnicarto_ros2/ros_conversions.h"

namespace omnicarto_ros2 {
namespace {

struct TestPoint {
  uint32_t offset_time{0};
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
  uint8_t reflectivity{0};
  uint8_t tag{0};
  uint8_t line{0};
};

struct TestCustomMsg {
  int32_t sec{0};
  uint32_t nanosec{0};
  std::string frame_id;
  uint64_t timebase{0};
  uint32_t point_num{0};
  uint8_t lidar_id{0};
  uint8_t rsvd[3]{0, 0, 0};
  std::vector<TestPoint> points;
};

// ---------------------------------------------------------------------------
// (1) Hand-written XCDR1 spec encoder
// ---------------------------------------------------------------------------
class SpecXcdr1Writer {
 public:
  static constexpr uint8_t kPadFill = 0xCD;
  static constexpr size_t kOrigin = 4;

  explicit SpecXcdr1Writer(bool little_endian) : le_(little_endian) {
    buf_ = {0x00, static_cast<uint8_t>(le_ ? 0x01 : 0x00), 0x00, 0x00};
  }

  void Align(size_t a) {
    while ((buf_.size() - kOrigin) % a != 0) {
      pad_positions_.push_back(buf_.size());
      buf_.push_back(kPadFill);
    }
  }
  void U8(uint8_t v) { buf_.push_back(v); }
  void U32(uint32_t v) {
    Align(4);
    PutBytes(v);
  }
  void I32(int32_t v) {
    uint32_t u = 0;
    std::memcpy(&u, &v, 4);
    U32(u);
  }
  void U64(uint64_t v) {
    Align(8);
    PutBytes(v);
  }
  void F32(float v) {
    uint32_t u = 0;
    std::memcpy(&u, &v, 4);
    U32(u);
  }
  void Str(const std::string& s) {
    U32(static_cast<uint32_t>(s.size() + 1));
    buf_.insert(buf_.end(), s.begin(), s.end());
    buf_.push_back('\0');
  }

  size_t size() const { return buf_.size(); }
  const std::vector<uint8_t>& bytes() const { return buf_; }
  std::vector<uint8_t>& mutable_bytes() { return buf_; }
  const std::vector<size_t>& pad_positions() const { return pad_positions_; }

 private:
  template <typename T>
  void PutBytes(T v) {
    for (size_t i = 0; i < sizeof(T); ++i) {
      const size_t shift = le_ ? (8u * i) : (8u * (sizeof(T) - 1 - i));
      buf_.push_back(static_cast<uint8_t>((v >> shift) & 0xFFu));
    }
  }

  bool le_{true};
  std::vector<uint8_t> buf_;
  std::vector<size_t> pad_positions_;
};

struct SpecEncoded {
  std::vector<uint8_t> bytes;
  std::vector<size_t> pad_positions;
  size_t timebase_offset{0};
  size_t seq_len_offset{0};
  size_t points_begin{0};
};

SpecEncoded EncodeWithSpecWriter(const TestCustomMsg& m, bool little_endian) {
  SpecXcdr1Writer w(little_endian);
  w.I32(m.sec);
  w.U32(m.nanosec);
  w.Str(m.frame_id);
  w.Align(8);
  SpecEncoded out;
  out.timebase_offset = w.size();
  w.U64(m.timebase);
  w.U32(m.point_num);
  w.U8(m.lidar_id);
  w.U8(m.rsvd[0]);
  w.U8(m.rsvd[1]);
  w.U8(m.rsvd[2]);
  w.Align(4);
  out.seq_len_offset = w.size();
  w.U32(static_cast<uint32_t>(m.points.size()));
  out.points_begin = w.size();
  for (const auto& p : m.points) {
    w.U32(p.offset_time);
    w.F32(p.x);
    w.F32(p.y);
    w.F32(p.z);
    w.U8(p.reflectivity);
    w.U8(p.tag);
    w.U8(p.line);
  }
  out.bytes = w.bytes();
  out.pad_positions = w.pad_positions();
  return out;
}

// ---------------------------------------------------------------------------
// (2) Reference encoder: eProsima Fast-CDR (rmw_fastrtps wire format)
// ---------------------------------------------------------------------------
std::vector<uint8_t> EncodeWithFastCdr(const TestCustomMsg& m, bool little_endian) {
  eprosima::fastcdr::FastBuffer fb;
  eprosima::fastcdr::Cdr cdr(fb,
                             little_endian ? eprosima::fastcdr::Cdr::LITTLE_ENDIANNESS
                                           : eprosima::fastcdr::Cdr::BIG_ENDIANNESS,
                             eprosima::fastcdr::Cdr::DDS_CDR);
  cdr.serialize_encapsulation();
  cdr << m.sec << m.nanosec << m.frame_id;
  cdr << m.timebase << m.point_num << m.lidar_id;
  cdr.serializeArray(m.rsvd, 3);
  cdr << static_cast<uint32_t>(m.points.size());
  for (const auto& p : m.points) {
    cdr << p.offset_time << p.x << p.y << p.z << p.reflectivity << p.tag << p.line;
  }
  const auto* begin = reinterpret_cast<const uint8_t*>(fb.getBuffer());
  return std::vector<uint8_t>(begin, begin + cdr.getSerializedDataLength());
}

TestCustomMsg MakeMessage(const std::string& frame_id, size_t num_points, uint64_t seed) {
  TestCustomMsg m;
  m.sec = 1'700'000'123;
  m.nanosec = 456'789'000u;
  m.frame_id = frame_id;
  m.timebase = 1'700'000'123'456'789'000ULL + seed;
  m.point_num = static_cast<uint32_t>(num_points);
  m.lidar_id = static_cast<uint8_t>(3 + seed);
  m.rsvd[0] = 0x11;
  m.rsvd[1] = 0x22;
  m.rsvd[2] = 0x33;
  for (size_t i = 0; i < num_points; ++i) {
    TestPoint p;
    p.offset_time = static_cast<uint32_t>(i * 10'000u + 7u * seed);
    // Distinctive non-trivial float bit patterns (sign, fraction & exponent variation)
    p.x = static_cast<float>(1.25 + 0.001 * static_cast<double>(i) + static_cast<double>(seed));
    p.y = static_cast<float>(-3.5 - 0.0173 * static_cast<double>(i));
    p.z = static_cast<float>(0.1 * std::sin(static_cast<double>(i + seed)));
    p.reflectivity = static_cast<uint8_t>((17 * i + seed) & 0xFF);
    p.tag = static_cast<uint8_t>(0x10 | (i & 0x0F));
    p.line = static_cast<uint8_t>(i % 6);
    m.points.push_back(p);
  }
  return m;
}

uint32_t FloatBits(float f) {
  uint32_t u = 0;
  std::memcpy(&u, &f, 4);
  return u;
}

void ExpectDecodedMatches(const TestCustomMsg& m,
                          const omnicarto::sensor::PointCloudPacket& pkt,
                          uint16_t sensor_id) {
  ASSERT_EQ(pkt.points.size(), m.points.size());
  EXPECT_EQ(pkt.frame_id, m.frame_id);
  EXPECT_EQ(pkt.sensor_id, sensor_id);
  int64_t max_ts = static_cast<int64_t>(m.timebase);
  for (size_t i = 0; i < m.points.size(); ++i) {
    const auto& e = m.points[i];
    const auto& d = pkt.points[i];
    // Bit-exact float comparison: any byte misalignment flips bits
    EXPECT_EQ(FloatBits(d.x), FloatBits(e.x)) << "point " << i;
    EXPECT_EQ(FloatBits(d.y), FloatBits(e.y)) << "point " << i;
    EXPECT_EQ(FloatBits(d.z), FloatBits(e.z)) << "point " << i;
    EXPECT_EQ(d.intensity, static_cast<float>(e.reflectivity)) << "point " << i;
    EXPECT_EQ(d.ring, static_cast<uint16_t>(e.line)) << "point " << i;
    EXPECT_EQ(d.sensor_id, sensor_id);
    const int64_t expected_ts = static_cast<int64_t>(m.timebase) + e.offset_time;
    EXPECT_EQ(d.timestamp_ns, expected_ts) << "point " << i;
    max_ts = std::max(max_ts, expected_ts);
  }
  EXPECT_EQ(pkt.timestamp_ns, max_ts);
}

// Padding inserted between frame_id and the 8-byte aligned uint64 timebase:
//   offset_rel = 8 (stamp) + 4 (string length) + (len(frame_id) + 1)
size_t ExpectedTimebasePad(const std::string& frame_id) {
  const size_t rel = 8 + 4 + frame_id.size() + 1;
  return (8 - rel % 8) % 8;
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

struct AlignmentCase {
  std::string frame_id;
  size_t expected_pad;
};

TEST(LivoxCdrDecoderTest, FrameIdLengthsTriggerAllTimebaseAlignmentBoundaries) {
  // frame_id lengths chosen to produce 0/1/2/3/7 padding bytes before `uint64 timebase`.
  const std::vector<AlignmentCase> cases = {
      {"abc", 0}, {"ab", 1}, {"a", 2}, {"", 3}, {"abcd", 7},
      {"livox_frame", 0}, {"livox_frame_01", 5}, {"lidar_front_left_mid360", 4},
  };

  constexpr uint16_t kSensorId = 7;
  uint64_t seed = 0;
  for (const auto& c : cases) {
    for (size_t num_points : {size_t{0}, size_t{1}, size_t{2}, size_t{37}}) {
      ++seed;
      SCOPED_TRACE("frame_id='" + c.frame_id + "' points=" + std::to_string(num_points));
      ASSERT_EQ(ExpectedTimebasePad(c.frame_id), c.expected_pad);

      const TestCustomMsg m = MakeMessage(c.frame_id, num_points, seed);
      const SpecEncoded spec = EncodeWithSpecWriter(m, /*little_endian=*/true);
      const std::vector<uint8_t> ref = EncodeWithFastCdr(m, /*little_endian=*/true);

      // (a) Spec writer and Fast-CDR agree on total length and every non-padding byte
      ASSERT_EQ(spec.bytes.size(), ref.size());
      std::vector<bool> is_pad(spec.bytes.size(), false);
      for (size_t pos : spec.pad_positions) {
        is_pad[pos] = true;
      }
      for (size_t i = 0; i < ref.size(); ++i) {
        if (!is_pad[i]) {
          ASSERT_EQ(spec.bytes[i], ref[i]) << "byte mismatch at offset " << i;
        }
      }

      // (b) Structural offsets: timebase 8-aligned w.r.t. origin (byte 4), 20-byte point stride
      const size_t expected_tb_off = 4 + 12 + (c.frame_id.size() + 1) + c.expected_pad;
      EXPECT_EQ(spec.timebase_offset, expected_tb_off);
      EXPECT_EQ((spec.timebase_offset - 4) % 8, 0u);

      for (const auto* bytes : {&spec.bytes, &ref}) {
        omnicarto::sensor::PointCloudPacket pkt;
        LivoxCustomMsgMeta meta;
        ASSERT_EQ(DecodeLivoxCustomMsgCdr(bytes->data(), bytes->size(), kSensorId, pkt, &meta),
                  LivoxCdrDecodeStatus::kOk);
        EXPECT_EQ(meta.timebase_offset, expected_tb_off);
        EXPECT_EQ(meta.timebase_ns, m.timebase);
        EXPECT_EQ(meta.stamp_sec, m.sec);
        EXPECT_EQ(meta.stamp_nanosec, m.nanosec);
        EXPECT_EQ(meta.point_num, m.point_num);
        EXPECT_EQ(meta.lidar_id, m.lidar_id);
        EXPECT_EQ(meta.sequence_length, num_points);
        EXPECT_EQ(meta.points_begin_offset, spec.points_begin);
        if (num_points > 0) {
          EXPECT_EQ(meta.consumed_bytes,
                    meta.points_begin_offset +
                        (num_points - 1) * kLivoxCustomPointStrideBytes +
                        kLivoxCustomPointPayloadBytes);
        }
        // Zero-byte-misalignment: decoder consumed EXACTLY the whole stream
        EXPECT_EQ(meta.consumed_bytes, bytes->size());
        ExpectDecodedMatches(m, pkt, kSensorId);
      }
    }
  }
}

TEST(LivoxCdrDecoderTest, InterPointPaddingIsSkippedNotInterpreted) {
  const TestCustomMsg m = MakeMessage("livox", 5, 42);
  const SpecEncoded spec = EncodeWithSpecWriter(m, true);
  // Exactly one 0xCD padding byte between consecutive points (19 payload + 1 pad = 20 stride)
  size_t inter_point_pads = 0;
  for (size_t pos : spec.pad_positions) {
    if (pos > spec.points_begin) {
      ++inter_point_pads;
      EXPECT_EQ((pos - spec.points_begin) % kLivoxCustomPointStrideBytes,
                kLivoxCustomPointPayloadBytes);
    }
  }
  EXPECT_EQ(inter_point_pads, m.points.size() - 1);

  // Overwrite all padding with a different garbage pattern => decode result must be identical
  std::vector<uint8_t> garbage = spec.bytes;
  for (size_t pos : spec.pad_positions) {
    garbage[pos] = 0x5A;
  }
  omnicarto::sensor::PointCloudPacket pkt;
  ASSERT_EQ(DecodeLivoxCustomMsgCdr(garbage.data(), garbage.size(), 1, pkt),
            LivoxCdrDecodeStatus::kOk);
  ExpectDecodedMatches(m, pkt, 1);
}

TEST(LivoxCdrDecoderTest, BigEndianStreamsDecodeIdentically) {
  for (const std::string fid : {"", "a", "ab", "abc", "abcd"}) {
    const TestCustomMsg m = MakeMessage(fid, 9, 3);
    const std::vector<uint8_t> ref_be = EncodeWithFastCdr(m, /*little_endian=*/false);
    const SpecEncoded spec_be = EncodeWithSpecWriter(m, /*little_endian=*/false);
    ASSERT_EQ(ref_be[1], 0x00);
    ASSERT_EQ(ref_be.size(), spec_be.bytes.size());
    for (const auto* bytes : {&ref_be, &spec_be.bytes}) {
      omnicarto::sensor::PointCloudPacket pkt;
      ASSERT_EQ(DecodeLivoxCustomMsgCdr(bytes->data(), bytes->size(), 2, pkt),
                LivoxCdrDecodeStatus::kOk);
      ExpectDecodedMatches(m, pkt, 2);
    }
  }
}

TEST(LivoxCdrDecoderTest, RclcppSerializedMessageWrapperMatchesRawDecoder) {
  const TestCustomMsg m = MakeMessage("livox_frame", 64, 11);
  const std::vector<uint8_t> ref = EncodeWithFastCdr(m, true);

  rclcpp::SerializedMessage ser(ref.size());
  auto& rcl = ser.get_rcl_serialized_message();
  std::memcpy(rcl.buffer, ref.data(), ref.size());
  rcl.buffer_length = ref.size();

  omnicarto::sensor::PointCloudPacket pkt;
  ASSERT_TRUE(ConvertLivoxCustomMsgCdrToPacket(ser, 5, pkt));
  ExpectDecodedMatches(m, pkt, 5);
}

TEST(LivoxCdrDecoderTest, NonFinitePointsAreDroppedWithoutDesync) {
  TestCustomMsg m = MakeMessage("abcd", 6, 9);
  m.points[2].x = std::numeric_limits<float>::quiet_NaN();
  m.points[4].z = std::numeric_limits<float>::infinity();
  const std::vector<uint8_t> ref = EncodeWithFastCdr(m, true);

  omnicarto::sensor::PointCloudPacket pkt;
  LivoxCustomMsgMeta meta;
  ASSERT_EQ(DecodeLivoxCustomMsgCdr(ref.data(), ref.size(), 0, pkt, &meta),
            LivoxCdrDecodeStatus::kOk);
  EXPECT_EQ(meta.dropped_non_finite, 2u);
  EXPECT_EQ(meta.consumed_bytes, ref.size());
  ASSERT_EQ(pkt.points.size(), 4u);
  // Points after the dropped NaN/Inf remain bit-exact (no stream desynchronization)
  const size_t kept[4] = {0, 1, 3, 5};
  for (size_t k = 0; k < 4; ++k) {
    EXPECT_EQ(FloatBits(pkt.points[k].y), FloatBits(m.points[kept[k]].y));
    EXPECT_EQ(pkt.points[k].timestamp_ns,
              static_cast<int64_t>(m.timebase) + m.points[kept[k]].offset_time);
  }
}

TEST(LivoxCdrDecoderTest, ZeroTimebaseFallsBackToHeaderStamp) {
  TestCustomMsg m = MakeMessage("ab", 3, 1);
  m.timebase = 0;
  const std::vector<uint8_t> ref = EncodeWithFastCdr(m, true);
  omnicarto::sensor::PointCloudPacket pkt;
  ASSERT_EQ(DecodeLivoxCustomMsgCdr(ref.data(), ref.size(), 0, pkt), LivoxCdrDecodeStatus::kOk);
  const int64_t header_ns = static_cast<int64_t>(m.sec) * 1'000'000'000LL + m.nanosec;
  ASSERT_EQ(pkt.points.size(), 3u);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(pkt.points[i].timestamp_ns, header_ns + m.points[i].offset_time);
  }
}

TEST(LivoxCdrDecoderTest, RejectsXcdr2AndParameterListEncapsulations) {
  const TestCustomMsg m = MakeMessage("abc", 4, 2);
  std::vector<uint8_t> bytes = EncodeWithFastCdr(m, true);
  // PL_CDR_BE/LE, CDR2_BE/LE, D_CDR2_BE/LE, PL_CDR2_BE/LE
  for (uint8_t id : {uint8_t{0x02}, uint8_t{0x03}, uint8_t{0x06}, uint8_t{0x07}, uint8_t{0x08},
                     uint8_t{0x09}, uint8_t{0x0a}, uint8_t{0x0b}}) {
    bytes[1] = id;
    omnicarto::sensor::PointCloudPacket pkt;
    EXPECT_EQ(DecodeLivoxCustomMsgCdr(bytes.data(), bytes.size(), 0, pkt),
              LivoxCdrDecodeStatus::kUnsupportedEncapsulation)
        << "encapsulation id " << static_cast<int>(id);
    EXPECT_TRUE(pkt.points.empty());
  }
  bytes[0] = 0x01;
  bytes[1] = 0x01;
  omnicarto::sensor::PointCloudPacket pkt;
  EXPECT_EQ(DecodeLivoxCustomMsgCdr(bytes.data(), bytes.size(), 0, pkt),
            LivoxCdrDecodeStatus::kUnsupportedEncapsulation);
}

TEST(LivoxCdrDecoderTest, EveryTruncatedPrefixIsRejectedSafely) {
  const TestCustomMsg m = MakeMessage("abcd", 5, 4);
  const std::vector<uint8_t> ref = EncodeWithFastCdr(m, true);
  for (size_t len = 0; len < ref.size(); ++len) {
    // Copy into an exactly-sized heap buffer so ASan would catch any over-read
    std::vector<uint8_t> prefix(ref.begin(), ref.begin() + static_cast<std::ptrdiff_t>(len));
    omnicarto::sensor::PointCloudPacket pkt;
    const auto st = DecodeLivoxCustomMsgCdr(prefix.data(), prefix.size(), 0, pkt);
    EXPECT_NE(st, LivoxCdrDecodeStatus::kOk) << "prefix length " << len;
    EXPECT_TRUE(pkt.points.empty()) << "prefix length " << len;
  }
}

TEST(LivoxCdrDecoderTest, HostileSequenceLengthIsRejectedBeforeAllocation) {
  const TestCustomMsg m = MakeMessage("abc", 2, 5);
  SpecEncoded spec = EncodeWithSpecWriter(m, true);
  for (uint32_t bogus : {3u, 1000u, 0x7FFFFFFFu, 0xFFFFFFFFu}) {
    std::vector<uint8_t> bytes = spec.bytes;
    for (size_t i = 0; i < 4; ++i) {
      bytes[spec.seq_len_offset + i] = static_cast<uint8_t>((bogus >> (8u * i)) & 0xFFu);
    }
    omnicarto::sensor::PointCloudPacket pkt;
    EXPECT_EQ(DecodeLivoxCustomMsgCdr(bytes.data(), bytes.size(), 0, pkt),
              LivoxCdrDecodeStatus::kInvalidPointCount)
        << "bogus seq_len " << bogus;
    EXPECT_LT(pkt.points.capacity(), 1024u);
  }
}

TEST(LivoxCdrDecoderTest, NullOrTinyBuffersAreRejected) {
  omnicarto::sensor::PointCloudPacket pkt;
  EXPECT_EQ(DecodeLivoxCustomMsgCdr(nullptr, 100, 0, pkt), LivoxCdrDecodeStatus::kBufferTooSmall);
  const uint8_t tiny[3] = {0x00, 0x01, 0x00};
  EXPECT_EQ(DecodeLivoxCustomMsgCdr(tiny, sizeof(tiny), 0, pkt),
            LivoxCdrDecodeStatus::kBufferTooSmall);
}

TEST(PointCloud2TimeRefTest, ScanStartAndScanEndReferenceShiftPositiveOffsetsCorrectly) {
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp.sec = 100;
  msg.header.stamp.nanosec = 500'000'000u;  // 100.500 s
  msg.header.frame_id = "velodyne";
  msg.height = 1;
  msg.width = 2;
  msg.point_step = 16;
  msg.row_step = 32;
  msg.is_dense = true;
  msg.fields.resize(4);
  const char* names[4] = {"x", "y", "z", "time"};
  for (int i = 0; i < 4; ++i) {
    msg.fields[static_cast<size_t>(i)].name = names[i];
    msg.fields[static_cast<size_t>(i)].offset = static_cast<uint32_t>(i * 4);
    msg.fields[static_cast<size_t>(i)].datatype = sensor_msgs::msg::PointField::FLOAT32;
    msg.fields[static_cast<size_t>(i)].count = 1;
  }
  msg.data.resize(32, 0);
  const float p0[4] = {1.0f, 0.0f, 0.0f, 0.00f};
  const float p1[4] = {2.0f, 0.0f, 0.0f, 0.125f};  // Exact power-of-two float32: 125,000,000 ns
  std::memcpy(msg.data.data(), p0, 16);
  std::memcpy(msg.data.data() + 16, p1, 16);

  const int64_t hdr_ns = 100'500'000'000LL;
  // ScanStart: points span [100.500, 100.625]
  const auto pkt_start =
      ConvertPointCloud2ToPacket(msg, 0, omnicarto::config::LidarPointTimeRef::kScanStart);
  ASSERT_EQ(pkt_start.points.size(), 2u);
  EXPECT_EQ(pkt_start.points[0].timestamp_ns, hdr_ns);
  EXPECT_EQ(pkt_start.points[1].timestamp_ns, hdr_ns + 125'000'000LL);
  EXPECT_EQ(pkt_start.timestamp_ns, hdr_ns + 125'000'000LL);

  // ScanEnd: positive offsets shifted by -0.125s so points span [100.375, 100.500]
  const auto pkt_end =
      ConvertPointCloud2ToPacket(msg, 0, omnicarto::config::LidarPointTimeRef::kScanEnd);
  ASSERT_EQ(pkt_end.points.size(), 2u);
  EXPECT_EQ(pkt_end.points[0].timestamp_ns, hdr_ns - 125'000'000LL);
  EXPECT_EQ(pkt_end.points[1].timestamp_ns, hdr_ns);
  EXPECT_EQ(pkt_end.timestamp_ns, hdr_ns);
}

}  // namespace
}  // namespace omnicarto_ros2
