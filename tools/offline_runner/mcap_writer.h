#pragma once

#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

namespace omnicarto_tools {

// Self-contained, zero-dependency MCAP v0 writer (https://mcap.dev/spec) producing standard
// `profile="ros2"`, `encoding="ros2msg"`, `message_encoding="cdr"` `.mcap` files readable
// directly by Foxglove Studio, `mcap` CLI, and ROS 2 bag tools without requiring `rosbag2_storage_mcap`.
//
// Thread-safety: Thread-compatible (owned by a single writer thread).
class SimpleMcapWriter {
 public:
  SimpleMcapWriter() = default;
  ~SimpleMcapWriter() { Close(); }

  SimpleMcapWriter(const SimpleMcapWriter&) = delete;
  SimpleMcapWriter& operator=(const SimpleMcapWriter&) = delete;

  bool Open(const std::string& path) {
    Close();
    ofs_.open(path, std::ios::binary | std::ios::trunc);
    if (!ofs_.is_open()) {
      return false;
    }
    is_open_ = true;
    schemas_.clear();
    channels_.clear();
    schema_name_to_id_.clear();
    channel_topic_to_id_.clear();
    channel_msg_counts_.clear();
    total_messages_ = 0;
    min_log_time_ = std::numeric_limits<uint64_t>::max();
    max_log_time_ = 0;
    next_schema_id_ = 1;
    next_channel_id_ = 1;

    WriteMagic();

    // Header record (opcode 0x01): string profile, string library
    std::vector<uint8_t> hdr;
    AppendString(hdr, "ros2");
    AppendString(hdr, "omnicarto_mcap_writer 0.1");
    WriteRecord(0x01, hdr);
    return ofs_.good();
  }

  uint16_t RegisterSchema(const std::string& name,
                          const std::string& encoding,
                          const std::string& data) {
    const auto it = schema_name_to_id_.find(name);
    if (it != schema_name_to_id_.end()) {
      return it->second;
    }
    const uint16_t id = next_schema_id_++;
    SchemaRec rec{id, name, encoding, data};
    schemas_.push_back(rec);
    schema_name_to_id_[name] = id;
    WriteSchemaRecord(rec);
    return id;
  }

  uint16_t RegisterChannel(uint16_t schema_id,
                           const std::string& topic,
                           const std::string& message_encoding = "cdr") {
    const auto it = channel_topic_to_id_.find(topic);
    if (it != channel_topic_to_id_.end()) {
      return it->second;
    }
    const uint16_t id = next_channel_id_++;
    ChannelRec rec{id, schema_id, topic, message_encoding};
    channels_.push_back(rec);
    channel_topic_to_id_[topic] = id;
    channel_msg_counts_[id] = 0;
    WriteChannelRecord(rec);
    return id;
  }

  bool WriteMessage(uint16_t channel_id,
                    uint32_t sequence,
                    uint64_t log_time_ns,
                    uint64_t publish_time_ns,
                    const uint8_t* cdr_data,
                    size_t cdr_size) {
    if (!is_open_ || cdr_data == nullptr) {
      return false;
    }
    // Message record (opcode 0x05):
    //   uint16 channel_id, uint32 sequence, uint64 log_time, uint64 publish_time, bytes data
    const uint64_t rec_len = 2u + 4u + 8u + 8u + static_cast<uint64_t>(cdr_size);
    const uint8_t opcode = 0x05;
    ofs_.write(reinterpret_cast<const char*>(&opcode), 1);
    WriteU64Raw(rec_len);
    WriteU16Raw(channel_id);
    WriteU32Raw(sequence);
    WriteU64Raw(log_time_ns);
    WriteU64Raw(publish_time_ns);
    if (cdr_size > 0) {
      ofs_.write(reinterpret_cast<const char*>(cdr_data), static_cast<std::streamsize>(cdr_size));
    }

    ++total_messages_;
    ++channel_msg_counts_[channel_id];
    if (log_time_ns < min_log_time_) {
      min_log_time_ = log_time_ns;
    }
    if (log_time_ns > max_log_time_) {
      max_log_time_ = log_time_ns;
    }
    return ofs_.good();
  }

  void Close() {
    if (!is_open_) {
      return;
    }
    // DataEnd record (opcode 0x0F): uint32 data_section_crc (0 = omitted)
    std::vector<uint8_t> data_end;
    AppendU32(data_end, 0u);
    WriteRecord(0x0F, data_end);

    const uint64_t summary_start = static_cast<uint64_t>(ofs_.tellp());

    // Write Summary Section (schemas + channels + statistics) while computing summary CRC32
    uint32_t summary_crc = 0xFFFFFFFFu;
    auto write_summary_rec = [&](uint8_t opcode, const std::vector<uint8_t>& body) {
      uint8_t hdr[9];
      hdr[0] = opcode;
      const uint64_t len = static_cast<uint64_t>(body.size());
      std::memcpy(hdr + 1, &len, 8);
      ofs_.write(reinterpret_cast<const char*>(hdr), 9);
      summary_crc = UpdateCrc32(summary_crc, hdr, 9);
      if (!body.empty()) {
        ofs_.write(reinterpret_cast<const char*>(body.data()),
                   static_cast<std::streamsize>(body.size()));
        summary_crc = UpdateCrc32(summary_crc, body.data(), body.size());
      }
    };

    for (const auto& sc : schemas_) {
      write_summary_rec(0x03, EncodeSchemaBody(sc));
    }
    for (const auto& ch : channels_) {
      write_summary_rec(0x04, EncodeChannelBody(ch));
    }

    // Statistics record (opcode 0x0B)
    std::vector<uint8_t> stats;
    AppendU64(stats, total_messages_);
    AppendU16(stats, static_cast<uint16_t>(schemas_.size()));
    AppendU32(stats, static_cast<uint32_t>(channels_.size()));
    AppendU32(stats, 0u);  // attachment_count
    AppendU32(stats, 0u);  // metadata_count
    AppendU32(stats, 0u);  // chunk_count
    AppendU64(stats, (total_messages_ > 0) ? min_log_time_ : 0ULL);
    AppendU64(stats, (total_messages_ > 0) ? max_log_time_ : 0ULL);
    // map<uint16, uint64> channel_message_counts: uint32 byte_length + pairs
    AppendU32(stats, static_cast<uint32_t>(channel_msg_counts_.size() * 10u));
    for (const auto& [cid, cnt] : channel_msg_counts_) {
      AppendU16(stats, cid);
      AppendU64(stats, cnt);
    }
    write_summary_rec(0x0B, stats);

    // Footer record (opcode 0x02): summary_start, summary_offset_start, summary_crc
    // Per MCAP spec, summary_crc covers all bytes from summary_start up to summary_crc field itself.
    std::vector<uint8_t> footer;
    AppendU64(footer, summary_start);
    AppendU64(footer, 0ULL);  // summary_offset_start = 0 (no summary offset section)
    uint8_t fhdr[9];
    fhdr[0] = 0x02;
    const uint64_t flen = 20ULL;
    std::memcpy(fhdr + 1, &flen, 8);
    summary_crc = UpdateCrc32(summary_crc, fhdr, 9);
    summary_crc = UpdateCrc32(summary_crc, footer.data(), footer.size());
    AppendU32(footer, ~summary_crc);
    WriteRecord(0x02, footer);

    WriteMagic();
    ofs_.flush();
    ofs_.close();
    is_open_ = false;
  }

  uint64_t total_messages() const noexcept { return total_messages_; }
  bool is_open() const noexcept { return is_open_; }

  // Standard self-contained ROS 2 msg schemas for Foxglove Studio decoding
  static const char* SchemaTfMessage() {
    return "geometry_msgs/TransformStamped[] transforms\n"
           "================================================================================\n"
           "MSG: geometry_msgs/TransformStamped\n"
           "std_msgs/Header header\n"
           "string child_frame_id\n"
           "geometry_msgs/Transform transform\n"
           "================================================================================\n"
           "MSG: std_msgs/Header\n"
           "builtin_interfaces/Time stamp\n"
           "string frame_id\n"
           "================================================================================\n"
           "MSG: builtin_interfaces/Time\n"
           "int32 sec\n"
           "uint32 nanosec\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Transform\n"
           "geometry_msgs/Vector3 translation\n"
           "geometry_msgs/Quaternion rotation\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Vector3\n"
           "float64 x\nfloat64 y\nfloat64 z\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Quaternion\n"
           "float64 x\nfloat64 y\nfloat64 z\nfloat64 w\n";
  }

  static const char* SchemaOdometry() {
    return "std_msgs/Header header\n"
           "string child_frame_id\n"
           "geometry_msgs/PoseWithCovariance pose\n"
           "geometry_msgs/TwistWithCovariance twist\n"
           "================================================================================\n"
           "MSG: std_msgs/Header\n"
           "builtin_interfaces/Time stamp\n"
           "string frame_id\n"
           "================================================================================\n"
           "MSG: builtin_interfaces/Time\n"
           "int32 sec\n"
           "uint32 nanosec\n"
           "================================================================================\n"
           "MSG: geometry_msgs/PoseWithCovariance\n"
           "geometry_msgs/Pose pose\n"
           "float64[36] covariance\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Pose\n"
           "geometry_msgs/Point position\n"
           "geometry_msgs/Quaternion orientation\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Point\n"
           "float64 x\nfloat64 y\nfloat64 z\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Quaternion\n"
           "float64 x\nfloat64 y\nfloat64 z\nfloat64 w\n"
           "================================================================================\n"
           "MSG: geometry_msgs/TwistWithCovariance\n"
           "geometry_msgs/Twist twist\n"
           "float64[36] covariance\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Twist\n"
           "geometry_msgs/Vector3 linear\n"
           "geometry_msgs/Vector3 angular\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Vector3\n"
           "float64 x\nfloat64 y\nfloat64 z\n";
  }

  static const char* SchemaPath() {
    return "std_msgs/Header header\n"
           "geometry_msgs/PoseStamped[] poses\n"
           "================================================================================\n"
           "MSG: std_msgs/Header\n"
           "builtin_interfaces/Time stamp\n"
           "string frame_id\n"
           "================================================================================\n"
           "MSG: builtin_interfaces/Time\n"
           "int32 sec\n"
           "uint32 nanosec\n"
           "================================================================================\n"
           "MSG: geometry_msgs/PoseStamped\n"
           "std_msgs/Header header\n"
           "geometry_msgs/Pose pose\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Pose\n"
           "geometry_msgs/Point position\n"
           "geometry_msgs/Quaternion orientation\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Point\n"
           "float64 x\nfloat64 y\nfloat64 z\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Quaternion\n"
           "float64 x\nfloat64 y\nfloat64 z\nfloat64 w\n";
  }

  static const char* SchemaPointCloud2() {
    return "std_msgs/Header header\n"
           "uint32 height\n"
           "uint32 width\n"
           "sensor_msgs/PointField[] fields\n"
           "bool is_bigendian\n"
           "uint32 point_step\n"
           "uint32 row_step\n"
           "uint8[] data\n"
           "bool is_dense\n"
           "================================================================================\n"
           "MSG: std_msgs/Header\n"
           "builtin_interfaces/Time stamp\n"
           "string frame_id\n"
           "================================================================================\n"
           "MSG: builtin_interfaces/Time\n"
           "int32 sec\n"
           "uint32 nanosec\n"
           "================================================================================\n"
           "MSG: sensor_msgs/PointField\n"
           "uint8 INT8=1\nuint8 UINT8=2\nuint8 INT16=3\nuint8 UINT16=4\n"
           "uint8 INT32=5\nuint8 UINT32=6\nuint8 FLOAT32=7\nuint8 FLOAT64=8\n"
           "string name\nuint32 offset\nuint8 datatype\nuint32 count\n";
  }

  static const char* SchemaMarkerArray() {
    return "visualization_msgs/Marker[] markers\n"
           "================================================================================\n"
           "MSG: visualization_msgs/Marker\n"
           "std_msgs/Header header\n"
           "string ns\nint32 id\nint32 type\nint32 action\n"
           "geometry_msgs/Pose pose\n"
           "geometry_msgs/Vector3 scale\n"
           "std_msgs/ColorRGBA color\n"
           "builtin_interfaces/Duration lifetime\n"
           "bool frame_locked\n"
           "geometry_msgs/Point[] points\n"
           "std_msgs/ColorRGBA[] colors\n"
           "string texture_resource\n"
           "sensor_msgs/CompressedImage texture\n"
           "visualization_msgs/UVCoordinate[] uv_coordinates\n"
           "string text\nstring mesh_resource\nbool mesh_use_embedded_materials\n"
           "================================================================================\n"
           "MSG: std_msgs/Header\n"
           "builtin_interfaces/Time stamp\nstring frame_id\n"
           "================================================================================\n"
           "MSG: builtin_interfaces/Time\n"
           "int32 sec\nuint32 nanosec\n"
           "================================================================================\n"
           "MSG: builtin_interfaces/Duration\n"
           "int32 sec\nuint32 nanosec\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Pose\n"
           "geometry_msgs/Point position\ngeometry_msgs/Quaternion orientation\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Point\n"
           "float64 x\nfloat64 y\nfloat64 z\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Quaternion\n"
           "float64 x\nfloat64 y\nfloat64 z\nfloat64 w\n"
           "================================================================================\n"
           "MSG: geometry_msgs/Vector3\n"
           "float64 x\nfloat64 y\nfloat64 z\n"
           "================================================================================\n"
           "MSG: std_msgs/ColorRGBA\n"
           "float32 r\nfloat32 g\nfloat32 b\nfloat32 a\n"
           "================================================================================\n"
           "MSG: sensor_msgs/CompressedImage\n"
           "std_msgs/Header header\nstring format\nuint8[] data\n"
           "================================================================================\n"
           "MSG: visualization_msgs/UVCoordinate\n"
           "float32 u\nfloat32 v\n";
  }

 private:
  struct SchemaRec {
    uint16_t id{0};
    std::string name;
    std::string encoding;
    std::string data;
  };
  struct ChannelRec {
    uint16_t id{0};
    uint16_t schema_id{0};
    std::string topic;
    std::string message_encoding;
  };

  void WriteMagic() {
    static constexpr uint8_t kMagic[8] = {0x89, 'M', 'C', 'A', 'P', 0x30, '\r', '\n'};
    ofs_.write(reinterpret_cast<const char*>(kMagic), 8);
  }

  void WriteU16Raw(uint16_t v) { ofs_.write(reinterpret_cast<const char*>(&v), 2); }
  void WriteU32Raw(uint32_t v) { ofs_.write(reinterpret_cast<const char*>(&v), 4); }
  void WriteU64Raw(uint64_t v) { ofs_.write(reinterpret_cast<const char*>(&v), 8); }

  static void AppendU16(std::vector<uint8_t>& buf, uint16_t v) {
    const size_t pos = buf.size();
    buf.resize(pos + 2);
    std::memcpy(buf.data() + pos, &v, 2);
  }
  static void AppendU32(std::vector<uint8_t>& buf, uint32_t v) {
    const size_t pos = buf.size();
    buf.resize(pos + 4);
    std::memcpy(buf.data() + pos, &v, 4);
  }
  static void AppendU64(std::vector<uint8_t>& buf, uint64_t v) {
    const size_t pos = buf.size();
    buf.resize(pos + 8);
    std::memcpy(buf.data() + pos, &v, 8);
  }
  static void AppendString(std::vector<uint8_t>& buf, const std::string& s) {
    AppendU32(buf, static_cast<uint32_t>(s.size()));
    buf.insert(buf.end(), s.begin(), s.end());
  }

  static std::vector<uint8_t> EncodeSchemaBody(const SchemaRec& sc) {
    std::vector<uint8_t> body;
    AppendU16(body, sc.id);
    AppendString(body, sc.name);
    AppendString(body, sc.encoding);
    AppendString(body, sc.data);
    return body;
  }

  static std::vector<uint8_t> EncodeChannelBody(const ChannelRec& ch) {
    std::vector<uint8_t> body;
    AppendU16(body, ch.id);
    AppendU16(body, ch.schema_id);
    AppendString(body, ch.topic);
    AppendString(body, ch.message_encoding);
    AppendU32(body, 0u);  // empty metadata map
    return body;
  }

  void WriteRecord(uint8_t opcode, const std::vector<uint8_t>& body) {
    ofs_.write(reinterpret_cast<const char*>(&opcode), 1);
    WriteU64Raw(static_cast<uint64_t>(body.size()));
    if (!body.empty()) {
      ofs_.write(reinterpret_cast<const char*>(body.data()),
                 static_cast<std::streamsize>(body.size()));
    }
  }

  void WriteSchemaRecord(const SchemaRec& sc) { WriteRecord(0x03, EncodeSchemaBody(sc)); }
  void WriteChannelRecord(const ChannelRec& ch) { WriteRecord(0x04, EncodeChannelBody(ch)); }

  static uint32_t UpdateCrc32(uint32_t crc, const uint8_t* data, size_t len) noexcept {
    for (size_t i = 0; i < len; ++i) {
      crc ^= static_cast<uint32_t>(data[i]);
      for (int b = 0; b < 8; ++b) {
        crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
      }
    }
    return crc;
  }

  std::ofstream ofs_;
  bool is_open_{false};
  uint16_t next_schema_id_{1};
  uint16_t next_channel_id_{1};
  std::vector<SchemaRec> schemas_;
  std::vector<ChannelRec> channels_;
  std::unordered_map<std::string, uint16_t> schema_name_to_id_;
  std::unordered_map<std::string, uint16_t> channel_topic_to_id_;
  std::map<uint16_t, uint64_t> channel_msg_counts_;
  uint64_t total_messages_{0};
  uint64_t min_log_time_{std::numeric_limits<uint64_t>::max()};
  uint64_t max_log_time_{0};
};

}  // namespace omnicarto_tools
