#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_storage/topic_metadata.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "omnicarto/common/types.h"
#include "omnicarto_ros2/ros_conversions.h"

namespace {

struct Aabb {
  Eigen::Vector3d min_pt;
  Eigen::Vector3d max_pt;
};

bool HitBox(const Eigen::Vector3d& o, const Eigen::Vector3d& d, const Aabb& b, double& t_hit) {
  double tmin = 0.30;
  double tmax = 90.0;
  for (int a = 0; a < 3; ++a) {
    if (std::abs(d[a]) < 1e-12) {
      if (o[a] < b.min_pt[a] || o[a] > b.max_pt[a]) {
        return false;
      }
    } else {
      const double inv = 1.0 / d[a];
      double t1 = (b.min_pt[a] - o[a]) * inv;
      double t2 = (b.max_pt[a] - o[a]) * inv;
      if (t1 > t2) {
        std::swap(t1, t2);
      }
      tmin = std::max(tmin, t1);
      tmax = std::min(tmax, t2);
      if (tmin > tmax) {
        return false;
      }
    }
  }
  t_hit = tmin;
  return true;
}

double RaycastAsymmetricHall(const Eigen::Vector3d& orig, const Eigen::Vector3d& dir) {
  const Eigen::Vector3d rmin(-6.5, -5.5, -1.6);
  const Eigen::Vector3d rmax(10.5, 5.5, 2.6);
  double best = std::numeric_limits<double>::infinity();

  for (int a = 0; a < 3; ++a) {
    if (std::abs(dir[a]) <= 1e-12) {
      continue;
    }
    const double w = (dir[a] > 0.0) ? rmax[a] : rmin[a];
    const double s = (w - orig[a]) / dir[a];
    if (s > 0.30 && s < best) {
      best = s;
    }
  }

  // Asymmetric structural pillars & bays so 3D ScanContext place recognition is unique
  const std::vector<Aabb> bays = {
      {{-5.2, 2.4, -1.6}, {-2.6, 4.4, 2.4}},
      {{4.5, 2.6, -1.6}, {7.8, 4.5, 2.5}},
      {{5.2, -4.6, -1.6}, {8.5, -2.4, 1.4}},
      {{-4.8, -4.5, -1.6}, {-2.8, -2.5, 2.5}},
  };
  for (const auto& bay : bays) {
    double tb = 0.0;
    if (HitBox(orig, dir, bay, tb) && tb < best) {
      best = tb;
    }
  }
  return best;
}

template <typename MsgT>
void WriteBagMessage(rosbag2_cpp::Writer& writer,
                     const MsgT& msg,
                     const std::string& topic,
                     const std::string& type_name,
                     omnicarto::common::Timestamp ts_ns) {
  rclcpp::Serialization<MsgT> serializer;
  auto serialized = std::make_shared<rclcpp::SerializedMessage>();
  serializer.serialize_message(&msg, serialized.get());

  auto bag_msg = std::make_shared<rosbag2_storage::SerializedBagMessage>();
  bag_msg->topic_name = topic;
#if defined(ROSBAG2_CPP_VERSION_MAJOR) && ROSBAG2_CPP_VERSION_MAJOR >= 1
  bag_msg->recv_timestamp = ts_ns;
#else
  bag_msg->time_stamp = ts_ns;
#endif
  bag_msg->serialized_data = std::shared_ptr<rcutils_uint8_array_t>(
      new rcutils_uint8_array_t(serialized->release_rcl_serialized_message()),
      [](rcutils_uint8_array_t* p) {
        auto rc = rcutils_uint8_array_fini(p);
        (void)rc;
        delete p;
      });
  (void)type_name;
  writer.write(bag_msg);
}

}  // namespace

// Generates a miniature synthetic multi-sensor `rosbag2` dataset (200 Hz IMU, 20 Hz PointCloud2
// with per-point `offset_time`, 20 Hz Wheel Odometry) + ground-truth TUM file & matching YAML.
int main(int argc, char** argv) {
  if (argc < 4) {
    std::cerr << "Usage: " << argv[0]
              << " <output_bag_dir> <output_config.yaml> <output_gt.tum> [duration_sec]\n";
    return EXIT_FAILURE;
  }

  const std::string bag_dir = argv[1];
  const std::string cfg_path = argv[2];
  const std::string gt_tum_path = argv[3];
  const double duration_sec = (argc >= 5) ? std::stod(argv[4]) : 4.0;

  // 1. Write matching self-contained YAML configuration
  {
    std::ofstream ofs(cfg_path, std::ios::trunc);
    ofs << R"yaml(platform:
  type: "UGV"
  base_frame_id: "base_link"
  enable_non_holonomic_constraint: false
  enable_wheel_odometry: true
  enable_z_damping: true
  enable_gravity_alignment: true
  wheel_slip_chi2_threshold: 7.815

sensors:
  imu:
    sensor_id: 0
    frame_id: "imu_link"
    rate_hz: 200.0
    gravity_norm_mps2: 9.81
  lidars:
    - sensor_id: 0
      name: "synth_lidar"
      model: "hesai_xt32"
      scan_rate_hz: 20.0
      min_range_m: 0.3
      max_range_m: 80.0
      range_noise_std_m: 0.01
      angle_noise_std_rad: 0.001
      extrinsic:
        parent_frame: "imu_link"
        child_frame: "lidar_roof"
        rotation: {w: 1.0, x: 0.0, y: 0.0, z: 0.0}
        translation: [0.0, 0.0, 0.0]
        time_offset_sec: 0.0
  wheel_odom:
    enabled: true
    sensor_id: 0
    extrinsic:
      parent_frame: "imu_link"
      child_frame: "wheel_base"
      rotation: {w: 1.0, x: 0.0, y: 0.0, z: 0.0}
      translation: [0.0, 0.0, 0.0]
      time_offset_sec: 0.0

algorithm:
  mode: "MAPPING"
  frontend:
    slice_period_sec: 0.05
    latency_guard_sec: 0.0
    ieskf_max_iterations: 5
    ivox_resolution_m: 0.45
    degeneracy_eigenvalue_threshold: 35.0
  backend:
    keyframe_translation_m: 0.25
    keyframe_rotation_rad: 0.12
    submap_keyframe_count: 3
    enable_loop_closure: true
  localization:
    correction_rate_hz: 5.0
    fixed_lag_window_size: 8
    scan_to_map_truncation_dist_m: 0.30
    max_translation_correction_speed_mps: 0.40
    max_rotation_correction_speed_radps: 0.30
    correction_smoothing_alpha: 0.45
    tracking_min_inlier_ratio: 0.30
    reloc_significance_ratio: 1.05

ros2:
  map_frame: "map"
  odom_frame: "odom"
  base_frame: "base_link"
  publish_odom_tf: true
  imu_topic: "/synth/imu"
  wheel_odom_topic: "/synth/wheel_odom"
  lidar_topics:
    - sensor_id: 0
      topic: "/synth/lidar_points"
      msg_type: "PointCloud2"
)yaml";
  }

  // 2. Open rosbag2 writer (SQLite3 default storage)
  rosbag2_cpp::Writer writer;
  rosbag2_storage::StorageOptions sopts;
  sopts.uri = bag_dir;
  sopts.storage_id = "sqlite3";
  writer.open(sopts);

  writer.create_topic({"/synth/imu", "sensor_msgs/msg/Imu", "cdr", ""});
  writer.create_topic({"/synth/wheel_odom", "nav_msgs/msg/Odometry", "cdr", ""});
  writer.create_topic({"/synth/lidar_points", "sensor_msgs/msg/PointCloud2", "cdr", ""});

  // Physically consistent C^1 trajectory starting from 0.20s standstill (for clean IMU gravity
  // alignment & undistorted initial IVoxMap seed), followed by a smooth 0.50s cosine acceleration
  // ramp up to v_max = 1.10 m/s, omega_max = 0.14 rad/s.
  constexpr double kPi = 3.14159265358979323846;
  const double t_standstill = 0.20;
  const double t_ramp = 0.50;
  const double v_max = 1.10;
  const double omega_max = 0.14;

  const auto kinematics_at = [&](double t, double& v_out, double& dv_out, double& wz_out) {
    if (t <= t_standstill) {
      v_out = 0.0;
      dv_out = 0.0;
      wz_out = 0.0;
    } else if (t < t_standstill + t_ramp) {
      const double tau = (t - t_standstill) / t_ramp;
      const double s = 0.5 * (1.0 - std::cos(kPi * tau));
      v_out = v_max * s;
      dv_out = v_max * (0.5 * kPi / t_ramp) * std::sin(kPi * tau);
      wz_out = omega_max * s;
    } else {
      v_out = v_max;
      dv_out = 0.0;
      wz_out = omega_max;
    }
  };

  // Pre-integrate dense 0.5 ms ground-truth lookup table so pose & IMU kinematics match < 0.01 mm
  constexpr double kDtLut = 0.0005;
  const int lut_steps = static_cast<int>(std::ceil((duration_sec + 0.2) / kDtLut)) + 2;
  std::vector<omnicarto::common::Pose3d> pose_lut(static_cast<size_t>(lut_steps));
  {
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    double yaw = 0.0;
    pose_lut[0] = omnicarto::common::Pose3d::Identity();
    for (int k = 1; k < lut_steps; ++k) {
      const double tm = (static_cast<double>(k) - 0.5) * kDtLut;
      double v = 0.0, dv = 0.0, wz = 0.0;
      kinematics_at(tm, v, dv, wz);
      const double yaw_mid = yaw + 0.5 * wz * kDtLut;
      p.x() += v * std::cos(yaw_mid) * kDtLut;
      p.y() += v * std::sin(yaw_mid) * kDtLut;
      yaw += wz * kDtLut;
      pose_lut[static_cast<size_t>(k)] = omnicarto::common::Pose3d(
          omnicarto::common::ExpSO3(Eigen::Vector3d(0.0, 0.0, yaw)), p);
    }
  }

  const auto gt_pose_at = [&](double t) {
    const double clamped_t = std::max(0.0, t);
    const double idx_f = clamped_t / kDtLut;
    const size_t i0 = std::min(static_cast<size_t>(idx_f), pose_lut.size() - 2);
    const double alpha = std::clamp(idx_f - static_cast<double>(i0), 0.0, 1.0);
    return omnicarto::common::InterpolateSE3(pose_lut[i0], pose_lut[i0 + 1], alpha);
  };

  // Base epoch offset (e.g. 1000.0 s) so header stamps > 0
  constexpr omnicarto::common::Timestamp kEpochBaseNs = 1'000'000'000'000LL;
  const int num_slices = std::max(10, static_cast<int>(std::round(duration_sec / 0.05)));

  // Initial static IMU sample at t = 0
  {
    sensor_msgs::msg::Imu imu0;
    imu0.header.stamp = omnicarto_ros2::TimestampNsToRosTime(kEpochBaseNs);
    imu0.header.frame_id = "imu_link";
    imu0.angular_velocity.z = 0.0;
    imu0.linear_acceleration.x = 0.0;
    imu0.linear_acceleration.y = 0.0;
    imu0.linear_acceleration.z = 9.81;
    WriteBagMessage(writer, imu0, "/synth/imu", "sensor_msgs/msg/Imu", kEpochBaseNs);
  }

  std::ofstream gt_ofs(gt_tum_path, std::ios::trunc);
  gt_ofs << "# timestamp tx ty tz qx qy qz qw\n" << std::fixed;

  std::mt19937_64 rng(424242ULL);
  std::normal_distribution<double> r_noise(0.0, 0.003);

  for (int s = 0; s < num_slices; ++s) {
    const double t0 = s * 0.05;
    const double t1 = (s + 1) * 0.05;

    for (int im = 1; im <= 10; ++im) {
      const double ti = t0 + im * 0.005;
      const omnicarto::common::Timestamp ts_ns =
          kEpochBaseNs + omnicarto::common::SecondsToTimestamp(ti);
      double v_i = 0.0, dv_i = 0.0, wz_i = 0.0;
      kinematics_at(ti, v_i, dv_i, wz_i);
      sensor_msgs::msg::Imu imu;
      imu.header.stamp = omnicarto_ros2::TimestampNsToRosTime(ts_ns);
      imu.header.frame_id = "imu_link";
      imu.angular_velocity.z = wz_i;
      imu.linear_acceleration.x = dv_i;
      imu.linear_acceleration.y = wz_i * v_i;
      imu.linear_acceleration.z = 9.81;
      WriteBagMessage(writer, imu, "/synth/imu", "sensor_msgs/msg/Imu", ts_ns);
    }

    const omnicarto::common::Timestamp slice_end_ns =
        kEpochBaseNs + omnicarto::common::SecondsToTimestamp(t1);
    const omnicarto::common::Timestamp slice_start_ns =
        kEpochBaseNs + omnicarto::common::SecondsToTimestamp(t0);

    // Wheel odometry at slice_end_ns
    double v_end = 0.0, dv_end = 0.0, wz_end = 0.0;
    kinematics_at(t1, v_end, dv_end, wz_end);
    nav_msgs::msg::Odometry wodom;
    wodom.header.stamp = omnicarto_ros2::TimestampNsToRosTime(slice_end_ns);
    wodom.header.frame_id = "odom";
    wodom.child_frame_id = "wheel_base";
    wodom.twist.twist.linear.x = v_end;
    wodom.twist.twist.angular.z = wz_end;
    WriteBagMessage(writer, wodom, "/synth/wheel_odom", "nav_msgs/msg/Odometry", slice_end_ns);

    // PointCloud2 with x, y, z, intensity, t (uint32 offset_ns relative to slice_start_ns)
    constexpr uint32_t kNumPts = 3200;
    sensor_msgs::msg::PointCloud2 pc2;
    pc2.header.stamp = omnicarto_ros2::TimestampNsToRosTime(slice_start_ns);
    pc2.header.frame_id = "lidar_roof";
    pc2.height = 1;
    pc2.width = kNumPts;
    pc2.is_bigendian = false;
    pc2.is_dense = true;
    pc2.point_step = 20;
    pc2.row_step = pc2.point_step * pc2.width;
    pc2.fields.resize(5);
    const char* fnames[5] = {"x", "y", "z", "intensity", "t"};
    const uint8_t fdtypes[5] = {
        sensor_msgs::msg::PointField::FLOAT32,
        sensor_msgs::msg::PointField::FLOAT32,
        sensor_msgs::msg::PointField::FLOAT32,
        sensor_msgs::msg::PointField::FLOAT32,
        sensor_msgs::msg::PointField::UINT32,
    };
    for (int f = 0; f < 5; ++f) {
      pc2.fields[static_cast<size_t>(f)].name = fnames[f];
      pc2.fields[static_cast<size_t>(f)].offset = static_cast<uint32_t>(f * 4);
      pc2.fields[static_cast<size_t>(f)].datatype = fdtypes[f];
      pc2.fields[static_cast<size_t>(f)].count = 1;
    }
    pc2.data.resize(pc2.row_step);

    for (uint32_t i = 0; i < kNumPts; ++i) {
      const double frac = static_cast<double>(i + 1) / static_cast<double>(kNumPts);
      const double t_pt = t0 + frac * 0.05;
      const auto T_W_I = gt_pose_at(t_pt);

      const double z = 0.85 - 1.70 * ((static_cast<double>(i) + 0.5) / static_cast<double>(kNumPts));
      const double r_xy = std::sqrt(std::max(0.0, 1.0 - z * z));
      const double az = 2.399963229728653 * static_cast<double>(i + static_cast<uint32_t>(s) * 29);
      const Eigen::Vector3d d_I(r_xy * std::cos(az), r_xy * std::sin(az), z);
      const double dist = std::max(0.35, RaycastAsymmetricHall(T_W_I.translation, T_W_I.RotateVector(d_I)) + r_noise(rng));
      const Eigen::Vector3f p_f = (dist * d_I).cast<float>();
      const float inten = 120.0f;
      const uint32_t offset_ns =
          static_cast<uint32_t>(std::llround(frac * 0.05 * 1e9));

      uint8_t* dst = pc2.data.data() + i * pc2.point_step;
      std::memcpy(dst + 0, &p_f.x(), 4);
      std::memcpy(dst + 4, &p_f.y(), 4);
      std::memcpy(dst + 8, &p_f.z(), 4);
      std::memcpy(dst + 12, &inten, 4);
      std::memcpy(dst + 16, &offset_ns, 4);
    }
    WriteBagMessage(writer, pc2, "/synth/lidar_points", "sensor_msgs/msg/PointCloud2", slice_end_ns);

    // Record exact ground-truth TUM entry at slice_end_ns
    const auto gt_end = gt_pose_at(t1);
    const double t_sec = omnicarto::common::TimestampToSeconds(slice_end_ns);
    gt_ofs << std::setprecision(9) << t_sec << " "
           << std::setprecision(6) << gt_end.translation.x() << " "
           << gt_end.translation.y() << " " << gt_end.translation.z() << " "
           << std::setprecision(8) << gt_end.rotation.x() << " "
           << gt_end.rotation.y() << " " << gt_end.rotation.z() << " "
           << gt_end.rotation.w() << "\n";
  }

  std::cout << "[generate_synthetic_bag] Wrote " << num_slices
            << " slices to rosbag2: " << bag_dir << "\n";
  return EXIT_SUCCESS;
}
