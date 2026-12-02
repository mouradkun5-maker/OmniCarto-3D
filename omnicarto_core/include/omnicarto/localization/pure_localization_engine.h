#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/backend/factor_graph_optimizer.h"
#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto/frontend/lio_frontend.h"
#include "omnicarto/io/omap_io.h"
#include "omnicarto/localization/global_relocalizer.h"
#include "omnicarto/localization/prior_map.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {
namespace localization {

enum class LocalizationState : uint8_t {
  kUninitialized = 0,
  kRelocating = 1,
  kTracking = 2,
  kDegraded = 3,
  kLost = 4,
};

struct LocalizationHealth {
  LocalizationState state{LocalizationState::kUninitialized};
  RelocStage last_reloc_stage{RelocStage::kNone};
  double inlier_ratio{0.0};
  double inlier_rmse_m{0.0};
  bool frontend_degenerate{false};
  uint64_t relocalization_count{0};
  uint64_t global_correction_count{0};
  common::Timestamp last_correction_timestamp_ns{0};
};

struct alignas(16) LocalizationOutputFrame {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  uint64_t frame_id{0};
  common::Timestamp timestamp_ns{0};
  common::Pose3d T_odom_base{};
  common::Pose3d T_map_odom{};
  common::Pose3d T_map_base{};
  Eigen::Vector3d velocity_map{Eigen::Vector3d::Zero()};
  frontend::FrontendHealthStatus frontend_health{};
  LocalizationHealth localization_health{};
};

struct PureLocalizationConfig {
  double correction_rate_hz{4.0};                       // 2-5 Hz low-rate correction thread
  size_t fixed_lag_window_size{10};                     // Fixed-lag smoother pose count
  double local_map_extract_radius_m{45.0};              // Reference extraction radius
  double scan_to_map_truncation_dist_m{0.30};           // Hard outlier truncation gate
  double max_translation_correction_speed_mps{0.35};    // Max T_map_odom linear velocity [m/s]
  double max_rotation_correction_speed_radps{0.25};     // Max T_map_odom angular velocity [rad/s]
  double correction_smoothing_alpha{0.35};              // First-order smoothing gain in (0, 1]
  bool snap_on_cold_start_reloc{true};                  // Instantaneous T_map_odom reset on cold-start/LOST reloc

  double tracking_min_inlier_ratio{0.35};
  double max_tracking_rmse_m{0.18};
  double lost_inlier_ratio_threshold{0.15};
  int lost_consecutive_frames{5};

  bool start_background_thread{true};
  GlobalRelocalizerConfig relocalizer{};

  static PureLocalizationConfig FromSystemConfig(const config::SystemConfig& sys_cfg) {
    PureLocalizationConfig out;
    const auto& l = sys_cfg.algorithm.localization;
    out.correction_rate_hz = l.correction_rate_hz;
    out.fixed_lag_window_size = l.fixed_lag_window_size;
    out.local_map_extract_radius_m = l.local_map_extract_radius_m;
    out.scan_to_map_truncation_dist_m = l.scan_to_map_truncation_dist_m;
    out.max_translation_correction_speed_mps = l.max_translation_correction_speed_mps;
    out.max_rotation_correction_speed_radps = l.max_rotation_correction_speed_radps;
    out.correction_smoothing_alpha = l.correction_smoothing_alpha;
    out.tracking_min_inlier_ratio = l.tracking_min_inlier_ratio;
    out.lost_inlier_ratio_threshold = l.lost_inlier_ratio_threshold;
    out.lost_consecutive_frames = l.lost_consecutive_frames;
    out.relocalizer = GlobalRelocalizerConfig::FromSystemConfig(sys_cfg);
    return out;
  }
};

// Lightweight Lie-manifold Fixed-Lag Smoother fusing frontend odometry increments, truncated
// Scan-to-Map poses, online prior 6D/3D Landmarks, and lever-arm RTK over a sliding window of W
// poses.
//
// Thread-safety: Thread-compatible (owned exclusively by PureLocalizationEngine's correction worker).
class FixedLagSmoother {
 public:
  struct OnlineLandmark6DObs {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    common::Pose3d T_map_landmark{};
    common::Pose3d measured_T_imu_landmark{};
    backend::Matrix6d info_matrix{backend::Matrix6d::Identity() * 100.0};
  };

  struct OnlineLandmark3DObs {
    Eigen::Vector3d p_map_landmark{Eigen::Vector3d::Zero()};
    Eigen::Vector3d measured_p_imu_landmark{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d info_matrix{Eigen::Matrix3d::Identity() * 100.0};
  };

  struct OnlineGnssObs {
    Eigen::Vector3d lever_arm_in_imu{Eigen::Vector3d::Zero()};
    Eigen::Vector3d measured_map_pos{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d info_matrix{Eigen::Matrix3d::Identity() * 25.0};
  };

  struct alignas(16) WindowNodeInput {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    common::Timestamp timestamp_ns{0};
    common::Pose3d T_odom_imu{};
    common::Pose3d initial_T_map_imu{};
    backend::Matrix6d frontend_pose_cov{backend::Matrix6d::Identity() * 1e-3};

    bool has_scan_to_map{false};
    common::Pose3d measured_s2m_pose{};
    backend::Matrix6d s2m_covariance{backend::Matrix6d::Identity() * 1e-3};

    std::vector<OnlineLandmark6DObs> landmarks_6d;
    std::vector<OnlineLandmark3DObs> landmarks_3d;
    std::optional<OnlineGnssObs> gnss;
  };

  explicit FixedLagSmoother(size_t window_size = 10);

  void Reset(common::Timestamp timestamp_ns,
             const common::Pose3d& T_odom_imu,
             const common::Pose3d& initial_T_map_imu,
             const backend::Matrix6d& initial_cov);

  // Appends a new state node, evicts oldest node beyond `window_size`, solves sliding-window LM on
  // SE(3)^W, and returns the smoothed latest global pose T_map_imu.
  common::Pose3d AddNodeAndSolve(const WindowNodeInput& input);

  bool Initialized() const noexcept { return !window_.empty(); }
  size_t Size() const noexcept { return window_.size(); }
  void Clear() { window_.clear(); }

 private:
  struct alignas(16) StoredWindowNode {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    common::Timestamp timestamp_ns{0};
    common::Pose3d T_odom_imu{};
    common::Pose3d T_map_imu{};
    common::Pose3d boundary_prior_pose{};
    backend::Matrix6d boundary_prior_info{backend::Matrix6d::Identity() * 200.0};

    common::Pose3d delta_odom_from_prev{};
    backend::Matrix6d odom_info_from_prev{backend::Matrix6d::Identity() * 500.0};

    bool has_scan_to_map{false};
    common::Pose3d measured_s2m_pose{};
    backend::Matrix6d s2m_info{backend::Matrix6d::Identity() * 100.0};

    std::vector<OnlineLandmark6DObs> landmarks_6d;
    std::vector<OnlineLandmark3DObs> landmarks_3d;
    std::optional<OnlineGnssObs> gnss;
  };

  static backend::Matrix6d InvertCov6dSafe(const backend::Matrix6d& cov);
  void SolveWindowLM();

  size_t window_size_{10};
  std::deque<StoredWindowNode> window_;
};

// Production dual-rate pure localization & cold-start relocalization state machine:
//   - High-rate path (20-100 Hz): Multi-LiDAR IESKF local odometry T_odom_base + body-pivoted
//     rate-limited SE(3) filter on T_map_odom (zero jump guarantee for motion control).
//   - Low-rate worker thread (2-5 Hz): Truncated Scan-to-Map registration against frozen `.omap`
//     PriorMap + online Prior Landmark & RTK fusion via FixedLagSmoother + LocalizationHealth
//     monitoring & automatic LOST -> RELOCATING -> TRACKING recovery.
//
// Thread-safety: Thread-safe.
class PureLocalizationEngine {
 public:
  explicit PureLocalizationEngine(
      const config::SystemConfig& system_config,
      const PureLocalizationConfig& loc_config = PureLocalizationConfig{});
  ~PureLocalizationEngine();

  PureLocalizationEngine(const PureLocalizationEngine&) = delete;
  PureLocalizationEngine& operator=(const PureLocalizationEngine&) = delete;

  // Loads and freezes a `.omap` file from disk or from an in-memory `OmapData` structure.
  bool LoadPriorMapFromFile(const std::string& omap_path, std::string* error_msg = nullptr);
  bool LoadPriorMap(const io::OmapData& omap_data, std::string* error_msg = nullptr);

  // Injects an external manual pose hint (triggers Priority-4 relocalization if unlocalized/lost).
  void SetManualInitialPoseHint(const common::Pose3d& T_map_base);

  // Marks localization as LOST (e.g. external E-stop / kidnapping trigger), causing immediate
  // automatic relocalization on the next scan.
  void TriggerRelocalization();

  // Sensor ingestion APIs (thread-safe):
  void AddImu(const sensor::ImuData& imu);
  void AddWheelOdom(const sensor::WheelOdomData& wheel_odom);
  void AddGnss(const sensor::GnssData& gnss);
  void AddLandmark(const sensor::LandmarkObservation& landmark);

  // High-rate LiDAR packet ingestion; appends smooth `LocalizationOutputFrame`s if `out_frames`
  // is non-null. Returns number of frames produced.
  size_t AddLidarPacket(const sensor::PointCloudPacket& packet,
                        std::vector<LocalizationOutputFrame>* out_frames = nullptr);

  // Deterministically waits until any pending low-rate global correction / relocalization job has
  // completed in the background worker thread.
  void FlushCorrectionAndWait();

  // Enables deterministic offline backpressure: prevents overwriting in-flight 2-5 Hz scan-to-map
  // corrections or cold-start relocalization jobs during 20x-50x full-speed bag replay.
  void SetDeterministicBackpressure(bool enabled) noexcept {
    deterministic_backpressure_.store(enabled, std::memory_order_relaxed);
  }
  bool DeterministicBackpressure() const noexcept {
    return deterministic_backpressure_.load(std::memory_order_relaxed);
  }

  // Thread-safe state & health accessors:
  LocalizationHealth GetHealth() const;
  common::Pose3d GetMapToOdomTransform() const;
  std::optional<LocalizationOutputFrame> GetLatestOutputFrame() const;
  bool HasPriorMap() const;

  // Pure mathematical helper exposed for unit testing rate-limited jump-free T_map_odom updates:
  static common::Pose3d StepRateLimitedMapToOdom(const common::Pose3d& current_T_map_odom,
                                                 const common::Pose3d& target_T_map_odom,
                                                 const common::Pose3d& current_T_odom_base,
                                                 double dt_sec,
                                                 double smoothing_alpha,
                                                 double max_trans_speed_mps,
                                                 double max_rot_speed_radps);

 private:
  struct alignas(16) CorrectionJob {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    uint64_t seq{0};
    common::Timestamp timestamp_ns{0};
    common::Pose3d T_odom_imu{};
    backend::Matrix6d frontend_pose_cov{backend::Matrix6d::Identity() * 1e-3};
    bool frontend_degenerate{false};
    std::vector<Eigen::Vector3d> scan_in_imu;
    std::optional<sensor::GnssData> gnss;
    std::vector<sensor::LandmarkObservation> landmarks;
    std::optional<common::Pose3d> manual_pose_hint;
  };

  void StartWorker();
  void StopWorker();
  void WorkerLoop();
  void ExecuteCorrectionJob(const CorrectionJob& job);

  config::SystemConfig system_config_;
  PureLocalizationConfig config_;
  frontend::LioFrontend frontend_;

  mutable std::mutex state_mutex_;
  std::shared_ptr<const PriorMap> prior_map_;
  std::shared_ptr<const GlobalRelocalizer> relocalizer_;

  LocalizationHealth health_{};
  common::Pose3d current_T_map_odom_{};
  common::Pose3d target_T_map_odom_{};
  common::Timestamp last_high_rate_ts_ns_{common::kInvalidTimestamp};
  common::Timestamp last_dispatched_correction_ts_ns_{common::kInvalidTimestamp};
  int consecutive_low_inlier_frames_{0};
  std::optional<LocalizationOutputFrame> latest_output_frame_;

  // Buffered async external observations consumed by the next correction job
  std::optional<sensor::GnssData> pending_gnss_;
  std::vector<sensor::LandmarkObservation> pending_landmarks_;
  std::optional<common::Pose3d> pending_manual_hint_;

  // Background low-rate global correction worker synchronization
  mutable std::mutex worker_mutex_;
  std::condition_variable cv_job_;
  std::condition_variable cv_job_done_;
  std::thread worker_thread_;
  bool worker_running_{false};
  std::atomic<bool> deterministic_backpressure_{false};
  uint64_t submitted_job_seq_{0};
  uint64_t completed_job_seq_{0};
  std::optional<CorrectionJob> pending_job_;

  // Owned exclusively by the correction worker thread (or under worker_mutex_ when resetting)
  FixedLagSmoother fixed_lag_smoother_;
};

}  // namespace localization
}  // namespace omnicarto
