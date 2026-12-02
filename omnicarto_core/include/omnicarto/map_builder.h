#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/backend/pose_graph_backend.h"
#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto/frontend/lio_frontend.h"
#include "omnicarto/io/omap_io.h"
#include "omnicarto/localization/pure_localization_engine.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {

enum class OperatingMode : uint8_t {
  kIdle = 0,
  kMapping = 1,
  kPureLocalization = 2,
};

struct alignas(16) SystemStateSnapshot {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  OperatingMode mode{OperatingMode::kIdle};
  uint64_t frame_id{0};
  common::Timestamp timestamp_ns{0};

  common::Pose3d T_odom_base{};
  common::Pose3d T_map_odom{};
  common::Pose3d T_map_base{};
  Eigen::Vector3d velocity_map{Eigen::Vector3d::Zero()};

  frontend::FrontendHealthStatus frontend_health{};
  localization::LocalizationHealth localization_health{};
};

struct OfflineBackpressureConfig {
  // When enabled (e.g. in `offline_runner` at 20x-50x speed), prevents async backend optimization
  // and low-rate pure-localization correction workers from starving or dropping frames.
  bool enabled{false};
  uint64_t max_pending_backend_mutations{6};
};

// Top-level lifecycle & scheduling facade of OmniCarto-3D (analogous to Cartographer MapBuilder).
//
// Encapsulates clean runtime transitions among `IDLE`, `MAPPING`, and `PURE_LOCALIZATION`,
// unified multi-modal sensor ingestion (`AddLidarPacket`, `AddImu`, `AddWheelOdom`, `AddGnss`,
// `AddLandmark`), `.omap` persistence, and lock-free user callbacks.
//
// Thread-safety: Thread-safe. User callbacks are ALWAYS invoked outside internal mutexes.
class MapBuilder {
 public:
  using StateUpdateCallback = std::function<void(const SystemStateSnapshot&)>;
  using ModeChangeCallback =
      std::function<void(OperatingMode previous_mode, OperatingMode new_mode)>;

  explicit MapBuilder(const config::SystemConfig& config);
  ~MapBuilder();

  MapBuilder(const MapBuilder&) = delete;
  MapBuilder& operator=(const MapBuilder&) = delete;

  // ---------------------------------------------------------------------------
  // Operating Mode State Machine Transitions (IDLE <-> MAPPING <-> PURE_LOCALIZATION)
  // ---------------------------------------------------------------------------
  bool StartMapping();
  bool StartPureLocalization(const std::string& omap_path, std::string* error_msg = nullptr);
  bool StartPureLocalization(const io::OmapData& omap_data, std::string* error_msg = nullptr);
  void StopToIdle();

  OperatingMode GetOperatingMode() const;

  // ---------------------------------------------------------------------------
  // Minimalist Unified Sensor Ingestion Interface
  // ---------------------------------------------------------------------------
  void AddLidarPacket(const sensor::PointCloudPacket& packet);
  void AddImu(const sensor::ImuData& imu);
  void AddWheelOdom(const sensor::WheelOdomData& wheel_odom);
  void AddGnss(const sensor::GnssData& gnss);
  void AddLandmark(const sensor::LandmarkObservation& landmark);

  // ---------------------------------------------------------------------------
  // Callbacks, Prior Constraints, Reloc Hints & Map Serialization
  // ---------------------------------------------------------------------------
  void SetStateUpdateCallback(StateUpdateCallback callback);
  void SetModeChangeCallback(ModeChangeCallback callback);

  void SetInitialPoseHint(const common::Pose3d& T_map_base);
  void TriggerRelocalization();

  void RegisterKnownLandmark6D(
      int32_t landmark_id,
      const common::Pose3d& T_world_landmark,
      const backend::Matrix6d& prior_cov = backend::Matrix6d::Identity() * 1e-6);

  void RegisterKnownLandmark3D(
      int32_t landmark_id,
      const Eigen::Vector3d& p_world_landmark,
      const Eigen::Matrix3d& prior_cov = Eigen::Matrix3d::Identity() * 1e-6);

  void SetFixedEnuOriginLla(const Eigen::Vector3d& origin_lla_deg_m);

  // Flushes asynchronous backend / localization workers for deterministic inspection.
  void Flush();

  // Configures deterministic offline backpressure for high-speed rosbag replay.
  void SetOfflineBackpressure(const OfflineBackpressureConfig& bp_config);
  OfflineBackpressureConfig GetOfflineBackpressure() const;

  // Exports or saves the active/completed SLAM map into a `.omap` container.
  io::OmapData ExportMapData(bool run_final_optimization = false);
  bool SaveMap(const std::string& omap_path,
               bool run_final_optimization = true,
               io::CompressionType compression = io::DefaultCompressionType(),
               std::string* error_msg = nullptr);

  std::optional<SystemStateSnapshot> GetLatestState() const;

 private:
  struct KnownLm6Entry {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    int32_t id{0};
    common::Pose3d pose{};
    backend::Matrix6d cov{backend::Matrix6d::Identity() * 1e-6};
  };
  struct KnownLm3Entry {
    int32_t id{0};
    Eigen::Vector3d pos{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d cov{Eigen::Matrix3d::Identity() * 1e-6};
  };

  void NotifyModeTransitionUnlockedCopy(OperatingMode old_mode,
                                        OperatingMode new_mode,
                                        const ModeChangeCallback& cb);

  config::SystemConfig config_;

  mutable std::mutex mutex_;
  OperatingMode mode_{OperatingMode::kIdle};

  std::shared_ptr<frontend::LioFrontend> mapping_frontend_;
  std::shared_ptr<backend::PoseGraphBackend> mapping_backend_;
  std::shared_ptr<localization::PureLocalizationEngine> localization_engine_;

  // Buffered external measurements for MAPPING mode keyframe attachment
  std::optional<sensor::GnssData> mapping_pending_gnss_;
  std::vector<sensor::LandmarkObservation> mapping_pending_landmarks_;

  // Pre-registered survey landmarks & fixed ENU origin applied whenever MAPPING starts
  std::vector<KnownLm6Entry> registered_known_6d_;
  std::vector<KnownLm3Entry> registered_known_3d_;
  std::optional<Eigen::Vector3d> fixed_enu_origin_lla_;

  std::optional<SystemStateSnapshot> latest_state_;
  OfflineBackpressureConfig backpressure_config_{};
  StateUpdateCallback state_callback_;
  ModeChangeCallback mode_callback_;
};

}  // namespace omnicarto
