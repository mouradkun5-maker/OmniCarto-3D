#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <thread>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#if OMNICARTO_HAS_GTSAM
#include <gtsam/config.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#endif

#include "omnicarto/common/types.h"

namespace omnicarto {
namespace backend {

using Matrix6d = Eigen::Matrix<double, 6, 6>;

enum class RobustKernelType : uint8_t {
  kNone = 0,
  kHuber = 1,
  kCauchy = 2,
};

struct RobustKernelSpec {
  RobustKernelType type{RobustKernelType::kNone};
  double scale{1.345};

  static RobustKernelSpec None() noexcept { return RobustKernelSpec{RobustKernelType::kNone, 1.0}; }
  static RobustKernelSpec Huber(double k = 1.345) noexcept {
    return RobustKernelSpec{RobustKernelType::kHuber, k};
  }
  static RobustKernelSpec Cauchy(double c = 1.5) noexcept {
    return RobustKernelSpec{RobustKernelType::kCauchy, c};
  }
};

#if OMNICARTO_HAS_GTSAM
// Custom GTSAM 3-DoF Landmark observation factor:
//   r(X, l) = R_W_I^T * (l_W - p_W_I) - p_I_L_meas
//
// GTSAM Pose3 local right-perturbation convention:
//   X.retract([omega(3), v_body(3)]) = X * Exp_SE3([omega, v_body])
//   => dr / d(omega)  = [d_I]_x,  where d_I = R_W_I^T * (l_W - p_W_I)
//   => dr / d(v_body) = -I_3
//   => dr / d(l_W)    = R_W_I^T
class GtsamLandmark3DFactor final
    : public gtsam::NoiseModelFactor2<gtsam::Pose3, gtsam::Point3> {
 public:
  GtsamLandmark3DFactor(gtsam::Key pose_key,
                        gtsam::Key landmark_key,
                        const Eigen::Vector3d& measured_in_imu,
                        const gtsam::SharedNoiseModel& model)
      : gtsam::NoiseModelFactor2<gtsam::Pose3, gtsam::Point3>(model, pose_key, landmark_key),
        measured_in_imu_(measured_in_imu) {}

  gtsam::Vector evaluateError(
      const gtsam::Pose3& pose,
      const gtsam::Point3& lm_pt,
      boost::optional<gtsam::Matrix&> H1 = boost::none,
      boost::optional<gtsam::Matrix&> H2 = boost::none) const override {
    const Eigen::Matrix3d R_W_I = pose.rotation().matrix();
    const Eigen::Matrix3d R_I_W = R_W_I.transpose();
    const Eigen::Vector3d d_in_imu = R_I_W * (lm_pt - pose.translation());
    if (H1) {
      H1->resize(3, 6);
      H1->block<3, 3>(0, 0) = common::Hat(d_in_imu);
      H1->block<3, 3>(0, 3) = -Eigen::Matrix3d::Identity();
    }
    if (H2) {
      *H2 = R_I_W;
    }
    return d_in_imu - measured_in_imu_;
  }

 private:
  Eigen::Vector3d measured_in_imu_;
};

// Custom GTSAM RTK/GNSS lever-arm factor:
//   r(X) = (p_W_I + R_W_I * p_I_G) - p_ENU_meas
//
// GTSAM Pose3 local right-perturbation convention:
//   X.retract([omega(3), v_body(3)]) = X * Exp_SE3([omega, v_body])
//   => d(p_ant^W) / d(omega)  = -R_W_I * [p_I_G]_x
//   => d(p_ant^W) / d(v_body) = R_W_I
class GtsamGnssLeverArmFactor final : public gtsam::NoiseModelFactor1<gtsam::Pose3> {
 public:
  GtsamGnssLeverArmFactor(gtsam::Key pose_key,
                          const Eigen::Vector3d& lever_arm_in_imu,
                          const Eigen::Vector3d& measured_enu,
                          const gtsam::SharedNoiseModel& model)
      : gtsam::NoiseModelFactor1<gtsam::Pose3>(model, pose_key),
        lever_arm_in_imu_(lever_arm_in_imu),
        measured_enu_(measured_enu) {}

  gtsam::Vector evaluateError(
      const gtsam::Pose3& pose,
      boost::optional<gtsam::Matrix&> H = boost::none) const override {
    const Eigen::Matrix3d R_W_I = pose.rotation().matrix();
    const Eigen::Vector3d ant_world = pose.translation() + R_W_I * lever_arm_in_imu_;
    if (H) {
      H->resize(3, 6);
      H->block<3, 3>(0, 0) = -R_W_I * common::Hat(lever_arm_in_imu_);
      H->block<3, 3>(0, 3) = R_W_I;
    }
    return ant_world - measured_enu_;
  }

 private:
  Eigen::Vector3d lever_arm_in_imu_;
  Eigen::Vector3d measured_enu_;
};
#endif  // OMNICARTO_HAS_GTSAM

struct FactorGraphOptimizerConfig {
  int incremental_max_iterations{8};
  int final_batch_max_iterations{35};
  double convergence_step_inf_norm{1e-6};
  double convergence_rel_cost_decrease{1e-7};
  double initial_lm_lambda{1e-4};
  bool start_background_thread{true};
};

struct OptimizationSnapshot {
  uint64_t version{0};
  int last_iterations{0};
  double initial_cost{0.0};
  double final_cost{0.0};
  std::unordered_map<uint64_t, common::Pose3d> keyframe_poses;
  std::unordered_map<int32_t, common::Pose3d> landmarks_6d;
  std::unordered_map<int32_t, Eigen::Vector3d> landmarks_3d;
};

struct alignas(16) ExportedBetweenEdge {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  uint64_t from_kf_id{0};
  uint64_t to_kf_id{0};
  bool is_loop_closure{false};
  common::Pose3d measured_T_from_to{};
  Matrix6d covariance{Matrix6d::Identity()};
  RobustKernelSpec kernel{};
};

// Asynchronous sparse Lie-manifold factor graph optimization engine.
//
// Supports:
//   - Keyframe SE(3) nodes, 6-DoF Landmark SE(3) nodes, and 3-DoF Landmark R^3 nodes
//   - Odometry BetweenFactors (weighted by real degeneracy-aware frontend covariances)
//   - Loop closure BetweenFactors (wrapped in Huber/Cauchy robust kernels)
//   - 6-DoF & 3-DoF Landmark observation factors + Known survey prior factors
//   - Lever-arm-compensated RTK/GNSS factors (GnssLeverArmFactor with Huber/Cauchy robust kernels)
//   - Background worker thread execution + deterministic FlushAndWait() / OptimizeFinalBatch()
//
// Thread-safety: Thread-safe.
class FactorGraphOptimizer {
 public:
  explicit FactorGraphOptimizer(
      const FactorGraphOptimizerConfig& config = FactorGraphOptimizerConfig{});
  ~FactorGraphOptimizer();

  FactorGraphOptimizer(const FactorGraphOptimizer&) = delete;
  FactorGraphOptimizer& operator=(const FactorGraphOptimizer&) = delete;

  void StartAsync();
  void StopAsync();

  // Inserts a keyframe pose variable X_k (if `anchor_gauge` is true, adds a gauge-fixing prior
  // that automatically relaxes if global RTK or surveyed Landmark anchors enter the graph).
  void AddKeyframeNode(uint64_t kf_id,
                       const common::Pose3d& initial_pose,
                       bool is_gauge_anchor = false);

  // Inserts an odometry edge between X_i and X_j using the frontend's real pose covariance
  // (NEVER hardcoded constant covariance; no robust kernel on odometry per design spec).
  void AddOdometryFactor(uint64_t from_kf_id,
                         uint64_t to_kf_id,
                         const common::Pose3d& measured_T_from_to,
                         const Matrix6d& relative_covariance_in_from);

  // Inserts a loop-closure relative pose factor wrapped in a robust kernel (default Cauchy).
  void AddLoopClosureFactor(uint64_t from_kf_id,
                            uint64_t to_kf_id,
                            const common::Pose3d& measured_T_from_to,
                            const Matrix6d& covariance,
                            const RobustKernelSpec& kernel = RobustKernelSpec::Cauchy(1.5));

  // Inserts or updates a 6-DoF Landmark variable L_m (with optional tight survey prior).
  void EnsureLandmark6DNode(int32_t landmark_id,
                            const common::Pose3d& initial_world_pose,
                            const std::optional<Matrix6d>& known_survey_prior_cov = std::nullopt);

  // Inserts a 6-DoF Landmark observation T_imu_landmark from keyframe X_k (wrapped in robust kernel).
  void AddLandmark6DFactor(uint64_t kf_id,
                           int32_t landmark_id,
                           const common::Pose3d& measured_T_imu_landmark,
                           const Matrix6d& covariance,
                           const RobustKernelSpec& kernel = RobustKernelSpec::Huber(1.345));

  // Inserts or updates a 3-DoF Landmark variable l_m in R^3 (with optional tight survey prior).
  void EnsureLandmark3DNode(int32_t landmark_id,
                            const Eigen::Vector3d& initial_world_pos,
                            const std::optional<Eigen::Matrix3d>& known_survey_prior_cov = std::nullopt);

  // Inserts a 3-DoF Landmark observation p_imu_landmark from keyframe X_k (wrapped in robust kernel).
  void AddLandmark3DFactor(uint64_t kf_id,
                           int32_t landmark_id,
                           const Eigen::Vector3d& measured_p_imu_landmark,
                           const Eigen::Matrix3d& covariance,
                           const RobustKernelSpec& kernel = RobustKernelSpec::Huber(1.345));

  // Inserts a lever-arm-compensated RTK/GNSS factor on X_k (wrapped in Cauchy robust kernel).
  void AddGnssLeverArmFactor(uint64_t kf_id,
                             const Eigen::Vector3d& lever_arm_in_imu,
                             const Eigen::Vector3d& measured_enu,
                             const Eigen::Matrix3d& enu_covariance,
                             const RobustKernelSpec& kernel = RobustKernelSpec::Cauchy(1.5));

  // Applies a rigid global coordinate alignment T_new_old (e.g. from GeoAnchorInitializer)
  // to all existing pose and landmark estimates and releases the local gauge anchor.
  void ApplyGlobalCoordinateAlignment(const common::Pose3d& T_global_local);

  // Blocks until all queued graph mutations have been processed by an incremental solve.
  OptimizationSnapshot FlushAndWait();

  // Offline backpressure: returns number of unprocessed graph mutations (`mutation_seq_ - solved_seq_`)
  // and optionally blocks until unprocessed mutations drop to <= `max_pending_mutations`.
  uint64_t PendingMutationCount() const;
  void WaitUntilPendingBelow(uint64_t max_pending_mutations);

  // Runs a full Levenberg-Marquardt batch optimization to tight convergence.
  OptimizationSnapshot OptimizeFinalBatch();

  // Non-blocking lock-light snapshot of the latest optimized graph estimates.
  OptimizationSnapshot GetLatestSnapshot() const;

  std::optional<common::Pose3d> GetKeyframePose(uint64_t kf_id) const;
  size_t FactorCount() const;
  std::vector<ExportedBetweenEdge> ExportKeyframeEdges() const;

  void Clear();

  // Analytic factor residual & Jacobian evaluators (exposed for unit-test finite-diff checks):
  // Tangent perturbation convention: X (+) [dtheta(3), dp(3)] = (R * Exp(dtheta), p + dp).
  static Eigen::Matrix<double, 6, 1> EvaluateBetweenPoseFactor(
      const common::Pose3d& X_i,
      const common::Pose3d& X_j,
      const common::Pose3d& measured_T_ij,
      Matrix6d* J_Xi = nullptr,
      Matrix6d* J_Xj = nullptr);

  static Eigen::Vector3d EvaluateLandmark3DFactor(
      const common::Pose3d& X_k,
      const Eigen::Vector3d& l_m,
      const Eigen::Vector3d& measured_p_imu,
      Eigen::Matrix<double, 3, 6>* J_Xk = nullptr,
      Eigen::Matrix3d* J_lm = nullptr);

  static Eigen::Vector3d EvaluateGnssLeverArmFactor(
      const common::Pose3d& X_k,
      const Eigen::Vector3d& lever_arm_in_imu,
      const Eigen::Vector3d& measured_enu,
      Eigen::Matrix<double, 3, 6>* J_Xk = nullptr);

  // Equivalent evaluators using GTSAM Pose3's coupled body-frame right-retraction convention:
  //   X (+) [omega(3), v_body(3)] = X * ExpSE3([omega, v_body])
  //   (where d(p_ant^W) / d(v_body) = R_W^I, and d(r_lm3d) / d(v_body) = -I_3).
  static Eigen::Vector3d EvaluateLandmark3DFactorBodyPerturb(
      const common::Pose3d& X_k,
      const Eigen::Vector3d& l_m,
      const Eigen::Vector3d& measured_p_imu,
      Eigen::Matrix<double, 3, 6>* J_Xk_body = nullptr,
      Eigen::Matrix3d* J_lm = nullptr);

  static Eigen::Vector3d EvaluateGnssLeverArmFactorBodyPerturb(
      const common::Pose3d& X_k,
      const Eigen::Vector3d& lever_arm_in_imu,
      const Eigen::Vector3d& measured_enu,
      Eigen::Matrix<double, 3, 6>* J_Xk_body = nullptr);

 private:
  enum class PoseNodeDomain : uint8_t {
    kKeyframe = 0,
    kLandmark6D = 1,
  };

  struct PosePriorRecord {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    PoseNodeDomain domain{PoseNodeDomain::kKeyframe};
    int64_t node_id{0};
    common::Pose3d prior_pose{};
    Matrix6d info_matrix{Matrix6d::Identity()};
    bool is_removable_gauge_anchor{false};
    RobustKernelSpec kernel{};
  };

  struct Point3PriorRecord {
    int32_t landmark_id{0};
    Eigen::Vector3d prior_pos{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d info_matrix{Eigen::Matrix3d::Identity()};
  };

  struct BetweenPoseRecord {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    uint64_t from_kf_id{0};
    PoseNodeDomain to_domain{PoseNodeDomain::kKeyframe};
    int64_t to_id{0};
    bool is_loop_closure{false};
    common::Pose3d measured_T{};
    Matrix6d covariance{Matrix6d::Identity()};
    Matrix6d info_matrix{Matrix6d::Identity()};
    RobustKernelSpec kernel{};
  };

  struct Landmark3DRecord {
    uint64_t kf_id{0};
    int32_t landmark_id{0};
    Eigen::Vector3d measured_p_imu{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d info_matrix{Eigen::Matrix3d::Identity()};
    RobustKernelSpec kernel{};
  };

  struct GnssLeverArmRecord {
    uint64_t kf_id{0};
    Eigen::Vector3d lever_arm_in_imu{Eigen::Vector3d::Zero()};
    Eigen::Vector3d measured_enu{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d info_matrix{Eigen::Matrix3d::Identity()};
    RobustKernelSpec kernel{};
  };

  void WorkerLoop();
  void RunLevenbergMarquardtUnlocked(int max_iterations);

  static Matrix6d SafeInvertCovariance6d(const Matrix6d& cov);
  static Eigen::Matrix3d SafeInvertCovariance3d(const Eigen::Matrix3d& cov);
  static void EvalRobustLoss(const RobustKernelSpec& kernel,
                             double sq_mahalanobis,
                             double& out_rho,
                             double& out_weight) noexcept;

  FactorGraphOptimizerConfig config_;

  mutable std::mutex graph_mutex_;
  std::condition_variable cv_work_;
  std::condition_variable cv_done_;
  std::thread worker_thread_;
  bool running_{false};
  uint64_t mutation_seq_{0};
  uint64_t solved_seq_{0};
  bool has_global_reference_factors_{false};

  std::unordered_map<uint64_t, common::Pose3d> keyframe_poses_;
  std::unordered_map<int32_t, common::Pose3d> landmarks_6d_;
  std::unordered_map<int32_t, Eigen::Vector3d> landmarks_3d_;

  std::vector<PosePriorRecord> pose_priors_;
  std::vector<Point3PriorRecord> point3_priors_;
  std::vector<BetweenPoseRecord> between_factors_;
  std::vector<Landmark3DRecord> landmark3d_factors_;
  std::vector<GnssLeverArmRecord> gnss_factors_;

  mutable std::shared_mutex snapshot_mutex_;
  OptimizationSnapshot latest_snapshot_{};
};

}  // namespace backend
}  // namespace omnicarto
