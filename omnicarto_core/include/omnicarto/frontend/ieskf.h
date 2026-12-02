#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"
#include "omnicarto/frontend/continuous_deskewer.h"
#include "omnicarto/frontend/degeneracy_detector.h"
#include "omnicarto/frontend/spatial_map.h"
#include "omnicarto/sensor/extrinsic_tree.h"
#include "omnicarto/sensor/sensor_types.h"

namespace omnicarto {
namespace frontend {

// Nominal state on the composite Lie group manifold:
//   Core 18-DoF tangent ordering:
//     [0..2]   delta_theta (SO(3) right perturbation on R_W_I)
//     [3..5]   delta_p     (R^3 world position p_W_I)
//     [6..8]   delta_v     (R^3 world velocity v_W_I)
//     [9..11]  delta_bg    (R^3 gyroscope bias b_g)
//     [12..14] delta_ba    (R^3 accelerometer bias b_a)
//     [15..17] delta_g     (R^3 world gravity vector g_W)
//   Optional 6*M_est online LiDAR extrinsic tangent blocks:
//     [18 + 6*k .. 18 + 6*k + 2] delta_theta_I_Lm (SO(3) right perturbation on R_I_Lm)
//     [18 + 6*k + 3 .. 18 + 6*k + 5] delta_p_I_Lm (R^3 lever arm p_I_Lm)
struct alignas(16) IeskfState {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  static constexpr int kCoreDim = 18;

  Eigen::Quaterniond R_W_I{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d p_W_I{Eigen::Vector3d::Zero()};
  Eigen::Vector3d v_W_I{Eigen::Vector3d::Zero()};
  Eigen::Vector3d b_g{Eigen::Vector3d::Zero()};
  Eigen::Vector3d b_a{Eigen::Vector3d::Zero()};
  Eigen::Vector3d g_W{0.0, 0.0, -9.81};

  // Ordered map of sensor_id -> T_I_Lm for online-calibrated LiDAR extrinsics (empty if locked).
  std::map<uint16_t, common::Pose3d> lidar_extrinsics;

  int TangentDim() const noexcept {
    return kCoreDim + 6 * static_cast<int>(lidar_extrinsics.size());
  }

  common::Pose3d Pose() const { return common::Pose3d(R_W_I, p_W_I); }

  void SetPose(const common::Pose3d& pose) {
    R_W_I = common::NormalizeQuaternionSafe(pose.rotation);
    p_W_I = pose.translation;
  }

  // Manifold Boxplus: state (+) delta_x
  IeskfState BoxPlus(const Eigen::VectorXd& delta) const;

  // Manifold Boxminus: (*this) (-) other -> tangent vector in R^D
  Eigen::VectorXd BoxMinus(const IeskfState& other) const;
};

struct alignas(16) ImuNoiseModel {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix3d accel_cov{Eigen::Matrix3d::Identity() * 1e-3};
  Eigen::Matrix3d gyro_cov{Eigen::Matrix3d::Identity() * 1e-4};
  Eigen::Matrix3d accel_bias_rw_cov{Eigen::Matrix3d::Identity() * 1e-6};
  Eigen::Matrix3d gyro_bias_rw_cov{Eigen::Matrix3d::Identity() * 1e-7};
  double max_imu_accel_norm_mps2{80.0};  // Spike clamp for legged footstep impacts
  double max_imu_gyro_norm_rps{25.0};

  static ImuNoiseModel FromImuConfig(const config::ImuSensorConfig& cfg) {
    ImuNoiseModel m;
    m.accel_cov = cfg.accel_noise_cov;
    m.gyro_cov = cfg.gyro_noise_cov;
    m.accel_bias_rw_cov = cfg.accel_bias_rw_cov;
    m.gyro_bias_rw_cov = cfg.gyro_bias_rw_cov;
    return m;
  }
};

struct IeskfConfig {
  int max_iterations{5};
  double convergence_eps{1e-4};
  bool estimate_lidar_extrinsics{false};

  // Point-to-plane association & weighting parameters
  size_t num_nearest_neighbors{5};
  double max_neighbor_search_range_m{3.0};
  double planarity_threshold_m{0.10};
  double min_planar_second_eigenvalue{1e-4};
  double max_point_to_plane_residual_m{0.60};
  double plane_model_sigma_m{0.01};

  // Point-level uncertainty weighting vs uniform equal weighting
  bool enable_point_level_weighting{true};
  double uniform_point_sigma_m{0.05};

  // Re-run KNN + plane fit during IESKF inner iterations only when step exceeds threshold
  double reassoc_translation_thresh_m{0.015};
  double reassoc_rotation_thresh_rad{0.01};

  // External wheel/leg velocity & NHC parameters
  double wheel_slip_chi2_threshold{7.815};
  double nhc_lateral_vel_sigma_mps{0.05};
  double nhc_vertical_vel_sigma_mps{0.08};

  size_t parallel_grain_size{512};
  DegeneracyDetectorConfig degeneracy{};
};

enum class VelocityUpdateResult : uint8_t {
  kAccepted = 0,
  kRejectedSlipChi2 = 1,
  kInvalidInput = 2,
};

struct LidarUpdateSummary {
  bool converged{false};
  int iterations_used{0};
  size_t valid_correspondences{0};
  double mean_abs_residual_m{0.0};
  FrontendHealthStatus health{};
};

// Generalized Iterated Error-State Kalman Filter (IESKF) on Lie manifolds.
//
// Features:
//   - Midpoint/discrete IMU forward propagation & covariance transport on SO(3) x R^15 (+ SE(3)^M)
//   - Low-dimensional FAST-LIO2 normal-equation iterative update (D x D LDLT, never N x N inverse)
//   - Point-level heterogeneous LiDAR covariance weighting R_i = n_i^T Sigma_{p_i}^W n_i + sigma_p^2
//   - Integrated Hessian degeneracy detection & Zhang solution-space remapping
//   - Tightly-coupled wheel/leg velocity observation with Mahalanobis chi^2 slip gating & UGV NHC
//
// Thread-safety: Thread-compatible (owned by estimator thread; internally uses TBB/OpenMP
// parallel reductions during UpdateLidar).
class GeneralizedIESKF {
 public:
  explicit GeneralizedIESKF(const IeskfConfig& config = IeskfConfig{},
                            const ImuNoiseModel& imu_noise = ImuNoiseModel{});
  ~GeneralizedIESKF() = default;

  GeneralizedIESKF(const GeneralizedIESKF&) = delete;
  GeneralizedIESKF& operator=(const GeneralizedIESKF&) = delete;

  // Initializes filter state, timestamp, and error-state covariance P.
  void Reset(common::Timestamp timestamp_ns,
             const IeskfState& initial_state,
             const Eigen::MatrixXd& initial_covariance = Eigen::MatrixXd());

  // Enables online extrinsic estimation for the specified LiDAR extrinsics (T_I_Lm).
  void ConfigureOnlineLidarExtrinsics(const std::map<uint16_t, common::Pose3d>& initial_extrinsics,
                                      double rot_prior_std_rad = 0.02,
                                      double trans_prior_std_m = 0.02);

  // Discrete-time IMU forward state & covariance propagation over dt_sec > 0.
  bool PredictImu(common::Timestamp target_timestamp_ns,
                  const Eigen::Vector3d& linear_accel_meas,
                  const Eigen::Vector3d& angular_vel_meas);

  // Midpoint IMU propagation between two consecutive IMU samples (t_prev -> t_curr).
  bool PredictImuMidpoint(const sensor::ImuData& prev_imu, const sensor::ImuData& curr_imu);

  // Iterative scan-to-map point-to-plane Kalman update using `spatial_map`.
  LidarUpdateSummary UpdateLidar(const DeskewedPointCloud& deskewed_cloud,
                                 const SpatialMapInterface& spatial_map);

  // Tightly-coupled external 3D velocity observation in wheel/body frame B:
  //   v_B^{pred} = R_B^I * ((R_W^I)^T * v_W^I + [omega_I - b_g]_x * p_I^B)
  // Equipped with Mahalanobis chi^2 slip rejection gate.
  VelocityUpdateResult UpdateExternalVelocity(const Eigen::Vector3d& measured_vel_in_body,
                                              const Eigen::Matrix3d& vel_covariance,
                                              const common::Pose3d& T_imu_body,
                                              const Eigen::Vector3d& latest_imu_gyro_raw,
                                              double* out_mahalanobis_sq = nullptr);

  // Non-holonomic constraint (NHC) soft zero lateral & vertical velocity update in body frame B.
  bool UpdateNonHolonomicConstraint(const common::Pose3d& T_imu_body,
                                    const Eigen::Vector3d& latest_imu_gyro_raw);

  // Soft Z-axis velocity damping for planar ground vehicles.
  bool UpdateZVelocityDamping(double sigma_vz_mps = 0.10);

  bool initialized() const noexcept { return initialized_; }
  common::Timestamp timestamp_ns() const noexcept { return timestamp_ns_; }
  const IeskfState& state() const noexcept { return state_; }
  const Eigen::MatrixXd& covariance() const noexcept { return P_; }
  const IeskfConfig& config() const noexcept { return config_; }
  uint64_t wheel_slip_rejections() const noexcept { return wheel_slip_rejections_; }

  static Eigen::MatrixXd MakeDefaultInitialCovariance(int dim);

 private:
  // Computes J_kappa such that (x_kappa (+) delta) (-) x_hat approx (x_kappa (-) x_hat) + J_kappa * delta.
  static Eigen::MatrixXd ComputeBoxMinusJacobian(const IeskfState& x_kappa,
                                                 const IeskfState& x_hat);

  IeskfConfig config_;
  ImuNoiseModel imu_noise_;
  DegeneracyDetector degeneracy_detector_;

  bool initialized_{false};
  common::Timestamp timestamp_ns_{0};
  IeskfState state_{};
  Eigen::MatrixXd P_;
  uint64_t wheel_slip_rejections_{0};
};

}  // namespace frontend

using frontend::GeneralizedIESKF;
using frontend::IeskfConfig;
using frontend::IeskfState;
using frontend::ImuNoiseModel;
using frontend::LidarUpdateSummary;
using frontend::VelocityUpdateResult;

}  // namespace omnicarto
