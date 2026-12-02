#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/common/types.h"
#include "omnicarto/config/config_types.h"

namespace omnicarto {
namespace frontend {

enum class DegeneracyState : uint8_t {
  kHealthy = 0,
  kDegradedTranslation = 1 << 0,
  kDegradedRotation = 1 << 1,
  kDegradedBoth = kDegradedTranslation | kDegradedRotation,
};

struct alignas(16) FrontendHealthStatus {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  common::Timestamp timestamp_ns{0};
  DegeneracyState state{DegeneracyState::kHealthy};
  bool is_translation_degenerate{false};
  bool is_rotation_degenerate{false};

  bool IsDegenerate() const noexcept {
    return is_translation_degenerate || is_rotation_degenerate ||
           (state != DegeneracyState::kHealthy);
  }

  double min_translation_eigenvalue{0.0};
  double min_rotation_eigenvalue{0.0};
  Eigen::Vector3d translation_eigenvalues{Eigen::Vector3d::Zero()};
  Eigen::Vector3d rotation_eigenvalues{Eigen::Vector3d::Zero()};

  // Unit eigenvectors along degenerate subspaces (world frame for translation, IMU frame for rot).
  std::vector<Eigen::Vector3d> degenerate_translation_directions;
  std::vector<Eigen::Vector3d> degenerate_rotation_directions;

  // 6x6 pose covariance ordered [rot(3), trans(3)] with degenerate directions inflated.
  Eigen::Matrix<double, 6, 6> pose_covariance{Eigen::Matrix<double, 6, 6>::Identity() * 1e-4};
  size_t effective_feature_points{0};
};

struct DegeneracyDetectorConfig {
  double translation_eigenvalue_threshold{100.0};
  double rotation_eigenvalue_threshold{100.0};
  double covariance_inflation_factor{100.0};
  double min_degenerate_variance{0.25};
  bool enable_solution_remapping{true};

  static DegeneracyDetectorConfig FromFrontendConfig(
      const config::FrontendAlgorithmConfig& cfg) {
    DegeneracyDetectorConfig out;
    out.translation_eigenvalue_threshold = cfg.degeneracy_eigenvalue_threshold;
    out.rotation_eigenvalue_threshold = cfg.degeneracy_eigenvalue_threshold;
    return out;
  }
};

struct alignas(16) DegeneracyAnalysis {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  FrontendHealthStatus status{};
  Eigen::Matrix3d rotation_well_projector{Eigen::Matrix3d::Identity()};
  Eigen::Matrix3d translation_well_projector{Eigen::Matrix3d::Identity()};
};

// Geometric degeneracy detector & Zhang-style solution-space remapping projector.
// Extracts rotation (H_rr) and translation (H_tt) blocks from the LiDAR Fisher information
// matrix H_lidar = J^T * R^{-1} * J, performs eigenvalue analysis, blocks spurious LiDAR
// updates along degenerate eigenvectors, and inflates output pose covariance along nullspace.
//
// Thread-safety: Thread-safe (immutable configuration after construction).
class DegeneracyDetector {
 public:
  explicit DegeneracyDetector(const DegeneracyDetectorConfig& config = DegeneracyDetectorConfig{});
  ~DegeneracyDetector() = default;

  DegeneracyAnalysis Analyze(common::Timestamp timestamp_ns,
                             const Eigen::Matrix<double, 6, 6>& H_lidar_pose,
                             size_t effective_points) const;

  // Projects LiDAR normal equation matrix H_lidar (DxD) and gradient g_lidar (Dx1) onto the
  // well-conditioned geometric subspace so degenerate LiDAR nullspace cannot corrupt IMU/Wheel priors.
  void ApplySolutionRemapping(const DegeneracyAnalysis& analysis,
                              Eigen::MatrixXd& H_lidar,
                              Eigen::VectorXd& g_lidar) const;

  // Inflates posterior 6x6 pose covariance along detected degenerate directions for downstream backend.
  Eigen::Matrix<double, 6, 6> InflatePoseCovariance(
      const Eigen::Matrix<double, 6, 6>& raw_pose_cov,
      const DegeneracyAnalysis& analysis) const;

  const DegeneracyDetectorConfig& config() const noexcept { return config_; }

 private:
  DegeneracyDetectorConfig config_;
};

}  // namespace frontend

using frontend::DegeneracyAnalysis;
using frontend::DegeneracyDetector;
using frontend::DegeneracyDetectorConfig;
using frontend::DegeneracyState;
using frontend::FrontendHealthStatus;

}  // namespace omnicarto
