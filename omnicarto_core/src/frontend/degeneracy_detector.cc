#include "omnicarto/frontend/degeneracy_detector.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Eigenvalues>

namespace omnicarto {
namespace frontend {

namespace {

Eigen::Vector3d CanonicalizeUnitDirection(const Eigen::Vector3d& v) noexcept {
  for (int i = 0; i < 3; ++i) {
    if (std::abs(v[i]) > 1e-6) {
      return (v[i] < 0.0) ? (-v) : v;
    }
  }
  return v;
}

}  // namespace

DegeneracyDetector::DegeneracyDetector(const DegeneracyDetectorConfig& config)
    : config_(config) {
  if (!std::isfinite(config_.translation_eigenvalue_threshold) ||
      config_.translation_eigenvalue_threshold <= 0.0) {
    config_.translation_eigenvalue_threshold = 100.0;
  }
  if (!std::isfinite(config_.rotation_eigenvalue_threshold) ||
      config_.rotation_eigenvalue_threshold <= 0.0) {
    config_.rotation_eigenvalue_threshold = 100.0;
  }
  if (!std::isfinite(config_.covariance_inflation_factor) ||
      config_.covariance_inflation_factor < 1.0) {
    config_.covariance_inflation_factor = 100.0;
  }
}

DegeneracyAnalysis DegeneracyDetector::Analyze(
    common::Timestamp timestamp_ns,
    const Eigen::Matrix<double, 6, 6>& H_lidar_pose,
    size_t effective_points) const {
  DegeneracyAnalysis result;
  result.status.timestamp_ns = timestamp_ns;
  result.status.effective_feature_points = effective_points;

  Eigen::Matrix3d H_rr =
      0.5 * (H_lidar_pose.block<3, 3>(0, 0) + H_lidar_pose.block<3, 3>(0, 0).transpose());
  Eigen::Matrix3d H_tt =
      0.5 * (H_lidar_pose.block<3, 3>(3, 3) + H_lidar_pose.block<3, 3>(3, 3).transpose());

  // Normalize Fisher information by mean per-point inverse variance w_bar = tr(H_tt) / N_eff
  // (since ||n_i||^2 == 1 for every point-to-plane constraint, tr(H_tt) == sum_i w_i).
  // This expresses eigenvalues in sensor-noise-invariant effective point counts while keeping
  // all eigenvectors 100% identical.
  const double trace_tt = H_tt.trace();
  if (effective_points > 0 && trace_tt > 1e-12) {
    const double mean_weight = trace_tt / static_cast<double>(effective_points);
    if (mean_weight > 1.0) {
      const double inv_mean_weight = 1.0 / mean_weight;
      H_rr *= inv_mean_weight;
      H_tt *= inv_mean_weight;
    }
  }

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> rot_solver(H_rr);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> trans_solver(H_tt);

  Eigen::Matrix3d P_well_rot = Eigen::Matrix3d::Zero();
  if (rot_solver.info() == Eigen::Success) {
    result.status.rotation_eigenvalues = rot_solver.eigenvalues();
    result.status.min_rotation_eigenvalue = rot_solver.eigenvalues().minCoeff();
    for (int i = 0; i < 3; ++i) {
      const double eig = rot_solver.eigenvalues()[i];
      const Eigen::Vector3d vec = rot_solver.eigenvectors().col(i);
      if (eig < config_.rotation_eigenvalue_threshold) {
        result.status.is_rotation_degenerate = true;
        result.status.degenerate_rotation_directions.push_back(CanonicalizeUnitDirection(vec));
      } else {
        P_well_rot.noalias() += vec * vec.transpose();
      }
    }
  } else {
    result.status.is_rotation_degenerate = true;
  }

  Eigen::Matrix3d P_well_trans = Eigen::Matrix3d::Zero();
  if (trans_solver.info() == Eigen::Success) {
    result.status.translation_eigenvalues = trans_solver.eigenvalues();
    result.status.min_translation_eigenvalue = trans_solver.eigenvalues().minCoeff();
    for (int i = 0; i < 3; ++i) {
      const double eig = trans_solver.eigenvalues()[i];
      const Eigen::Vector3d vec = trans_solver.eigenvectors().col(i);
      if (eig < config_.translation_eigenvalue_threshold) {
        result.status.is_translation_degenerate = true;
        result.status.degenerate_translation_directions.push_back(CanonicalizeUnitDirection(vec));
      } else {
        P_well_trans.noalias() += vec * vec.transpose();
      }
    }
  } else {
    result.status.is_translation_degenerate = true;
  }

  result.rotation_well_projector = P_well_rot;
  result.translation_well_projector = P_well_trans;

  if (result.status.is_translation_degenerate && result.status.is_rotation_degenerate) {
    result.status.state = DegeneracyState::kDegradedBoth;
  } else if (result.status.is_translation_degenerate) {
    result.status.state = DegeneracyState::kDegradedTranslation;
  } else if (result.status.is_rotation_degenerate) {
    result.status.state = DegeneracyState::kDegradedRotation;
  } else {
    result.status.state = DegeneracyState::kHealthy;
  }

  return result;
}

void DegeneracyDetector::ApplySolutionRemapping(const DegeneracyAnalysis& analysis,
                                                Eigen::MatrixXd& H_lidar,
                                                Eigen::VectorXd& g_lidar) const {
  if (!config_.enable_solution_remapping ||
      analysis.status.state == DegeneracyState::kHealthy ||
      H_lidar.rows() < 6 || H_lidar.cols() < 6 || g_lidar.size() < 6) {
    return;
  }

  const Eigen::Index dim = H_lidar.rows();
  const Eigen::Matrix3d& Pr = analysis.rotation_well_projector;
  const Eigen::Matrix3d& Pt = analysis.translation_well_projector;

  if (analysis.status.is_rotation_degenerate) {
    H_lidar.block(0, 0, 3, dim) = Pr * H_lidar.block(0, 0, 3, dim);
    H_lidar.block(0, 0, dim, 3) = H_lidar.block(0, 0, dim, 3) * Pr;
    g_lidar.segment<3>(0) = Pr * g_lidar.segment<3>(0);
  }

  if (analysis.status.is_translation_degenerate) {
    H_lidar.block(3, 0, 3, dim) = Pt * H_lidar.block(3, 0, 3, dim);
    H_lidar.block(0, 3, dim, 3) = H_lidar.block(0, 3, dim, 3) * Pt;
    g_lidar.segment<3>(3) = Pt * g_lidar.segment<3>(3);
  }

  H_lidar = 0.5 * (H_lidar + H_lidar.transpose());
}

Eigen::Matrix<double, 6, 6> DegeneracyDetector::InflatePoseCovariance(
    const Eigen::Matrix<double, 6, 6>& raw_pose_cov,
    const DegeneracyAnalysis& analysis) const {
  Eigen::Matrix<double, 6, 6> cov = 0.5 * (raw_pose_cov + raw_pose_cov.transpose());

  for (const auto& dir : analysis.status.degenerate_rotation_directions) {
    const double dir_var = dir.transpose() * cov.block<3, 3>(0, 0) * dir;
    const double target_var =
        std::max(config_.min_degenerate_variance, dir_var * config_.covariance_inflation_factor);
    const double add_var = std::max(0.0, target_var - dir_var);
    cov.block<3, 3>(0, 0).noalias() += add_var * (dir * dir.transpose());
  }

  for (const auto& dir : analysis.status.degenerate_translation_directions) {
    const double dir_var = dir.transpose() * cov.block<3, 3>(3, 3) * dir;
    const double target_var =
        std::max(config_.min_degenerate_variance, dir_var * config_.covariance_inflation_factor);
    const double add_var = std::max(0.0, target_var - dir_var);
    cov.block<3, 3>(3, 3).noalias() += add_var * (dir * dir.transpose());
  }

  return 0.5 * (cov + cov.transpose());
}

}  // namespace frontend
}  // namespace omnicarto
