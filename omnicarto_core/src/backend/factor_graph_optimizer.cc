#include "omnicarto/backend/factor_graph_optimizer.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

#include "omnicarto/common/logger.h"

namespace omnicarto {
namespace backend {

namespace {

constexpr double kMinDiagVariance = 1e-10;
constexpr double kGaugeAnchorVariance = 1e-6;

void AppendBlockToTriplets(std::vector<Eigen::Triplet<double>>& triplets,
                           int row_offset,
                           int col_offset,
                           const Eigen::Ref<const Eigen::MatrixXd>& block) {
  for (int r = 0; r < block.rows(); ++r) {
    for (int c = 0; c < block.cols(); ++c) {
      const double v = block(r, c);
      if (v != 0.0) {
        triplets.emplace_back(row_offset + r, col_offset + c, v);
      }
    }
  }
}

}  // namespace

// -----------------------------------------------------------------------------
// Static Analytic Residuals & Lie-Manifold Jacobians
// -----------------------------------------------------------------------------

Eigen::Matrix<double, 6, 1> FactorGraphOptimizer::EvaluateBetweenPoseFactor(
    const common::Pose3d& X_i,
    const common::Pose3d& X_j,
    const common::Pose3d& measured_T_ij,
    Matrix6d* J_Xi,
    Matrix6d* J_Xj) {
  const Eigen::Matrix3d R_i = X_i.RotationMatrix();
  const Eigen::Matrix3d R_i_T = R_i.transpose();
  const Eigen::Matrix3d R_j = X_j.RotationMatrix();
  const Eigen::Quaterniond q_rel_err =
      measured_T_ij.rotation.conjugate() * (X_i.rotation.conjugate() * X_j.rotation);

  const Eigen::Vector3d r_rot = common::LogSO3(q_rel_err);
  const Eigen::Vector3d d_in_i = R_i_T * (X_j.translation - X_i.translation);
  const Eigen::Vector3d r_trans = d_in_i - measured_T_ij.translation;

  Eigen::Matrix<double, 6, 1> residual;
  residual.head<3>() = r_rot;
  residual.tail<3>() = r_trans;

  if (J_Xi != nullptr || J_Xj != nullptr) {
    const Eigen::Matrix3d Jr_inv = common::RightJacobianInvSO3(r_rot);
    if (J_Xi != nullptr) {
      J_Xi->setZero();
      J_Xi->block<3, 3>(0, 0) = -Jr_inv * (R_j.transpose() * R_i);
      J_Xi->block<3, 3>(3, 0) = common::Hat(d_in_i);
      J_Xi->block<3, 3>(3, 3) = -R_i_T;
    }
    if (J_Xj != nullptr) {
      J_Xj->setZero();
      J_Xj->block<3, 3>(0, 0) = Jr_inv;
      J_Xj->block<3, 3>(3, 3) = R_i_T;
    }
  }

  return residual;
}

Eigen::Vector3d FactorGraphOptimizer::EvaluateLandmark3DFactor(
    const common::Pose3d& X_k,
    const Eigen::Vector3d& l_m,
    const Eigen::Vector3d& measured_p_imu,
    Eigen::Matrix<double, 3, 6>* J_Xk,
    Eigen::Matrix3d* J_lm) {
  const Eigen::Matrix3d R_k_T = X_k.RotationMatrix().transpose();
  const Eigen::Vector3d d_in_k = R_k_T * (l_m - X_k.translation);
  const Eigen::Vector3d residual = d_in_k - measured_p_imu;

  if (J_Xk != nullptr) {
    J_Xk->block<3, 3>(0, 0) = common::Hat(d_in_k);
    J_Xk->block<3, 3>(0, 3) = -R_k_T;
  }
  if (J_lm != nullptr) {
    *J_lm = R_k_T;
  }

  return residual;
}

Eigen::Vector3d FactorGraphOptimizer::EvaluateGnssLeverArmFactor(
    const common::Pose3d& X_k,
    const Eigen::Vector3d& lever_arm_in_imu,
    const Eigen::Vector3d& measured_enu,
    Eigen::Matrix<double, 3, 6>* J_Xk) {
  const Eigen::Matrix3d R_k = X_k.RotationMatrix();
  const Eigen::Vector3d pred_enu = X_k.translation + R_k * lever_arm_in_imu;

  if (J_Xk != nullptr) {
    J_Xk->block<3, 3>(0, 0) = -R_k * common::Hat(lever_arm_in_imu);
    J_Xk->block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();
  }

  return pred_enu - measured_enu;
}

Eigen::Vector3d FactorGraphOptimizer::EvaluateLandmark3DFactorBodyPerturb(
    const common::Pose3d& X_k,
    const Eigen::Vector3d& l_m,
    const Eigen::Vector3d& measured_p_imu,
    Eigen::Matrix<double, 3, 6>* J_Xk_body,
    Eigen::Matrix3d* J_lm) {
  const Eigen::Matrix3d R_k_T = X_k.RotationMatrix().transpose();
  const Eigen::Vector3d d_in_k = R_k_T * (l_m - X_k.translation);
  if (J_Xk_body != nullptr) {
    J_Xk_body->block<3, 3>(0, 0) = common::Hat(d_in_k);
    J_Xk_body->block<3, 3>(0, 3) = -Eigen::Matrix3d::Identity();
  }
  if (J_lm != nullptr) {
    *J_lm = R_k_T;
  }
  return d_in_k - measured_p_imu;
}

Eigen::Vector3d FactorGraphOptimizer::EvaluateGnssLeverArmFactorBodyPerturb(
    const common::Pose3d& X_k,
    const Eigen::Vector3d& lever_arm_in_imu,
    const Eigen::Vector3d& measured_enu,
    Eigen::Matrix<double, 3, 6>* J_Xk_body) {
  const Eigen::Matrix3d R_k = X_k.RotationMatrix();
  const Eigen::Vector3d pred_enu = X_k.translation + R_k * lever_arm_in_imu;
  if (J_Xk_body != nullptr) {
    J_Xk_body->block<3, 3>(0, 0) = -R_k * common::Hat(lever_arm_in_imu);
    J_Xk_body->block<3, 3>(0, 3) = R_k;
  }
  return pred_enu - measured_enu;
}

// -----------------------------------------------------------------------------
// Safe Covariance Inversion & Robust Kernels
// -----------------------------------------------------------------------------

Matrix6d FactorGraphOptimizer::SafeInvertCovariance6d(const Matrix6d& cov) {
  Matrix6d sym = 0.5 * (cov + cov.transpose());
  for (int i = 0; i < 6; ++i) {
    if (!std::isfinite(sym(i, i)) || sym(i, i) < kMinDiagVariance) {
      sym(i, i) = kMinDiagVariance;
    }
  }
  Eigen::LDLT<Matrix6d> ldlt(sym);
  if (ldlt.info() != Eigen::Success || (ldlt.vectorD().array() <= 0.0).any()) {
    sym += Matrix6d::Identity() * 1e-6;
    ldlt.compute(sym);
  }
  const Matrix6d inv = ldlt.solve(Matrix6d::Identity());
  return 0.5 * (inv + inv.transpose());
}

Eigen::Matrix3d FactorGraphOptimizer::SafeInvertCovariance3d(const Eigen::Matrix3d& cov) {
  Eigen::Matrix3d sym = 0.5 * (cov + cov.transpose());
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(sym(i, i)) || sym(i, i) < kMinDiagVariance) {
      sym(i, i) = kMinDiagVariance;
    }
  }
  Eigen::LDLT<Eigen::Matrix3d> ldlt(sym);
  if (ldlt.info() != Eigen::Success || (ldlt.vectorD().array() <= 0.0).any()) {
    sym += Eigen::Matrix3d::Identity() * 1e-6;
    ldlt.compute(sym);
  }
  const Eigen::Matrix3d inv = ldlt.solve(Eigen::Matrix3d::Identity());
  return 0.5 * (inv + inv.transpose());
}

void FactorGraphOptimizer::EvalRobustLoss(const RobustKernelSpec& kernel,
                                          double sq_mahalanobis,
                                          double& out_rho,
                                          double& out_weight) noexcept {
  const double s = std::max(0.0, sq_mahalanobis);
  const double c = std::max(1e-4, kernel.scale);

  switch (kernel.type) {
    case RobustKernelType::kNone:
      out_rho = s;
      out_weight = 1.0;
      return;
    case RobustKernelType::kHuber: {
      const double u = std::sqrt(s);
      if (u <= c) {
        out_rho = s;
        out_weight = 1.0;
      } else {
        out_rho = 2.0 * c * u - c * c;
        out_weight = c / u;  // Safe: u > c >= 1e-4 > 0
      }
      return;
    }
    case RobustKernelType::kCauchy: {
      const double c2 = c * c;
      const double ratio = s / c2;
      out_rho = c2 * std::log1p(ratio);
      out_weight = 1.0 / (1.0 + ratio);
      return;
    }
  }
  out_rho = s;
  out_weight = 1.0;
}

// -----------------------------------------------------------------------------
// Lifecycle & Threading
// -----------------------------------------------------------------------------

FactorGraphOptimizer::FactorGraphOptimizer(const FactorGraphOptimizerConfig& config)
    : config_(config) {
  if (config_.start_background_thread) {
    StartAsync();
  }
}

FactorGraphOptimizer::~FactorGraphOptimizer() {
  StopAsync();
}

void FactorGraphOptimizer::StartAsync() {
  std::lock_guard<std::mutex> lock(graph_mutex_);
  if (running_) {
    return;
  }
  running_ = true;
  worker_thread_ = std::thread(&FactorGraphOptimizer::WorkerLoop, this);
}

void FactorGraphOptimizer::StopAsync() {
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    if (!running_) {
      return;
    }
    running_ = false;
  }
  cv_work_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

void FactorGraphOptimizer::WorkerLoop() {
  std::unique_lock<std::mutex> lock(graph_mutex_);
  while (true) {
    cv_work_.wait(lock, [&]() { return !running_ || (mutation_seq_ > solved_seq_); });
    if (!running_ && mutation_seq_ == solved_seq_) {
      break;
    }
    const uint64_t target_seq = mutation_seq_;
    RunLevenbergMarquardtUnlocked(config_.incremental_max_iterations);
    solved_seq_ = std::max(solved_seq_, target_seq);
    cv_done_.notify_all();
  }
}

// -----------------------------------------------------------------------------
// Factor & Variable Insertion APIs
// -----------------------------------------------------------------------------

void FactorGraphOptimizer::AddKeyframeNode(uint64_t kf_id,
                                           const common::Pose3d& initial_pose,
                                           bool is_gauge_anchor) {
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    if (keyframe_poses_.find(kf_id) == keyframe_poses_.end()) {
      keyframe_poses_.emplace(kf_id, initial_pose);
    }
    if (is_gauge_anchor) {
      PosePriorRecord prior;
      prior.domain = PoseNodeDomain::kKeyframe;
      prior.node_id = static_cast<int64_t>(kf_id);
      prior.prior_pose = initial_pose;
      prior.info_matrix = Matrix6d::Identity() * (1.0 / kGaugeAnchorVariance);
      prior.is_removable_gauge_anchor = true;
      prior.kernel = RobustKernelSpec::None();
      pose_priors_.push_back(prior);
    }
    // Keep snapshot immediately populated even before async worker tick
    {
      std::unique_lock<std::shared_mutex> slock(snapshot_mutex_);
      latest_snapshot_.keyframe_poses[kf_id] = keyframe_poses_[kf_id];
    }
    ++mutation_seq_;
  }
  cv_work_.notify_one();
}

void FactorGraphOptimizer::AddOdometryFactor(
    uint64_t from_kf_id,
    uint64_t to_kf_id,
    const common::Pose3d& measured_T_from_to,
    const Matrix6d& relative_covariance_in_from) {
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    BetweenPoseRecord rec;
    rec.from_kf_id = from_kf_id;
    rec.to_domain = PoseNodeDomain::kKeyframe;
    rec.to_id = static_cast<int64_t>(to_kf_id);
    rec.is_loop_closure = false;
    rec.measured_T = measured_T_from_to;
    rec.covariance = relative_covariance_in_from;
    rec.info_matrix = SafeInvertCovariance6d(relative_covariance_in_from);
    rec.kernel = RobustKernelSpec::None();
    between_factors_.push_back(rec);
    ++mutation_seq_;
  }
  cv_work_.notify_one();
}

void FactorGraphOptimizer::AddLoopClosureFactor(uint64_t from_kf_id,
                                                uint64_t to_kf_id,
                                                const common::Pose3d& measured_T_from_to,
                                                const Matrix6d& covariance,
                                                const RobustKernelSpec& kernel) {
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    BetweenPoseRecord rec;
    rec.from_kf_id = from_kf_id;
    rec.to_domain = PoseNodeDomain::kKeyframe;
    rec.to_id = static_cast<int64_t>(to_kf_id);
    rec.is_loop_closure = true;
    rec.measured_T = measured_T_from_to;
    rec.covariance = covariance;
    rec.info_matrix = SafeInvertCovariance6d(covariance);
    rec.kernel = kernel;
    between_factors_.push_back(rec);
    ++mutation_seq_;
  }
  cv_work_.notify_one();
}

void FactorGraphOptimizer::EnsureLandmark6DNode(
    int32_t landmark_id,
    const common::Pose3d& initial_world_pose,
    const std::optional<Matrix6d>& known_survey_prior_cov) {
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    if (landmarks_6d_.find(landmark_id) == landmarks_6d_.end()) {
      landmarks_6d_.emplace(landmark_id, initial_world_pose);
    } else if (known_survey_prior_cov.has_value()) {
      landmarks_6d_[landmark_id] = initial_world_pose;
    }

    if (known_survey_prior_cov.has_value()) {
      const bool already_anchored = std::any_of(
          pose_priors_.begin(), pose_priors_.end(), [&](const PosePriorRecord& p) {
            return p.domain == PoseNodeDomain::kLandmark6D && p.node_id == landmark_id;
          });
      if (!already_anchored) {
        PosePriorRecord prior;
        prior.domain = PoseNodeDomain::kLandmark6D;
        prior.node_id = landmark_id;
        prior.prior_pose = initial_world_pose;
        prior.info_matrix = SafeInvertCovariance6d(*known_survey_prior_cov);
        prior.is_removable_gauge_anchor = false;
        prior.kernel = RobustKernelSpec::None();
        pose_priors_.push_back(prior);
        has_global_reference_factors_ = true;
      }
    }
    ++mutation_seq_;
  }
  cv_work_.notify_one();
}

void FactorGraphOptimizer::AddLandmark6DFactor(uint64_t kf_id,
                                               int32_t landmark_id,
                                               const common::Pose3d& measured_T_imu_landmark,
                                               const Matrix6d& covariance,
                                               const RobustKernelSpec& kernel) {
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    BetweenPoseRecord rec;
    rec.from_kf_id = kf_id;
    rec.to_domain = PoseNodeDomain::kLandmark6D;
    rec.to_id = landmark_id;
    rec.measured_T = measured_T_imu_landmark;
    rec.info_matrix = SafeInvertCovariance6d(covariance);
    rec.kernel = kernel;
    between_factors_.push_back(rec);
    ++mutation_seq_;
  }
  cv_work_.notify_one();
}

void FactorGraphOptimizer::EnsureLandmark3DNode(
    int32_t landmark_id,
    const Eigen::Vector3d& initial_world_pos,
    const std::optional<Eigen::Matrix3d>& known_survey_prior_cov) {
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    if (landmarks_3d_.find(landmark_id) == landmarks_3d_.end()) {
      landmarks_3d_.emplace(landmark_id, initial_world_pos);
    } else if (known_survey_prior_cov.has_value()) {
      landmarks_3d_[landmark_id] = initial_world_pos;
    }

    if (known_survey_prior_cov.has_value()) {
      const bool already_anchored = std::any_of(
          point3_priors_.begin(), point3_priors_.end(),
          [&](const Point3PriorRecord& p) { return p.landmark_id == landmark_id; });
      if (!already_anchored) {
        Point3PriorRecord prior;
        prior.landmark_id = landmark_id;
        prior.prior_pos = initial_world_pos;
        prior.info_matrix = SafeInvertCovariance3d(*known_survey_prior_cov);
        point3_priors_.push_back(prior);
        has_global_reference_factors_ = true;
      }
    }
    ++mutation_seq_;
  }
  cv_work_.notify_one();
}

void FactorGraphOptimizer::AddLandmark3DFactor(uint64_t kf_id,
                                               int32_t landmark_id,
                                               const Eigen::Vector3d& measured_p_imu_landmark,
                                               const Eigen::Matrix3d& covariance,
                                               const RobustKernelSpec& kernel) {
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    Landmark3DRecord rec;
    rec.kf_id = kf_id;
    rec.landmark_id = landmark_id;
    rec.measured_p_imu = measured_p_imu_landmark;
    rec.info_matrix = SafeInvertCovariance3d(covariance);
    rec.kernel = kernel;
    landmark3d_factors_.push_back(rec);
    ++mutation_seq_;
  }
  cv_work_.notify_one();
}

void FactorGraphOptimizer::AddGnssLeverArmFactor(uint64_t kf_id,
                                                 const Eigen::Vector3d& lever_arm_in_imu,
                                                 const Eigen::Vector3d& measured_enu,
                                                 const Eigen::Matrix3d& enu_covariance,
                                                 const RobustKernelSpec& kernel) {
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    GnssLeverArmRecord rec;
    rec.kf_id = kf_id;
    rec.lever_arm_in_imu = lever_arm_in_imu;
    rec.measured_enu = measured_enu;
    rec.info_matrix = SafeInvertCovariance3d(enu_covariance);
    rec.kernel = kernel;
    gnss_factors_.push_back(rec);
    has_global_reference_factors_ = true;
    ++mutation_seq_;
  }
  cv_work_.notify_one();
}

void FactorGraphOptimizer::ApplyGlobalCoordinateAlignment(const common::Pose3d& T_global_local) {
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    for (auto& [kf_id, pose] : keyframe_poses_) {
      (void)kf_id;
      pose = T_global_local * pose;
    }
    for (auto& [lm_id, pose] : landmarks_6d_) {
      // Only transform unknown (un-surveyed) landmarks; surveyed priors are already in global frame
      const bool is_surveyed = std::any_of(
          pose_priors_.begin(), pose_priors_.end(), [&](const PosePriorRecord& p) {
            return p.domain == PoseNodeDomain::kLandmark6D && p.node_id == lm_id;
          });
      if (!is_surveyed) {
        pose = T_global_local * pose;
      }
    }
    for (auto& [lm_id, pos] : landmarks_3d_) {
      const bool is_surveyed = std::any_of(
          point3_priors_.begin(), point3_priors_.end(),
          [&](const Point3PriorRecord& p) { return p.landmark_id == lm_id; });
      if (!is_surveyed) {
        pos = T_global_local * pos;
      }
    }
    for (auto& prior : pose_priors_) {
      if (prior.is_removable_gauge_anchor) {
        prior.prior_pose = T_global_local * prior.prior_pose;
      }
    }
    has_global_reference_factors_ = true;
    {
      std::unique_lock<std::shared_mutex> slock(snapshot_mutex_);
      latest_snapshot_.keyframe_poses = keyframe_poses_;
      latest_snapshot_.landmarks_6d = landmarks_6d_;
      latest_snapshot_.landmarks_3d = landmarks_3d_;
    }
    ++mutation_seq_;
  }
  cv_work_.notify_one();
}

OptimizationSnapshot FactorGraphOptimizer::FlushAndWait() {
  std::unique_lock<std::mutex> lock(graph_mutex_);
  if (running_) {
    const uint64_t target = mutation_seq_;
    cv_work_.notify_one();
    cv_done_.wait(lock, [&]() { return solved_seq_ >= target || !running_; });
  } else if (mutation_seq_ > solved_seq_) {
    RunLevenbergMarquardtUnlocked(config_.incremental_max_iterations);
    solved_seq_ = mutation_seq_;
  }
  lock.unlock();
  return GetLatestSnapshot();
}

uint64_t FactorGraphOptimizer::PendingMutationCount() const {
  std::lock_guard<std::mutex> lock(graph_mutex_);
  return (mutation_seq_ > solved_seq_) ? (mutation_seq_ - solved_seq_) : 0ULL;
}

void FactorGraphOptimizer::WaitUntilPendingBelow(uint64_t max_pending_mutations) {
  std::unique_lock<std::mutex> lock(graph_mutex_);
  if (running_) {
    if (mutation_seq_ > solved_seq_ + max_pending_mutations) {
      cv_work_.notify_one();
      cv_done_.wait(lock, [&]() {
        return !running_ || (mutation_seq_ <= solved_seq_ + max_pending_mutations);
      });
    }
  } else if (mutation_seq_ > solved_seq_ + max_pending_mutations) {
    RunLevenbergMarquardtUnlocked(config_.incremental_max_iterations);
    solved_seq_ = mutation_seq_;
  }
}

OptimizationSnapshot FactorGraphOptimizer::OptimizeFinalBatch() {
  {
    std::unique_lock<std::mutex> lock(graph_mutex_);
    if (running_) {
      const uint64_t target = mutation_seq_;
      cv_done_.wait(lock, [&]() { return solved_seq_ >= target || !running_; });
    }
    RunLevenbergMarquardtUnlocked(config_.final_batch_max_iterations);
    solved_seq_ = mutation_seq_;
  }
  return GetLatestSnapshot();
}

OptimizationSnapshot FactorGraphOptimizer::GetLatestSnapshot() const {
  std::shared_lock<std::shared_mutex> lock(snapshot_mutex_);
  return latest_snapshot_;
}

std::optional<common::Pose3d> FactorGraphOptimizer::GetKeyframePose(uint64_t kf_id) const {
  std::shared_lock<std::shared_mutex> lock(snapshot_mutex_);
  const auto it = latest_snapshot_.keyframe_poses.find(kf_id);
  if (it == latest_snapshot_.keyframe_poses.end()) {
    return std::nullopt;
  }
  return it->second;
}

size_t FactorGraphOptimizer::FactorCount() const {
  std::lock_guard<std::mutex> lock(graph_mutex_);
  return pose_priors_.size() + point3_priors_.size() + between_factors_.size() +
         landmark3d_factors_.size() + gnss_factors_.size();
}

void FactorGraphOptimizer::Clear() {
  std::lock_guard<std::mutex> lock(graph_mutex_);
  keyframe_poses_.clear();
  landmarks_6d_.clear();
  landmarks_3d_.clear();
  pose_priors_.clear();
  point3_priors_.clear();
  between_factors_.clear();
  landmark3d_factors_.clear();
  gnss_factors_.clear();
  has_global_reference_factors_ = false;
  ++mutation_seq_;
  solved_seq_ = mutation_seq_;

  std::unique_lock<std::shared_mutex> slock(snapshot_mutex_);
  latest_snapshot_ = OptimizationSnapshot{};
}

// -----------------------------------------------------------------------------
// Sparse Manifold Levenberg-Marquardt Solver (SimplicialLDLT)
// -----------------------------------------------------------------------------

void FactorGraphOptimizer::RunLevenbergMarquardtUnlocked(int max_iterations) {
  if (keyframe_poses_.empty()) {
    return;
  }

  // Assign contiguous column offsets to all active optimization variables
  std::map<uint64_t, int> kf_col;
  std::map<int32_t, int> lm6_col;
  std::map<int32_t, int> lm3_col;

  int total_dim = 0;
  for (const auto& [id, p] : keyframe_poses_) {
    (void)p;
    kf_col[id] = total_dim;
    total_dim += 6;
  }
  for (const auto& [id, p] : landmarks_6d_) {
    (void)p;
    lm6_col[id] = total_dim;
    total_dim += 6;
  }
  for (const auto& [id, p] : landmarks_3d_) {
    (void)p;
    lm3_col[id] = total_dim;
    total_dim += 3;
  }

  // Check whether active global reference observations actually connect to keyframes:
  // Once >= 1 observed 6-DoF surveyed landmark or >= 3 global 3D anchors (RTK + 3D surveyed
  // landmarks) constrain the graph, soften the initial X_0 gauge anchor so X_0 aligns freely.
  size_t active_global_6d_obs = 0;
  size_t active_global_3d_obs = gnss_factors_.size();
  for (const auto& bf : between_factors_) {
    if (bf.to_domain == PoseNodeDomain::kLandmark6D) {
      const bool has_prior = std::any_of(
          pose_priors_.begin(), pose_priors_.end(), [&](const PosePriorRecord& p) {
            return p.domain == PoseNodeDomain::kLandmark6D && p.node_id == bf.to_id;
          });
      if (has_prior) {
        ++active_global_6d_obs;
      }
    }
  }
  for (const auto& lf : landmark3d_factors_) {
    const bool has_prior = std::any_of(
        point3_priors_.begin(), point3_priors_.end(),
        [&](const Point3PriorRecord& p) { return p.landmark_id == lf.landmark_id; });
    if (has_prior) {
      ++active_global_3d_obs;
    }
  }
  const bool global_gauge_constrained =
      (active_global_6d_obs >= 1) || (active_global_3d_obs >= 3);

  auto compute_cost_and_linearize =
      [&](const std::unordered_map<uint64_t, common::Pose3d>& kfs,
          const std::unordered_map<int32_t, common::Pose3d>& lm6s,
          const std::unordered_map<int32_t, Eigen::Vector3d>& lm3s,
          std::vector<Eigen::Triplet<double>>* triplets,
          Eigen::VectorXd* grad_rhs) -> double {
    double total_cost = 0.0;
    if (triplets != nullptr) {
      triplets->clear();
    }
    if (grad_rhs != nullptr) {
      grad_rhs->setZero(total_dim);
    }

    // 1. Pose priors (gauge anchors + 6D surveyed landmark priors)
    for (const auto& prior : pose_priors_) {
      Matrix6d effective_info = prior.info_matrix;
      if (prior.is_removable_gauge_anchor && global_gauge_constrained) {
        effective_info = Matrix6d::Identity() * 1e-6;
        if (active_global_6d_obs == 0) {
          // 3D point anchors (RTK / 3-DoF poles) along an initially straight trajectory leave roll
          // around the travel axis unobservable until the robot turns; retain a soft gravity-level
          // roll/pitch prior on X_0 while leaving yaw and (x, y, z) completely free!
          effective_info(0, 0) = 100.0;
          effective_info(1, 1) = 100.0;
        }
      }

      const common::Pose3d* pose_ptr = nullptr;
      int col = -1;
      if (prior.domain == PoseNodeDomain::kKeyframe) {
        const uint64_t kid = static_cast<uint64_t>(prior.node_id);
        auto it = kfs.find(kid);
        auto cit = kf_col.find(kid);
        if (it != kfs.end() && cit != kf_col.end()) {
          pose_ptr = &it->second;
          col = cit->second;
        }
      } else {
        const int32_t lid = static_cast<int32_t>(prior.node_id);
        auto it = lm6s.find(lid);
        auto cit = lm6_col.find(lid);
        if (it != lm6s.end() && cit != lm6_col.end()) {
          pose_ptr = &it->second;
          col = cit->second;
        }
      }
      if (pose_ptr == nullptr || col < 0) {
        continue;
      }

      const Eigen::Vector3d r_rot =
          common::LogSO3(prior.prior_pose.rotation.conjugate() * pose_ptr->rotation);
      const Eigen::Vector3d r_trans = pose_ptr->translation - prior.prior_pose.translation;
      Eigen::Matrix<double, 6, 1> res;
      res.head<3>() = r_rot;
      res.tail<3>() = r_trans;

      const double sq_m = res.dot(effective_info * res);
      double rho = 0.0;
      double w = 1.0;
      EvalRobustLoss(prior.kernel, sq_m, rho, w);
      total_cost += 0.5 * rho;

      if (triplets != nullptr && grad_rhs != nullptr) {
        Matrix6d J = Matrix6d::Identity();
        J.block<3, 3>(0, 0) = common::RightJacobianInvSO3(r_rot);
        const Matrix6d w_JT_Omega = w * (J.transpose() * effective_info);
        AppendBlockToTriplets(*triplets, col, col, w_JT_Omega * J);
        grad_rhs->segment<6>(col).noalias() -= w_JT_Omega * res;
      }
    }

    // 2. 3D Point priors (surveyed 3-DoF landmarks)
    for (const auto& prior : point3_priors_) {
      auto it = lm3s.find(prior.landmark_id);
      auto cit = lm3_col.find(prior.landmark_id);
      if (it == lm3s.end() || cit == lm3_col.end()) {
        continue;
      }
      const Eigen::Vector3d res = it->second - prior.prior_pos;
      total_cost += 0.5 * res.dot(prior.info_matrix * res);
      if (triplets != nullptr && grad_rhs != nullptr) {
        AppendBlockToTriplets(*triplets, cit->second, cit->second, prior.info_matrix);
        grad_rhs->segment<3>(cit->second).noalias() -= prior.info_matrix * res;
      }
    }

    // 3. Relative Pose Factors (Odometry, Loop Closure, 6-DoF Landmark observations)
    for (const auto& bf : between_factors_) {
      auto it_i = kfs.find(bf.from_kf_id);
      auto cit_i = kf_col.find(bf.from_kf_id);
      if (it_i == kfs.end() || cit_i == kf_col.end()) {
        continue;
      }

      const common::Pose3d* pose_j = nullptr;
      int col_j = -1;
      if (bf.to_domain == PoseNodeDomain::kKeyframe) {
        const uint64_t jid = static_cast<uint64_t>(bf.to_id);
        auto it_j = kfs.find(jid);
        auto cit_j = kf_col.find(jid);
        if (it_j != kfs.end() && cit_j != kf_col.end()) {
          pose_j = &it_j->second;
          col_j = cit_j->second;
        }
      } else {
        const int32_t lid = static_cast<int32_t>(bf.to_id);
        auto it_j = lm6s.find(lid);
        auto cit_j = lm6_col.find(lid);
        if (it_j != lm6s.end() && cit_j != lm6_col.end()) {
          pose_j = &it_j->second;
          col_j = cit_j->second;
        }
      }
      if (pose_j == nullptr || col_j < 0) {
        continue;
      }

      Matrix6d J_i;
      Matrix6d J_j;
      const bool need_jac = (triplets != nullptr && grad_rhs != nullptr);
      const auto res = EvaluateBetweenPoseFactor(it_i->second, *pose_j, bf.measured_T,
                                                 need_jac ? &J_i : nullptr,
                                                 need_jac ? &J_j : nullptr);
      const double sq_m = res.dot(bf.info_matrix * res);
      double rho = 0.0;
      double w = 1.0;
      EvalRobustLoss(bf.kernel, sq_m, rho, w);
      total_cost += 0.5 * rho;

      if (need_jac) {
        const int col_i = cit_i->second;
        const Matrix6d w_Omega = w * bf.info_matrix;
        const Matrix6d JiT_W = J_i.transpose() * w_Omega;
        const Matrix6d JjT_W = J_j.transpose() * w_Omega;
        AppendBlockToTriplets(*triplets, col_i, col_i, JiT_W * J_i);
        AppendBlockToTriplets(*triplets, col_i, col_j, JiT_W * J_j);
        AppendBlockToTriplets(*triplets, col_j, col_i, JjT_W * J_i);
        AppendBlockToTriplets(*triplets, col_j, col_j, JjT_W * J_j);
        grad_rhs->segment<6>(col_i).noalias() -= JiT_W * res;
        grad_rhs->segment<6>(col_j).noalias() -= JjT_W * res;
      }
    }

    // 4. 3-DoF Landmark Observations
    for (const auto& lf : landmark3d_factors_) {
      auto it_k = kfs.find(lf.kf_id);
      auto cit_k = kf_col.find(lf.kf_id);
      auto it_l = lm3s.find(lf.landmark_id);
      auto cit_l = lm3_col.find(lf.landmark_id);
      if (it_k == kfs.end() || cit_k == kf_col.end() ||
          it_l == lm3s.end() || cit_l == lm3_col.end()) {
        continue;
      }

      Eigen::Matrix<double, 3, 6> J_x;
      Eigen::Matrix3d J_l;
      const bool need_jac = (triplets != nullptr && grad_rhs != nullptr);
      const Eigen::Vector3d res = EvaluateLandmark3DFactor(
          it_k->second, it_l->second, lf.measured_p_imu,
          need_jac ? &J_x : nullptr, need_jac ? &J_l : nullptr);

      const double sq_m = res.dot(lf.info_matrix * res);
      double rho = 0.0;
      double w = 1.0;
      EvalRobustLoss(lf.kernel, sq_m, rho, w);
      total_cost += 0.5 * rho;

      if (need_jac) {
        const int col_x = cit_k->second;
        const int col_l = cit_l->second;
        const Eigen::Matrix3d w_Omega = w * lf.info_matrix;
        const Eigen::Matrix<double, 6, 3> JxT_W = J_x.transpose() * w_Omega;
        const Eigen::Matrix3d JlT_W = J_l.transpose() * w_Omega;
        AppendBlockToTriplets(*triplets, col_x, col_x, JxT_W * J_x);
        AppendBlockToTriplets(*triplets, col_x, col_l, JxT_W * J_l);
        AppendBlockToTriplets(*triplets, col_l, col_x, JlT_W * J_x);
        AppendBlockToTriplets(*triplets, col_l, col_l, JlT_W * J_l);
        grad_rhs->segment<6>(col_x).noalias() -= JxT_W * res;
        grad_rhs->segment<3>(col_l).noalias() -= JlT_W * res;
      }
    }

    // 5. RTK / GNSS Lever-Arm Factors
    for (const auto& gf : gnss_factors_) {
      auto it_k = kfs.find(gf.kf_id);
      auto cit_k = kf_col.find(gf.kf_id);
      if (it_k == kfs.end() || cit_k == kf_col.end()) {
        continue;
      }

      Eigen::Matrix<double, 3, 6> J_x;
      const bool need_jac = (triplets != nullptr && grad_rhs != nullptr);
      const Eigen::Vector3d res = EvaluateGnssLeverArmFactor(
          it_k->second, gf.lever_arm_in_imu, gf.measured_enu,
          need_jac ? &J_x : nullptr);

      const double sq_m = res.dot(gf.info_matrix * res);
      double rho = 0.0;
      double w = 1.0;
      EvalRobustLoss(gf.kernel, sq_m, rho, w);
      total_cost += 0.5 * rho;

      if (need_jac) {
        const int col_x = cit_k->second;
        const Eigen::Matrix<double, 6, 3> JxT_W = J_x.transpose() * (w * gf.info_matrix);
        AppendBlockToTriplets(*triplets, col_x, col_x, JxT_W * J_x);
        grad_rhs->segment<6>(col_x).noalias() -= JxT_W * res;
      }
    }

    return total_cost;
  };

  std::vector<Eigen::Triplet<double>> triplets;
  triplets.reserve((between_factors_.size() * 4 + landmark3d_factors_.size() * 4 +
                    gnss_factors_.size() + pose_priors_.size()) * 36 +
                   static_cast<size_t>(total_dim));
  Eigen::VectorXd grad_rhs(total_dim);

  double current_cost = compute_cost_and_linearize(
      keyframe_poses_, landmarks_6d_, landmarks_3d_, &triplets, &grad_rhs);
  const double initial_cost = current_cost;
  double lambda = std::max(1e-9, config_.initial_lm_lambda);
  int used_iters = 0;

  for (int iter = 0; iter < std::max(1, max_iterations); ++iter) {
    used_iters = iter + 1;

    Eigen::SparseMatrix<double> H(total_dim, total_dim);
    H.setFromTriplets(triplets.begin(), triplets.end());

    // Try up to 6 Levenberg-Marquardt trust-region sub-attempts per linearization
    bool step_accepted = false;
    double step_inf_norm = 0.0;
    double prev_cost = current_cost;

    for (int lm_try = 0; lm_try < 6; ++lm_try) {
      Eigen::SparseMatrix<double> H_damped = H;
      for (int d = 0; d < total_dim; ++d) {
        const double diag_val = std::max(1e-3, H.coeff(d, d));
        H_damped.coeffRef(d, d) += lambda * diag_val + 1e-8;
      }
      H_damped.makeCompressed();

      Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
      solver.compute(H_damped);
      if (solver.info() != Eigen::Success) {
        lambda = std::min(1e8, lambda * 10.0);
        continue;
      }

      const Eigen::VectorXd delta = solver.solve(grad_rhs);
      if (solver.info() != Eigen::Success || !delta.allFinite()) {
        lambda = std::min(1e8, lambda * 10.0);
        continue;
      }

      step_inf_norm = delta.lpNorm<Eigen::Infinity>();
      if (step_inf_norm < config_.convergence_step_inf_norm) {
        step_accepted = true;
        break;
      }

      // Apply trial update on manifold
      auto trial_kfs = keyframe_poses_;
      auto trial_lm6s = landmarks_6d_;
      auto trial_lm3s = landmarks_3d_;

      for (const auto& [kid, col] : kf_col) {
        auto& p = trial_kfs[kid];
        p.rotation =
            common::NormalizeQuaternionSafe(p.rotation * common::ExpSO3(delta.segment<3>(col)));
        p.translation += delta.segment<3>(col + 3);
      }
      for (const auto& [lid, col] : lm6_col) {
        auto& p = trial_lm6s[lid];
        p.rotation =
            common::NormalizeQuaternionSafe(p.rotation * common::ExpSO3(delta.segment<3>(col)));
        p.translation += delta.segment<3>(col + 3);
      }
      for (const auto& [lid, col] : lm3_col) {
        trial_lm3s[lid] += delta.segment<3>(col);
      }

      const double trial_cost =
          compute_cost_and_linearize(trial_kfs, trial_lm6s, trial_lm3s, nullptr, nullptr);

      if (trial_cost <= current_cost + 1e-12) {
        keyframe_poses_ = std::move(trial_kfs);
        landmarks_6d_ = std::move(trial_lm6s);
        landmarks_3d_ = std::move(trial_lm3s);
        current_cost = compute_cost_and_linearize(
            keyframe_poses_, landmarks_6d_, landmarks_3d_, &triplets, &grad_rhs);
        lambda = std::max(1e-9, lambda / 3.0);
        step_accepted = true;
        break;
      } else {
        lambda = std::min(1e8, lambda * 5.0);
      }
    }

    if (!step_accepted || step_inf_norm < config_.convergence_step_inf_norm) {
      break;
    }
    const double rel_decrease =
        (prev_cost - current_cost) / std::max(1.0, prev_cost);
    if (rel_decrease >= 0.0 && rel_decrease < config_.convergence_rel_cost_decrease) {
      break;
    }
  }

  // Publish lock-light snapshot for concurrent readers
  std::unique_lock<std::shared_mutex> slock(snapshot_mutex_);
  ++latest_snapshot_.version;
  latest_snapshot_.last_iterations = used_iters;
  latest_snapshot_.initial_cost = initial_cost;
  latest_snapshot_.final_cost = current_cost;
  latest_snapshot_.keyframe_poses = keyframe_poses_;
  latest_snapshot_.landmarks_6d = landmarks_6d_;
  latest_snapshot_.landmarks_3d = landmarks_3d_;
}

std::vector<ExportedBetweenEdge> FactorGraphOptimizer::ExportKeyframeEdges() const {
  std::lock_guard<std::mutex> lock(graph_mutex_);
  std::vector<ExportedBetweenEdge> out;
  out.reserve(between_factors_.size());
  for (const auto& rec : between_factors_) {
    if (rec.to_domain != PoseNodeDomain::kKeyframe || rec.to_id < 0) {
      continue;
    }
    ExportedBetweenEdge edge;
    edge.from_kf_id = rec.from_kf_id;
    edge.to_kf_id = static_cast<uint64_t>(rec.to_id);
    edge.is_loop_closure = rec.is_loop_closure;
    edge.measured_T_from_to = rec.measured_T;
    edge.covariance = rec.covariance;
    edge.kernel = rec.kernel;
    out.push_back(edge);
  }
  return out;
}

}  // namespace backend
}  // namespace omnicarto
