#include "omnicarto/localization/pure_localization_engine.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <Eigen/Cholesky>

namespace omnicarto {
namespace localization {

namespace {

backend::Matrix6d ComputeRelativeCovarianceInFrom(
    const common::Pose3d& T_odom_from,
    const backend::Matrix6d& frontend_cov_to) {
  const Eigen::Matrix3d R_from_T = T_odom_from.RotationMatrix().transpose();
  backend::Matrix6d rel = 0.5 * (frontend_cov_to + frontend_cov_to.transpose());
  rel.block<3, 3>(3, 3) = R_from_T * rel.block<3, 3>(3, 3) * R_from_T.transpose();
  rel.block<3, 3>(0, 3) = rel.block<3, 3>(0, 3) * R_from_T.transpose();
  rel.block<3, 3>(3, 0) = R_from_T * rel.block<3, 3>(3, 0);
  return 0.5 * (rel + rel.transpose());
}

Eigen::Matrix3d InvertCov3dSafe(const Eigen::Matrix3d& cov) {
  Eigen::Matrix3d sym = 0.5 * (cov + cov.transpose());
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(sym(i, i)) || sym(i, i) < 1e-8) {
      sym(i, i) = 1e-8;
    }
  }
  Eigen::LDLT<Eigen::Matrix3d> ldlt(sym);
  if (ldlt.info() != Eigen::Success || (ldlt.vectorD().array() <= 0.0).any()) {
    sym += Eigen::Matrix3d::Identity() * 1e-4;
    ldlt.compute(sym);
  }
  const Eigen::Matrix3d inv = ldlt.solve(Eigen::Matrix3d::Identity());
  return 0.5 * (inv + inv.transpose());
}

void EvalRobustWeight(backend::RobustKernelType type,
                      double scale,
                      double sq_mahal,
                      double& out_rho,
                      double& out_weight) noexcept {
  const double s = std::max(0.0, sq_mahal);
  const double c = std::max(1e-4, scale);
  if (type == backend::RobustKernelType::kHuber) {
    const double u = std::sqrt(s);
    if (u <= c) {
      out_rho = s;
      out_weight = 1.0;
    } else {
      out_rho = 2.0 * c * u - c * c;
      out_weight = c / u;
    }
    return;
  }
  if (type == backend::RobustKernelType::kCauchy) {
    const double c2 = c * c;
    const double r = s / c2;
    out_rho = c2 * std::log1p(r);
    out_weight = 1.0 / (1.0 + r);
    return;
  }
  out_rho = s;
  out_weight = 1.0;
}

}  // namespace

// =============================================================================
// FixedLagSmoother Implementation
// =============================================================================

FixedLagSmoother::FixedLagSmoother(size_t window_size)
    : window_size_(std::max<size_t>(2, window_size)) {}

backend::Matrix6d FixedLagSmoother::InvertCov6dSafe(const backend::Matrix6d& cov) {
  backend::Matrix6d sym = 0.5 * (cov + cov.transpose());
  for (int i = 0; i < 6; ++i) {
    if (!std::isfinite(sym(i, i)) || sym(i, i) < 1e-8) {
      sym(i, i) = 1e-8;
    }
  }
  Eigen::LDLT<backend::Matrix6d> ldlt(sym);
  if (ldlt.info() != Eigen::Success || (ldlt.vectorD().array() <= 0.0).any()) {
    sym += backend::Matrix6d::Identity() * 1e-4;
    ldlt.compute(sym);
  }
  const backend::Matrix6d inv = ldlt.solve(backend::Matrix6d::Identity());
  return 0.5 * (inv + inv.transpose());
}

void FixedLagSmoother::Reset(common::Timestamp timestamp_ns,
                             const common::Pose3d& T_odom_imu,
                             const common::Pose3d& initial_T_map_imu,
                             const backend::Matrix6d& initial_cov) {
  window_.clear();
  StoredWindowNode first;
  first.timestamp_ns = timestamp_ns;
  first.T_odom_imu = T_odom_imu;
  first.T_map_imu = initial_T_map_imu;
  first.boundary_prior_pose = initial_T_map_imu;
  first.boundary_prior_info = InvertCov6dSafe(initial_cov);
  first.has_scan_to_map = true;
  first.measured_s2m_pose = initial_T_map_imu;
  first.s2m_info = first.boundary_prior_info;
  window_.push_back(std::move(first));
}

common::Pose3d FixedLagSmoother::AddNodeAndSolve(const WindowNodeInput& input) {
  if (window_.empty()) {
    Reset(input.timestamp_ns, input.T_odom_imu, input.initial_T_map_imu,
          input.has_scan_to_map ? input.s2m_covariance : input.frontend_pose_cov);
    return window_.back().T_map_imu;
  }

  const StoredWindowNode& prev = window_.back();
  StoredWindowNode node;
  node.timestamp_ns = input.timestamp_ns;
  node.T_odom_imu = input.T_odom_imu;
  node.T_map_imu = prev.T_map_imu * (prev.T_odom_imu.Inverse() * input.T_odom_imu);
  if (input.has_scan_to_map) {
    // Seed halfway toward scan-to-map if close
    node.T_map_imu = common::InterpolateSE3(node.T_map_imu, input.measured_s2m_pose, 0.5);
  }
  node.boundary_prior_pose = node.T_map_imu;
  node.boundary_prior_info = backend::Matrix6d::Identity() * 250.0;

  node.delta_odom_from_prev = prev.T_odom_imu.Inverse() * input.T_odom_imu;
  node.odom_info_from_prev = InvertCov6dSafe(
      ComputeRelativeCovarianceInFrom(prev.T_odom_imu, input.frontend_pose_cov));

  node.has_scan_to_map = input.has_scan_to_map;
  node.measured_s2m_pose = input.measured_s2m_pose;
  if (input.has_scan_to_map) {
    node.s2m_info = InvertCov6dSafe(input.s2m_covariance);
  }
  node.landmarks_6d = input.landmarks_6d;
  node.landmarks_3d = input.landmarks_3d;
  node.gnss = input.gnss;

  window_.push_back(std::move(node));
  while (window_.size() > window_size_) {
    window_.pop_front();
    // Anchor the new oldest window boundary state at its previously smoothed value
    window_.front().boundary_prior_pose = window_.front().T_map_imu;
    window_.front().boundary_prior_info = backend::Matrix6d::Identity() * 400.0;
  }

  SolveWindowLM();
  return window_.back().T_map_imu;
}

void FixedLagSmoother::SolveWindowLM() {
  const size_t n_nodes = window_.size();
  if (n_nodes == 0) {
    return;
  }

  const int dim = static_cast<int>(6 * n_nodes);
  Eigen::MatrixXd H(dim, dim);
  Eigen::VectorXd b(dim);

  const auto linearize = [&](const std::vector<common::Pose3d>& poses,
                             Eigen::MatrixXd* out_H,
                             Eigen::VectorXd* out_b) -> double {
    if (out_H != nullptr) {
      out_H->setZero();
      out_b->setZero();
    }
    double total_cost = 0.0;

    // 1. Boundary prior on oldest node X_0: r = Log(prior^{-1} * X_0), p_err = p_0 - p_prior
    {
      const common::Pose3d& prior = window_[0].boundary_prior_pose;
      const common::Pose3d& X0 = poses[0];
      const Eigen::Vector3d r_rot = common::LogSO3(prior.rotation.conjugate() * X0.rotation);
      Eigen::Matrix<double, 6, 1> res;
      res.head<3>() = r_rot;
      res.tail<3>() = X0.translation - prior.translation;
      const backend::Matrix6d& info = window_[0].boundary_prior_info;
      total_cost += 0.5 * res.dot(info * res);

      if (out_H != nullptr) {
        backend::Matrix6d J = backend::Matrix6d::Identity();
        J.block<3, 3>(0, 0) = common::RightJacobianInvSO3(r_rot);
        out_H->block<6, 6>(0, 0).noalias() += J.transpose() * info * J;
        out_b->segment<6>(0).noalias() -= J.transpose() * (info * res);
      }
    }

    // 2. Per-node unary & binary factors
    for (size_t i = 0; i < n_nodes; ++i) {
      const int col_i = static_cast<int>(6 * i);
      const StoredWindowNode& nd = window_[i];
      const common::Pose3d& Xi = poses[i];

      // 2a. Consecutive frontend odometry BetweenFactor (i-1 -> i)
      if (i > 0) {
        const int col_prev = static_cast<int>(6 * (i - 1));
        backend::Matrix6d J_prev;
        backend::Matrix6d J_curr;
        const Eigen::Matrix<double, 6, 1> res =
            backend::FactorGraphOptimizer::EvaluateBetweenPoseFactor(
                poses[i - 1], Xi, nd.delta_odom_from_prev,
                out_H ? &J_prev : nullptr, out_H ? &J_curr : nullptr);
        total_cost += 0.5 * res.dot(nd.odom_info_from_prev * res);
        if (out_H != nullptr) {
          const backend::Matrix6d& W = nd.odom_info_from_prev;
          out_H->block<6, 6>(col_prev, col_prev).noalias() += J_prev.transpose() * W * J_prev;
          out_H->block<6, 6>(col_prev, col_i).noalias() += J_prev.transpose() * W * J_curr;
          out_H->block<6, 6>(col_i, col_prev).noalias() += J_curr.transpose() * W * J_prev;
          out_H->block<6, 6>(col_i, col_i).noalias() += J_curr.transpose() * W * J_curr;
          out_b->segment<6>(col_prev).noalias() -= J_prev.transpose() * (W * res);
          out_b->segment<6>(col_i).noalias() -= J_curr.transpose() * (W * res);
        }
      }

      // 2b. Scan-to-Map global pose observation factor (Cauchy robust kernel)
      if (nd.has_scan_to_map) {
        const Eigen::Vector3d r_rot =
            common::LogSO3(nd.measured_s2m_pose.rotation.conjugate() * Xi.rotation);
        Eigen::Matrix<double, 6, 1> res;
        res.head<3>() = r_rot;
        res.tail<3>() = Xi.translation - nd.measured_s2m_pose.translation;

        const double sq_m = res.dot(nd.s2m_info * res);
        double rho = 0.0;
        double w = 1.0;
        EvalRobustWeight(backend::RobustKernelType::kCauchy, 2.0, sq_m, rho, w);
        total_cost += 0.5 * rho;

        if (out_H != nullptr) {
          backend::Matrix6d J = backend::Matrix6d::Identity();
          J.block<3, 3>(0, 0) = common::RightJacobianInvSO3(r_rot);
          const backend::Matrix6d W = w * nd.s2m_info;
          out_H->block<6, 6>(col_i, col_i).noalias() += J.transpose() * W * J;
          out_b->segment<6>(col_i).noalias() -= J.transpose() * (W * res);
        }
      }

      // 2c. Online Prior 6-DoF Landmark observations (Huber robust kernel)
      for (const auto& lm6 : nd.landmarks_6d) {
        backend::Matrix6d J_Xi;
        const Eigen::Matrix<double, 6, 1> res =
            backend::FactorGraphOptimizer::EvaluateBetweenPoseFactor(
                Xi, lm6.T_map_landmark, lm6.measured_T_imu_landmark,
                out_H ? &J_Xi : nullptr, nullptr);
        const double sq_m = res.dot(lm6.info_matrix * res);
        double rho = 0.0;
        double w = 1.0;
        EvalRobustWeight(backend::RobustKernelType::kHuber, 1.345, sq_m, rho, w);
        total_cost += 0.5 * rho;
        if (out_H != nullptr) {
          const backend::Matrix6d W = w * lm6.info_matrix;
          out_H->block<6, 6>(col_i, col_i).noalias() += J_Xi.transpose() * W * J_Xi;
          out_b->segment<6>(col_i).noalias() -= J_Xi.transpose() * (W * res);
        }
      }

      // 2d. Online Prior 3-DoF Landmark observations (Huber robust kernel)
      for (const auto& lm3 : nd.landmarks_3d) {
        Eigen::Matrix<double, 3, 6> J_Xi;
        const Eigen::Vector3d res =
            backend::FactorGraphOptimizer::EvaluateLandmark3DFactor(
                Xi, lm3.p_map_landmark, lm3.measured_p_imu_landmark,
                out_H ? &J_Xi : nullptr, nullptr);
        const double sq_m = res.dot(lm3.info_matrix * res);
        double rho = 0.0;
        double w = 1.0;
        EvalRobustWeight(backend::RobustKernelType::kHuber, 1.345, sq_m, rho, w);
        total_cost += 0.5 * rho;
        if (out_H != nullptr) {
          const Eigen::Matrix3d W = w * lm3.info_matrix;
          out_H->block<6, 6>(col_i, col_i).noalias() += J_Xi.transpose() * W * J_Xi;
          out_b->segment<6>(col_i).noalias() -= J_Xi.transpose() * (W * res);
        }
      }

      // 2e. Online Lever-Arm RTK/GNSS observation (Cauchy robust kernel)
      if (nd.gnss.has_value()) {
        Eigen::Matrix<double, 3, 6> J_Xi;
        const Eigen::Vector3d res =
            backend::FactorGraphOptimizer::EvaluateGnssLeverArmFactor(
                Xi, nd.gnss->lever_arm_in_imu, nd.gnss->measured_map_pos,
                out_H ? &J_Xi : nullptr);
        const double sq_m = res.dot(nd.gnss->info_matrix * res);
        double rho = 0.0;
        double w = 1.0;
        EvalRobustWeight(backend::RobustKernelType::kCauchy, 1.5, sq_m, rho, w);
        total_cost += 0.5 * rho;
        if (out_H != nullptr) {
          const Eigen::Matrix3d W = w * nd.gnss->info_matrix;
          out_H->block<6, 6>(col_i, col_i).noalias() += J_Xi.transpose() * W * J_Xi;
          out_b->segment<6>(col_i).noalias() -= J_Xi.transpose() * (W * res);
        }
      }
    }

    return total_cost;
  };

  std::vector<common::Pose3d> poses(n_nodes);
  for (size_t i = 0; i < n_nodes; ++i) {
    poses[i] = window_[i].T_map_imu;
  }

  double lambda = 1e-4;
  double curr_cost = linearize(poses, &H, &b);

  for (int iter = 0; iter < 8; ++iter) {
    Eigen::MatrixXd damped = 0.5 * (H + H.transpose());
    for (int d = 0; d < dim; ++d) {
      damped(d, d) += lambda * std::max(1.0, damped(d, d));
    }
    Eigen::LDLT<Eigen::MatrixXd> ldlt(damped);
    if (ldlt.info() != Eigen::Success) {
      lambda *= 10.0;
      continue;
    }
    const Eigen::VectorXd delta = ldlt.solve(b);
    if (!delta.allFinite()) {
      break;
    }

    std::vector<common::Pose3d> trial = poses;
    for (size_t i = 0; i < n_nodes; ++i) {
      const int c = static_cast<int>(6 * i);
      trial[i].rotation = common::NormalizeQuaternionSafe(
          trial[i].rotation * common::ExpSO3(delta.segment<3>(c)));
      trial[i].translation += delta.segment<3>(c + 3);
    }

    const double trial_cost = linearize(trial, nullptr, nullptr);
    if (trial_cost <= curr_cost + 1e-12) {
      poses = std::move(trial);
      curr_cost = linearize(poses, &H, &b);
      lambda = std::max(1e-8, lambda * 0.3);
      if (delta.lpNorm<Eigen::Infinity>() < 1e-5) {
        break;
      }
    } else {
      lambda = std::min(1e6, lambda * 5.0);
    }
  }

  for (size_t i = 0; i < n_nodes; ++i) {
    window_[i].T_map_imu = poses[i];
  }
}

// =============================================================================
// PureLocalizationEngine Implementation
// =============================================================================

PureLocalizationEngine::PureLocalizationEngine(
    const config::SystemConfig& system_config,
    const PureLocalizationConfig& loc_config)
    : system_config_(system_config),
      config_(loc_config),
      frontend_(system_config),
      fixed_lag_smoother_(loc_config.fixed_lag_window_size) {
  if (config_.start_background_thread) {
    StartWorker();
  }
}

PureLocalizationEngine::~PureLocalizationEngine() {
  StopWorker();
}

void PureLocalizationEngine::StartWorker() {
  std::lock_guard<std::mutex> lock(worker_mutex_);
  if (worker_running_) {
    return;
  }
  worker_running_ = true;
  worker_thread_ = std::thread(&PureLocalizationEngine::WorkerLoop, this);
}

void PureLocalizationEngine::StopWorker() {
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    if (!worker_running_) {
      return;
    }
    worker_running_ = false;
  }
  cv_job_.notify_all();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

bool PureLocalizationEngine::LoadPriorMapFromFile(const std::string& omap_path,
                                                  std::string* error_msg) {
  io::OmapData data;
  if (!io::LoadOmap(omap_path, data, error_msg)) {
    return false;
  }
  return LoadPriorMap(data, error_msg);
}

bool PureLocalizationEngine::LoadPriorMap(const io::OmapData& omap_data,
                                          std::string* error_msg) {
  auto new_map = std::make_shared<const PriorMap>(omap_data);
  if (new_map->Empty() && omap_data.landmark_database.landmarks_6d.empty() &&
      omap_data.landmark_database.landmarks_3d.empty()) {
    if (error_msg != nullptr) {
      *error_msg = "Cannot initialize PureLocalizationEngine from an empty `.omap` map.";
    }
    return false;
  }

  FlushCorrectionAndWait();
  auto new_reloc = std::make_shared<const GlobalRelocalizer>(new_map, config_.relocalizer);

  {
    std::lock_guard<std::mutex> wlock(worker_mutex_);
    fixed_lag_smoother_.Clear();
    pending_job_.reset();
  }
  {
    std::lock_guard<std::mutex> slock(state_mutex_);
    prior_map_ = std::move(new_map);
    relocalizer_ = std::move(new_reloc);
    health_ = LocalizationHealth{};
    health_.state = LocalizationState::kUninitialized;
    current_T_map_odom_ = common::Pose3d::Identity();
    target_T_map_odom_ = common::Pose3d::Identity();
    last_high_rate_ts_ns_ = common::kInvalidTimestamp;
    last_dispatched_correction_ts_ns_ = common::kInvalidTimestamp;
    consecutive_low_inlier_frames_ = 0;
    latest_output_frame_.reset();
    pending_gnss_.reset();
    pending_landmarks_.clear();
  }
  frontend_.Reset();
  return true;
}

void PureLocalizationEngine::SetManualInitialPoseHint(const common::Pose3d& T_map_base) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  pending_manual_hint_ = T_map_base;
  if (health_.state == LocalizationState::kUninitialized ||
      health_.state == LocalizationState::kLost) {
    health_.state = LocalizationState::kRelocating;
  }
}

void PureLocalizationEngine::TriggerRelocalization() {
  std::lock_guard<std::mutex> lock(state_mutex_);
  health_.state = LocalizationState::kLost;
  consecutive_low_inlier_frames_ = config_.lost_consecutive_frames;
}

void PureLocalizationEngine::AddImu(const sensor::ImuData& imu) {
  frontend_.AddImu(imu);
}

void PureLocalizationEngine::AddWheelOdom(const sensor::WheelOdomData& wheel_odom) {
  frontend_.AddWheelOdom(wheel_odom);
}

void PureLocalizationEngine::AddGnss(const sensor::GnssData& gnss) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  pending_gnss_ = gnss;
}

void PureLocalizationEngine::AddLandmark(const sensor::LandmarkObservation& landmark) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  pending_landmarks_.push_back(landmark);
}

common::Pose3d PureLocalizationEngine::StepRateLimitedMapToOdom(
    const common::Pose3d& current_T_map_odom,
    const common::Pose3d& target_T_map_odom,
    const common::Pose3d& current_T_odom_base,
    double dt_sec,
    double smoothing_alpha,
    double max_trans_speed_mps,
    double max_rot_speed_radps) {
  const double safe_dt = std::isfinite(dt_sec) ? std::clamp(dt_sec, 1e-4, 1.0) : 0.05;
  const double alpha = std::isfinite(smoothing_alpha)
                           ? std::clamp(smoothing_alpha, 1e-3, 1.0)
                           : 0.35;
  const double max_dp = std::max(1e-6, max_trans_speed_mps * safe_dt);
  const double max_drot = std::max(1e-6, max_rot_speed_radps * safe_dt);

  // Pivot the interpolation & velocity rate limit AT the current robot pose `T_odom_base`
  // so rotation corrections on `T_map_odom` NEVER induce lever-arm jumps at the robot body!
  const common::Pose3d curr_map_base = current_T_map_odom * current_T_odom_base;
  const common::Pose3d target_map_base = target_T_map_odom * current_T_odom_base;

  const Eigen::Vector3d dp_desired =
      alpha * (target_map_base.translation - curr_map_base.translation);
  const Eigen::Vector3d drot_desired =
      alpha * common::LogSO3(curr_map_base.rotation.conjugate() * target_map_base.rotation);

  const double dp_norm = dp_desired.norm();
  const double drot_norm = drot_desired.norm();

  double scale = 1.0;
  if (dp_norm > max_dp) {
    scale = std::min(scale, max_dp / dp_norm);  // Safe: dp_norm > max_dp >= 1e-6 > 0
  }
  if (drot_norm > max_drot) {
    scale = std::min(scale, max_drot / drot_norm);  // Safe: drot_norm > max_drot >= 1e-6 > 0
  }

  const common::Pose3d next_map_base(
      common::NormalizeQuaternionSafe(curr_map_base.rotation * common::ExpSO3(scale * drot_desired)),
      curr_map_base.translation + scale * dp_desired);

  return next_map_base * current_T_odom_base.Inverse();
}

size_t PureLocalizationEngine::AddLidarPacket(
    const sensor::PointCloudPacket& packet,
    std::vector<LocalizationOutputFrame>* out_frames) {
  std::vector<frontend::FrontendOdometryFrame> fe_frames;
  frontend_.AddLidarPacket(packet, &fe_frames);
  if (fe_frames.empty()) {
    return 0;
  }

  const double corr_period_sec =
      1.0 / std::max(0.2, std::min(50.0, config_.correction_rate_hz));

  const bool enforce_backpressure = deterministic_backpressure_.load(std::memory_order_relaxed);

  for (const auto& fe : fe_frames) {
    // Under offline backpressure, never overwrite an in-flight correction/relocalization job and
    // always let completed low-rate updates land before stepping the next frame.
    if (enforce_backpressure) {
      FlushCorrectionAndWait();
    }

    std::optional<CorrectionJob> job_to_submit;
    bool dispatched_unlocalized_reloc = false;
    LocalizationOutputFrame out;
    out.frame_id = fe.frame_id;
    out.timestamp_ns = fe.timestamp_ns;
    out.T_odom_base = fe.T_world_imu;
    out.frontend_health = fe.health;

    {
      std::lock_guard<std::mutex> slock(state_mutex_);
      const double dt_sec =
          (last_high_rate_ts_ns_ != common::kInvalidTimestamp &&
           fe.timestamp_ns > last_high_rate_ts_ns_)
              ? common::SafeDurationSeconds(last_high_rate_ts_ns_, fe.timestamp_ns)
              : system_config_.algorithm.frontend.slice_period_sec;
      last_high_rate_ts_ns_ = fe.timestamp_ns;

      if (health_.state == LocalizationState::kTracking ||
          health_.state == LocalizationState::kDegraded) {
        current_T_map_odom_ = StepRateLimitedMapToOdom(
            current_T_map_odom_,
            target_T_map_odom_,
            fe.T_world_imu,
            dt_sec,
            config_.correction_smoothing_alpha,
            config_.max_translation_correction_speed_mps,
            config_.max_rotation_correction_speed_radps);
      }

      health_.frontend_degenerate = fe.health.IsDegenerate();
      out.T_map_odom = current_T_map_odom_;
      out.T_map_base = current_T_map_odom_ * fe.T_world_imu;
      out.velocity_map = current_T_map_odom_.RotateVector(fe.velocity_world);
      out.localization_health = health_;
      latest_output_frame_ = out;

      // Decide whether to dispatch a low-rate correction / relocalization job
      const bool unlocalized = (health_.state == LocalizationState::kUninitialized ||
                                health_.state == LocalizationState::kRelocating ||
                                health_.state == LocalizationState::kLost);
      const bool due_by_timer =
          (last_dispatched_correction_ts_ns_ == common::kInvalidTimestamp) ||
          (common::SafeDurationSeconds(last_dispatched_correction_ts_ns_, fe.timestamp_ns) >=
           corr_period_sec - 1e-4);

      if (prior_map_ && (unlocalized || due_by_timer || !pending_landmarks_.empty())) {
        if (unlocalized) {
          health_.state = LocalizationState::kRelocating;
          dispatched_unlocalized_reloc = true;
        }
        CorrectionJob job;
        job.timestamp_ns = fe.timestamp_ns;
        job.T_odom_imu = fe.T_world_imu;
        job.frontend_pose_cov = fe.health.pose_covariance;
        job.frontend_degenerate = fe.health.IsDegenerate();
        job.scan_in_imu.reserve(fe.deskewed_cloud.points.size());
        for (const auto& pt : fe.deskewed_cloud.points) {
          job.scan_in_imu.push_back(pt.position);
        }
        job.gnss = pending_gnss_;
        job.landmarks = std::move(pending_landmarks_);
        job.manual_pose_hint = pending_manual_hint_;
        pending_gnss_.reset();
        pending_landmarks_.clear();
        last_dispatched_correction_ts_ns_ = fe.timestamp_ns;
        job_to_submit = std::move(job);
      }
    }

    if (job_to_submit.has_value()) {
      if (config_.start_background_thread) {
        {
          std::lock_guard<std::mutex> wlock(worker_mutex_);
          job_to_submit->seq = ++submitted_job_seq_;
          pending_job_ = std::move(job_to_submit);
        }
        cv_job_.notify_one();
        // Under offline backpressure, wait for cold-start/LOST relocalization immediately so this
        // frame reflects the relocalized TRACKING pose deterministically.
        if (enforce_backpressure && dispatched_unlocalized_reloc) {
          FlushCorrectionAndWait();
          std::lock_guard<std::mutex> slock(state_mutex_);
          out.T_map_odom = current_T_map_odom_;
          out.T_map_base = current_T_map_odom_ * fe.T_world_imu;
          out.velocity_map = current_T_map_odom_.RotateVector(fe.velocity_world);
          out.localization_health = health_;
          latest_output_frame_ = out;
        }
      } else {
        // Deterministic synchronous mode when background thread is disabled
        ExecuteCorrectionJob(*job_to_submit);
        std::lock_guard<std::mutex> slock(state_mutex_);
        out.T_map_odom = current_T_map_odom_;
        out.T_map_base = current_T_map_odom_ * fe.T_world_imu;
        out.velocity_map = current_T_map_odom_.RotateVector(fe.velocity_world);
        out.localization_health = health_;
        latest_output_frame_ = out;
      }
    }

    if (out_frames != nullptr) {
      out_frames->push_back(out);
    }
  }

  return fe_frames.size();
}

void PureLocalizationEngine::WorkerLoop() {
  std::unique_lock<std::mutex> lock(worker_mutex_);
  while (true) {
    cv_job_.wait(lock, [&]() { return !worker_running_ || pending_job_.has_value(); });
    if (!worker_running_ && !pending_job_.has_value()) {
      break;
    }
    CorrectionJob job = std::move(*pending_job_);
    pending_job_.reset();
    lock.unlock();

    // Execute heavy registration & fixed-lag factor graph optimization COMPLETELY UNLOCKED!
    ExecuteCorrectionJob(job);

    lock.lock();
    completed_job_seq_ = std::max(completed_job_seq_, job.seq);
    cv_job_done_.notify_all();
  }
}

void PureLocalizationEngine::FlushCorrectionAndWait() {
  if (!config_.start_background_thread) {
    return;
  }
  std::unique_lock<std::mutex> lock(worker_mutex_);
  const uint64_t target = submitted_job_seq_;
  cv_job_done_.wait(lock, [&]() {
    return (!pending_job_.has_value() && completed_job_seq_ >= target) || !worker_running_;
  });
}

void PureLocalizationEngine::ExecuteCorrectionJob(const CorrectionJob& job) {
  std::shared_ptr<const PriorMap> prior_map;
  std::shared_ptr<const GlobalRelocalizer> relocalizer;
  LocalizationState curr_state = LocalizationState::kUninitialized;
  common::Pose3d pred_T_map_odom;

  {
    std::lock_guard<std::mutex> slock(state_mutex_);
    prior_map = prior_map_;
    relocalizer = relocalizer_;
    curr_state = health_.state;
    pred_T_map_odom = target_T_map_odom_;
  }

  if (!prior_map || !relocalizer) {
    return;
  }

  // Case A: Cold-start or LOST recovery -> run 4-stage cascading GlobalRelocalizer
  if (curr_state == LocalizationState::kUninitialized ||
      curr_state == LocalizationState::kRelocating ||
      curr_state == LocalizationState::kLost) {
    RelocalizationRequest req;
    req.scan_in_imu = job.scan_in_imu;
    req.gnss = job.gnss;
    req.landmarks = job.landmarks;
    req.manual_pose_hint = job.manual_pose_hint;

    const RelocalizationResult reloc = relocalizer->Relocalize(req, frontend_.extrinsics());
    if (!reloc.success) {
      std::lock_guard<std::mutex> slock(state_mutex_);
      if (health_.state != LocalizationState::kLost) {
        health_.state = LocalizationState::kRelocating;
      }
      return;
    }

    fixed_lag_smoother_.Reset(job.timestamp_ns, job.T_odom_imu, reloc.T_map_imu,
                              reloc.pose_covariance);
    const common::Pose3d aligned_T_map_odom = reloc.T_map_imu * job.T_odom_imu.Inverse();

    std::lock_guard<std::mutex> slock(state_mutex_);
    if (config_.snap_on_cold_start_reloc) {
      current_T_map_odom_ = aligned_T_map_odom;
    }
    target_T_map_odom_ = aligned_T_map_odom;
    pending_manual_hint_.reset();
    consecutive_low_inlier_frames_ = 0;

    health_.state = LocalizationState::kTracking;
    health_.last_reloc_stage = reloc.stage;
    health_.inlier_ratio = reloc.inlier_ratio;
    health_.inlier_rmse_m = reloc.inlier_rmse_m;
    ++health_.relocalization_count;
    ++health_.global_correction_count;
    health_.last_correction_timestamp_ns = job.timestamp_ns;

    if (latest_output_frame_.has_value()) {
      latest_output_frame_->T_map_odom = current_T_map_odom_;
      latest_output_frame_->T_map_base =
          current_T_map_odom_ * latest_output_frame_->T_odom_base;
      latest_output_frame_->localization_health = health_;
    }
    return;
  }

  // Case B: Active TRACKING / DEGRADED -> Truncated Scan-to-Map + Fixed-Lag Smoother
  const common::Pose3d predicted_T_map_imu = pred_T_map_odom * job.T_odom_imu;

  ScanToMapConfig s2m_cfg;
  s2m_cfg.coarse_iterations = 4;
  s2m_cfg.coarse_max_corr_dist_m = 0.85;
  s2m_cfg.fine_iterations = 14;
  s2m_cfg.truncation_dist_m = config_.scan_to_map_truncation_dist_m;
  s2m_cfg.min_valid_inlier_ratio = config_.lost_inlier_ratio_threshold;

  const ScanToMapResult s2m =
      prior_map->AlignScanToMap(job.scan_in_imu, predicted_T_map_imu, s2m_cfg);

  FixedLagSmoother::WindowNodeInput win_in;
  win_in.timestamp_ns = job.timestamp_ns;
  win_in.T_odom_imu = job.T_odom_imu;
  win_in.initial_T_map_imu = predicted_T_map_imu;
  win_in.frontend_pose_cov = job.frontend_pose_cov;

  if (s2m.converged && s2m.inlier_ratio >= config_.lost_inlier_ratio_threshold) {
    win_in.has_scan_to_map = true;
    win_in.measured_s2m_pose = s2m.T_map_imu;
    win_in.s2m_covariance = s2m.pose_covariance;
  }

  // Attach online prior Landmark observations (6-DoF & 3-DoF)
  for (const auto& obs : job.landmarks) {
    common::Pose3d T_imu_sensor = common::Pose3d::Identity();
    if (obs.source == sensor::LandmarkSource::kCameraTag) {
      if (const auto ext = frontend_.extrinsics().GetCameraToImu(obs.sensor_id)) {
        T_imu_sensor = ext->T_target_source;
      }
    } else if (obs.source == sensor::LandmarkSource::kLidarReflector) {
      if (const auto ext = frontend_.extrinsics().GetLidarToImu(obs.sensor_id)) {
        T_imu_sensor = ext->T_target_source;
      }
    }

    if (obs.dof == sensor::LandmarkDoF::kPose6DoF && obs.landmark_id >= 0) {
      if (const auto* lm6 = prior_map->FindLandmark6D(obs.landmark_id)) {
        FixedLagSmoother::OnlineLandmark6DObs f6;
        f6.T_map_landmark = lm6->T_world_landmark;
        f6.measured_T_imu_landmark = T_imu_sensor * obs.pose_6d;
        win_in.landmarks_6d.push_back(f6);
      }
    } else if (obs.dof == sensor::LandmarkDoF::kPosition3DoF && obs.landmark_id >= 0) {
      if (const auto* lm3 = prior_map->FindLandmark3D(obs.landmark_id)) {
        FixedLagSmoother::OnlineLandmark3DObs f3;
        f3.p_map_landmark = lm3->p_world_landmark;
        f3.measured_p_imu_landmark = T_imu_sensor * obs.position_3d;
        f3.info_matrix = InvertCov3dSafe(obs.covariance_3d);
        win_in.landmarks_3d.push_back(f3);
      }
    }
  }

  // Attach online RTK observation when GeoAnchor is available
  if (job.gnss.has_value() && prior_map->HasGeoAnchor() &&
      job.gnss->status == sensor::GnssStatus::kRtkFix &&
      job.gnss->hdop <= system_config_.sensors.gnss.max_hdop) {
    FixedLagSmoother::OnlineGnssObs fg;
    if (const auto l_opt = frontend_.extrinsics().GetGnssLeverArmInImu(job.gnss->sensor_id)) {
      fg.lever_arm_in_imu = *l_opt;
    }
    fg.measured_map_pos = prior_map->Wgs84LlaToMapPosition(job.gnss->lla);
    Eigen::Matrix3d cov = job.gnss->position_covariance;
    const double z_scale = std::max(1.0, system_config_.sensors.gnss.z_cov_scale);
    cov(2, 2) *= (z_scale * z_scale);
    fg.info_matrix = InvertCov3dSafe(cov);
    win_in.gnss = fg;
  }

  const bool has_external_support =
      !win_in.landmarks_6d.empty() || !win_in.landmarks_3d.empty() || win_in.gnss.has_value();
  const common::Pose3d smoothed_T_map_imu = fixed_lag_smoother_.AddNodeAndSolve(win_in);
  const common::Pose3d updated_target_T_map_odom = smoothed_T_map_imu * job.T_odom_imu.Inverse();

  std::lock_guard<std::mutex> slock(state_mutex_);
  if (win_in.has_scan_to_map || has_external_support) {
    target_T_map_odom_ = updated_target_T_map_odom;
  }

  health_.inlier_ratio = s2m.inlier_ratio;
  health_.inlier_rmse_m = std::isfinite(s2m.inlier_rmse_m) ? s2m.inlier_rmse_m : 99.9;
  ++health_.global_correction_count;
  health_.last_correction_timestamp_ns = job.timestamp_ns;

  if (s2m.inlier_ratio < config_.lost_inlier_ratio_threshold && !has_external_support) {
    ++consecutive_low_inlier_frames_;
    if (consecutive_low_inlier_frames_ >= config_.lost_consecutive_frames) {
      health_.state = LocalizationState::kLost;
    } else {
      health_.state = LocalizationState::kDegraded;
    }
  } else {
    consecutive_low_inlier_frames_ = 0;
    if (s2m.inlier_ratio >= config_.tracking_min_inlier_ratio &&
        s2m.inlier_rmse_m <= config_.max_tracking_rmse_m && !job.frontend_degenerate) {
      health_.state = LocalizationState::kTracking;
    } else {
      health_.state = LocalizationState::kDegraded;
    }
  }
  if (latest_output_frame_.has_value()) {
    latest_output_frame_->localization_health = health_;
  }
}

LocalizationHealth PureLocalizationEngine::GetHealth() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return health_;
}

common::Pose3d PureLocalizationEngine::GetMapToOdomTransform() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return current_T_map_odom_;
}

std::optional<LocalizationOutputFrame> PureLocalizationEngine::GetLatestOutputFrame() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return latest_output_frame_;
}

bool PureLocalizationEngine::HasPriorMap() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return static_cast<bool>(prior_map_);
}

}  // namespace localization
}  // namespace omnicarto
