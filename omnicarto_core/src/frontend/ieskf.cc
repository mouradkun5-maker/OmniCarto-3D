#include "omnicarto/frontend/ieskf.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#if OMNICARTO_HAS_TBB
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_reduce.h>
#endif

#include "omnicarto/common/logger.h"

namespace omnicarto {
namespace frontend {

namespace {

constexpr double kMinVarianceGuard = 1e-12;

struct alignas(16) CachedPlaneAssoc {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool valid{false};
  Eigen::Vector3d normal_W{Eigen::Vector3d::Zero()};
  Eigen::Vector3d centroid_W{Eigen::Vector3d::Zero()};
};

// Closed-form 3x3 scatter-matrix plane fitting over K >= 5 neighbor points.
// Immune to origin-crossing singularity (d = 0) and rejects collinear laser scan lines.
bool FitPlaneToNeighbors(const std::vector<Eigen::Vector3d>& neighbors,
                         double planarity_threshold_m,
                         double min_second_eigenvalue,
                         Eigen::Vector3d& out_normal_W,
                         Eigen::Vector3d& out_centroid_W) noexcept {
  const size_t n = neighbors.size();
  if (n < 5) {
    return false;
  }

  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto& q : neighbors) {
    centroid += q;
  }
  const double inv_n = 1.0 / static_cast<double>(n);
  centroid *= inv_n;

  Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
  for (const auto& q : neighbors) {
    const Eigen::Vector3d diff = q - centroid;
    scatter.noalias() += diff * diff.transpose();
  }
  scatter *= inv_n;

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig;
  eig.computeDirect(scatter);
  if (eig.info() != Eigen::Success) {
    return false;
  }

  // Eigenvalues are ordered ascending: lambda_0 <= lambda_1 <= lambda_2.
  // Require lambda_1 > min_second_eigenvalue to reject collinear points along a single ring.
  if (eig.eigenvalues()[1] < min_second_eigenvalue) {
    return false;
  }

  const Eigen::Vector3d normal = eig.eigenvectors().col(0);
  const double norm_len = normal.norm();
  if (norm_len < 1e-9) {
    return false;
  }
  const Eigen::Vector3d unit_normal = normal / norm_len;

  // Verify every neighbor lies within `planarity_threshold_m` of the fitted plane
  for (const auto& q : neighbors) {
    if (std::abs(unit_normal.dot(q - centroid)) > planarity_threshold_m) {
      return false;
    }
  }

  out_normal_W = unit_normal;
  out_centroid_W = centroid;
  return true;
}

Eigen::Vector3d ClampVectorNorm(const Eigen::Vector3d& v, double max_norm) noexcept {
  if (!v.allFinite()) {
    return Eigen::Vector3d::Zero();
  }
  const double sq = v.squaredNorm();
  if (sq > max_norm * max_norm && max_norm > 0.0) {
    return v * (max_norm / std::sqrt(sq));
  }
  return v;
}

}  // namespace

// -----------------------------------------------------------------------------
// IeskfState Manifold Operations
// -----------------------------------------------------------------------------

IeskfState IeskfState::BoxPlus(const Eigen::VectorXd& delta) const {
  IeskfState next = *this;
  if (delta.size() < kCoreDim) {
    return next;
  }

  next.R_W_I = common::NormalizeQuaternionSafe(R_W_I * common::ExpSO3(delta.segment<3>(0)));
  next.p_W_I = p_W_I + delta.segment<3>(3);
  next.v_W_I = v_W_I + delta.segment<3>(6);
  next.b_g = b_g + delta.segment<3>(9);
  next.b_a = b_a + delta.segment<3>(12);
  next.g_W = g_W + delta.segment<3>(15);

  int offset = kCoreDim;
  for (auto& [sid, ext] : next.lidar_extrinsics) {
    (void)sid;
    if (offset + 6 <= delta.size()) {
      ext.rotation =
          common::NormalizeQuaternionSafe(ext.rotation * common::ExpSO3(delta.segment<3>(offset)));
      ext.translation += delta.segment<3>(offset + 3);
    }
    offset += 6;
  }
  return next;
}

Eigen::VectorXd IeskfState::BoxMinus(const IeskfState& other) const {
  const int dim = TangentDim();
  Eigen::VectorXd diff = Eigen::VectorXd::Zero(dim);

  diff.segment<3>(0) = common::LogSO3(other.R_W_I.conjugate() * R_W_I);
  diff.segment<3>(3) = p_W_I - other.p_W_I;
  diff.segment<3>(6) = v_W_I - other.v_W_I;
  diff.segment<3>(9) = b_g - other.b_g;
  diff.segment<3>(12) = b_a - other.b_a;
  diff.segment<3>(15) = g_W - other.g_W;

  int offset = kCoreDim;
  for (const auto& [sid, ext] : lidar_extrinsics) {
    const auto other_it = other.lidar_extrinsics.find(sid);
    if (other_it != other.lidar_extrinsics.end()) {
      diff.segment<3>(offset) =
          common::LogSO3(other_it->second.rotation.conjugate() * ext.rotation);
      diff.segment<3>(offset + 3) = ext.translation - other_it->second.translation;
    }
    offset += 6;
  }
  return diff;
}

// -----------------------------------------------------------------------------
// GeneralizedIESKF Implementation
// -----------------------------------------------------------------------------

GeneralizedIESKF::GeneralizedIESKF(const IeskfConfig& config, const ImuNoiseModel& imu_noise)
    : config_(config),
      imu_noise_(imu_noise),
      degeneracy_detector_(config.degeneracy),
      P_(MakeDefaultInitialCovariance(IeskfState::kCoreDim)) {}

Eigen::MatrixXd GeneralizedIESKF::MakeDefaultInitialCovariance(int dim) {
  Eigen::MatrixXd cov = Eigen::MatrixXd::Identity(dim, dim) * 1e-2;
  if (dim >= IeskfState::kCoreDim) {
    cov.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * 1e-4;    // R_W_I
    cov.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * 1e-4;    // p_W_I
    cov.block<3, 3>(6, 6) = Eigen::Matrix3d::Identity() * 1e-2;    // v_W_I
    cov.block<3, 3>(9, 9) = Eigen::Matrix3d::Identity() * 1e-4;    // b_g
    cov.block<3, 3>(12, 12) = Eigen::Matrix3d::Identity() * 1e-2;  // b_a
    cov.block<3, 3>(15, 15) = Eigen::Matrix3d::Identity() * 1e-6;  // g_W (tight gravity prior)
  }
  return cov;
}

void GeneralizedIESKF::Reset(common::Timestamp timestamp_ns,
                             const IeskfState& initial_state,
                             const Eigen::MatrixXd& initial_covariance) {
  timestamp_ns_ = timestamp_ns;
  state_ = initial_state;
  state_.R_W_I = common::NormalizeQuaternionSafe(state_.R_W_I);

  const int dim = state_.TangentDim();
  if (initial_covariance.rows() == dim && initial_covariance.cols() == dim) {
    P_ = 0.5 * (initial_covariance + initial_covariance.transpose());
  } else {
    P_ = MakeDefaultInitialCovariance(dim);
  }
  wheel_slip_rejections_ = 0;
  initialized_ = true;
}

void GeneralizedIESKF::ConfigureOnlineLidarExtrinsics(
    const std::map<uint16_t, common::Pose3d>& initial_extrinsics,
    double rot_prior_std_rad,
    double trans_prior_std_m) {
  state_.lidar_extrinsics = initial_extrinsics;
  const int new_dim = state_.TangentDim();
  Eigen::MatrixXd new_P = Eigen::MatrixXd::Identity(new_dim, new_dim);
  const int copy_dim = std::min<int>(static_cast<int>(P_.rows()), IeskfState::kCoreDim);
  new_P.topLeftCorner(copy_dim, copy_dim) = P_.topLeftCorner(copy_dim, copy_dim);

  const double rot_var = std::max(kMinVarianceGuard, rot_prior_std_rad * rot_prior_std_rad);
  const double trans_var = std::max(kMinVarianceGuard, trans_prior_std_m * trans_prior_std_m);
  int offset = IeskfState::kCoreDim;
  for (size_t i = 0; i < initial_extrinsics.size(); ++i) {
    new_P.block<3, 3>(offset, offset) = Eigen::Matrix3d::Identity() * rot_var;
    new_P.block<3, 3>(offset + 3, offset + 3) = Eigen::Matrix3d::Identity() * trans_var;
    offset += 6;
  }
  P_ = new_P;
}

bool GeneralizedIESKF::PredictImu(common::Timestamp target_timestamp_ns,
                                  const Eigen::Vector3d& linear_accel_meas,
                                  const Eigen::Vector3d& angular_vel_meas) {
  if (!initialized_) {
    return false;
  }
  if (target_timestamp_ns < timestamp_ns_) {
    return false;
  }
  const double dt = common::SafeDurationSeconds(timestamp_ns_, target_timestamp_ns);
  if (dt <= 0.0) {
    return true;
  }
  if (dt > 5.0) {
    // Guard against multi-second IMU dropout causing unbounded quadratic position explosion
    OMNICARTO_LOG_WARN("[GeneralizedIESKF] Large IMU dt={:.3f}s clamped to 0.5s.", dt);
  }
  const double safe_dt = std::min(dt, 0.5);

  const Eigen::Vector3d raw_accel =
      ClampVectorNorm(linear_accel_meas, imu_noise_.max_imu_accel_norm_mps2);
  const Eigen::Vector3d raw_gyro =
      ClampVectorNorm(angular_vel_meas, imu_noise_.max_imu_gyro_norm_rps);

  const Eigen::Vector3d omega = raw_gyro - state_.b_g;
  const Eigen::Vector3d accel_body = raw_accel - state_.b_a;
  const Eigen::Vector3d omega_dt = omega * safe_dt;

  const Eigen::Matrix3d R_prev = state_.R_W_I.toRotationMatrix();
  const Eigen::Quaterniond q_next =
      common::NormalizeQuaternionSafe(state_.R_W_I * common::ExpSO3(omega_dt));
  const Eigen::Matrix3d R_next = q_next.toRotationMatrix();

  const Eigen::Vector3d accel_world = 0.5 * (R_prev + R_next) * accel_body + state_.g_W;

  // Error-state transition Jacobian F_x (D x D)
  const int dim = state_.TangentDim();
  Eigen::MatrixXd F_x = Eigen::MatrixXd::Identity(dim, dim);
  const Eigen::Matrix3d Jr_omega_dt = common::RightJacobianSO3(omega_dt);
  const Eigen::Matrix3d accel_hat = common::Hat(accel_body);
  const double half_dt_sq = 0.5 * safe_dt * safe_dt;

  F_x.block<3, 3>(0, 0) = common::ExpSO3Matrix(-omega_dt);
  F_x.block<3, 3>(0, 9) = -Jr_omega_dt * safe_dt;

  F_x.block<3, 3>(3, 0) = -R_prev * accel_hat * half_dt_sq;
  F_x.block<3, 3>(3, 6) = Eigen::Matrix3d::Identity() * safe_dt;
  F_x.block<3, 3>(3, 12) = -R_prev * half_dt_sq;
  F_x.block<3, 3>(3, 15) = Eigen::Matrix3d::Identity() * half_dt_sq;

  F_x.block<3, 3>(6, 0) = -R_prev * accel_hat * safe_dt;
  F_x.block<3, 3>(6, 12) = -R_prev * safe_dt;
  F_x.block<3, 3>(6, 15) = Eigen::Matrix3d::Identity() * safe_dt;

  // Process noise covariance injection Q_d (includes exact position-velocity cross-covariance)
  Eigen::MatrixXd Q_d = Eigen::MatrixXd::Zero(dim, dim);
  const Eigen::Matrix3d R_Sa_Rt = R_prev * imu_noise_.accel_cov * R_prev.transpose();
  Q_d.block<3, 3>(0, 0) = (Jr_omega_dt * imu_noise_.gyro_cov * Jr_omega_dt.transpose()) * safe_dt;
  Q_d.block<3, 3>(3, 3) = R_Sa_Rt * (0.25 * safe_dt * safe_dt * safe_dt);
  Q_d.block<3, 3>(3, 6) = R_Sa_Rt * (0.5 * safe_dt * safe_dt);
  Q_d.block<3, 3>(6, 3) = Q_d.block<3, 3>(3, 6).transpose();
  Q_d.block<3, 3>(6, 6) = R_Sa_Rt * safe_dt;
  Q_d.block<3, 3>(9, 9) = imu_noise_.gyro_bias_rw_cov * safe_dt;
  Q_d.block<3, 3>(12, 12) = imu_noise_.accel_bias_rw_cov * safe_dt;

  state_.p_W_I += state_.v_W_I * safe_dt + 0.5 * accel_world * safe_dt * safe_dt;
  state_.v_W_I += accel_world * safe_dt;
  state_.R_W_I = q_next;
  timestamp_ns_ = target_timestamp_ns;

  P_ = F_x * P_ * F_x.transpose() + Q_d;
  P_ = 0.5 * (P_ + P_.transpose());
  return true;
}

bool GeneralizedIESKF::PredictImuMidpoint(const sensor::ImuData& prev_imu,
                                          const sensor::ImuData& curr_imu) {
  const Eigen::Vector3d mid_accel =
      0.5 * (prev_imu.linear_acceleration + curr_imu.linear_acceleration);
  const Eigen::Vector3d mid_gyro =
      0.5 * (prev_imu.angular_velocity + curr_imu.angular_velocity);
  return PredictImu(curr_imu.timestamp_ns, mid_accel, mid_gyro);
}

Eigen::MatrixXd GeneralizedIESKF::ComputeBoxMinusJacobian(const IeskfState& x_kappa,
                                                          const IeskfState& x_hat) {
  const int dim = x_kappa.TangentDim();
  Eigen::MatrixXd J = Eigen::MatrixXd::Identity(dim, dim);

  const Eigen::Vector3d dtheta =
      common::LogSO3(x_hat.R_W_I.conjugate() * x_kappa.R_W_I);
  J.block<3, 3>(0, 0) = common::RightJacobianInvSO3(dtheta);

  int offset = IeskfState::kCoreDim;
  for (const auto& [sid, ext] : x_kappa.lidar_extrinsics) {
    const auto it = x_hat.lidar_extrinsics.find(sid);
    if (it != x_hat.lidar_extrinsics.end()) {
      const Eigen::Vector3d dtheta_ext =
          common::LogSO3(it->second.rotation.conjugate() * ext.rotation);
      J.block<3, 3>(offset, offset) = common::RightJacobianInvSO3(dtheta_ext);
    }
    offset += 6;
  }
  return J;
}

LidarUpdateSummary GeneralizedIESKF::UpdateLidar(const DeskewedPointCloud& deskewed_cloud,
                                                 const SpatialMapInterface& spatial_map) {
  LidarUpdateSummary summary;
  summary.health.timestamp_ns = deskewed_cloud.reference_timestamp_ns;

  if (!initialized_ || deskewed_cloud.Empty() || spatial_map.Size() < config_.num_nearest_neighbors) {
    summary.health.pose_covariance = P_.block<6, 6>(0, 0);
    return summary;
  }

  const size_t num_pts = deskewed_cloud.Size();
  const int dim = state_.TangentDim();
  const bool estimate_ext =
      config_.estimate_lidar_extrinsics && !state_.lidar_extrinsics.empty();

  // Map sensor_id -> tangent offset for online extrinsics (if enabled)
  std::map<uint16_t, int> ext_offset_map;
  std::map<uint16_t, common::Pose3d> initial_ext_map = state_.lidar_extrinsics;
  if (estimate_ext) {
    int offset = IeskfState::kCoreDim;
    for (const auto& [sid, ext] : state_.lidar_extrinsics) {
      (void)ext;
      ext_offset_map[sid] = offset;
      offset += 6;
    }
  }

  const IeskfState x_hat = state_;
  Eigen::MatrixXd P_hat = 0.5 * (P_ + P_.transpose());
  // Ensure strict SPD prior via tiny diagonal floor before LDLT
  for (int d = 0; d < dim; ++d) {
    if (P_hat(d, d) < kMinVarianceGuard) {
      P_hat(d, d) = kMinVarianceGuard;
    }
  }
  Eigen::LDLT<Eigen::MatrixXd> ldlt_prior(P_hat);
  if (ldlt_prior.info() != Eigen::Success) {
    P_hat += Eigen::MatrixXd::Identity(dim, dim) * 1e-8;
    ldlt_prior.compute(P_hat);
  }
  const Eigen::MatrixXd P_hat_inv =
      ldlt_prior.solve(Eigen::MatrixXd::Identity(dim, dim));

  IeskfState x_kappa = x_hat;
  std::vector<CachedPlaneAssoc> plane_cache(num_pts);
  IeskfState last_assoc_state = x_hat;

  const double plane_var = config_.plane_model_sigma_m * config_.plane_model_sigma_m;
  const double uniform_var =
      std::max(kMinVarianceGuard, config_.uniform_point_sigma_m * config_.uniform_point_sigma_m);

  Eigen::MatrixXd final_Lambda_post = P_hat_inv;
  DegeneracyAnalysis final_degen_analysis;

  const int max_iters = std::max(1, config_.max_iterations);
  for (int iter = 0; iter < max_iters; ++iter) {
    summary.iterations_used = iter + 1;

    const Eigen::Matrix3d R_kappa = x_kappa.R_W_I.toRotationMatrix();
    const Eigen::Matrix3d R_kappa_T = R_kappa.transpose();
    const Eigen::Vector3d p_kappa = x_kappa.p_W_I;

    // Decide whether KNN + plane fitting must run on this iteration
    bool need_reassoc = (iter == 0);
    if (!need_reassoc) {
      const double rot_step =
          common::LogSO3(last_assoc_state.R_W_I.conjugate() * x_kappa.R_W_I).norm();
      const double trans_step = (x_kappa.p_W_I - last_assoc_state.p_W_I).norm();
      if (rot_step > config_.reassoc_rotation_thresh_rad ||
          trans_step > config_.reassoc_translation_thresh_m) {
        need_reassoc = true;
      }
      if (!need_reassoc && estimate_ext) {
        for (const auto& [sid, ext] : x_kappa.lidar_extrinsics) {
          const auto prev_it = last_assoc_state.lidar_extrinsics.find(sid);
          if (prev_it != last_assoc_state.lidar_extrinsics.end()) {
            const double erot =
                common::LogSO3(prev_it->second.rotation.conjugate() * ext.rotation).norm();
            const double etrans = (ext.translation - prev_it->second.translation).norm();
            if (erot > config_.reassoc_rotation_thresh_rad ||
                etrans > config_.reassoc_translation_thresh_m) {
              need_reassoc = true;
              break;
            }
          }
        }
      }
    }

    if (need_reassoc) {
      last_assoc_state = x_kappa;
      const auto assoc_point = [&](size_t idx) {
        const DeskewedPoint& pt = deskewed_cloud.points[idx];
        Eigen::Vector3d p_imu = pt.position;
        if (estimate_ext) {
          const auto eit = x_kappa.lidar_extrinsics.find(pt.sensor_id);
          const auto init_it = initial_ext_map.find(pt.sensor_id);
          if (eit != x_kappa.lidar_extrinsics.end() && init_it != initial_ext_map.end()) {
            const Eigen::Vector3d p_l = pt.raw_lidar_point.cast<double>();
            const Eigen::Matrix3d R_end_i = pt.q_end_i.cast<double>().toRotationMatrix();
            p_imu += R_end_i * ((eit->second * p_l) - (init_it->second * p_l));
          }
        }
        const Eigen::Vector3d p_W = R_kappa * p_imu + p_kappa;

        thread_local std::vector<Eigen::Vector3d> knn_buf;
        knn_buf.clear();
        spatial_map.FindKNearest(p_W, config_.num_nearest_neighbors,
                                 config_.max_neighbor_search_range_m, knn_buf, nullptr);

        CachedPlaneAssoc& assoc = plane_cache[idx];
        assoc.valid = FitPlaneToNeighbors(knn_buf, config_.planarity_threshold_m,
                                          config_.min_planar_second_eigenvalue,
                                          assoc.normal_W, assoc.centroid_W);
      };

#if OMNICARTO_HAS_TBB
      const size_t grain = std::max<size_t>(64, config_.parallel_grain_size);
      if (num_pts >= grain) {
        tbb::parallel_for(tbb::blocked_range<size_t>(0, num_pts, grain),
                          [&](const tbb::blocked_range<size_t>& r) {
                            for (size_t i = r.begin(); i != r.end(); ++i) {
                              assoc_point(i);
                            }
                          });
      } else {
        for (size_t i = 0; i < num_pts; ++i) {
          assoc_point(i);
        }
      }
#elif OMNICARTO_HAS_OPENMP
      const bool use_omp = (num_pts >= config_.parallel_grain_size);
#pragma omp parallel for schedule(static) if (use_omp)
      for (std::ptrdiff_t i = 0; i < static_cast<std::ptrdiff_t>(num_pts); ++i) {
        assoc_point(static_cast<size_t>(i));
      }
#else
      for (size_t i = 0; i < num_pts; ++i) {
        assoc_point(i);
      }
#endif
    }

    // Parallel accumulation of low-dimensional normal equations H_lidar (DxD) and g_lidar (Dx1)
    Eigen::MatrixXd H_lidar = Eigen::MatrixXd::Zero(dim, dim);
    Eigen::VectorXd g_lidar = Eigen::VectorXd::Zero(dim);
    size_t valid_count = 0;
    double abs_residual_sum = 0.0;

    if (!estimate_ext) {
      // Ultra-fast zero-heap-allocation 6x6 stack reduction for standard 18-DoF state!
      struct Pose6Accum {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        Eigen::Matrix<double, 6, 6> H6{Eigen::Matrix<double, 6, 6>::Zero()};
        Eigen::Matrix<double, 6, 1> g6{Eigen::Matrix<double, 6, 1>::Zero()};
        size_t count{0};
        double abs_res_sum{0.0};

        void Join(const Pose6Accum& other) noexcept {
          H6.noalias() += other.H6;
          g6.noalias() += other.g6;
          count += other.count;
          abs_res_sum += other.abs_res_sum;
        }
      };

      const auto eval_point_6d = [&](size_t idx, Pose6Accum& acc) noexcept {
        const CachedPlaneAssoc& assoc = plane_cache[idx];
        if (!assoc.valid) {
          return;
        }
        const DeskewedPoint& pt = deskewed_cloud.points[idx];
        const Eigen::Vector3d p_W = R_kappa * pt.position + p_kappa;
        const double residual = assoc.normal_W.dot(p_W - assoc.centroid_W);
        if (std::abs(residual) > config_.max_point_to_plane_residual_m) {
          return;
        }

        const Eigen::Vector3d n_imu = R_kappa_T * assoc.normal_W;
        double obs_var = uniform_var;
        if (config_.enable_point_level_weighting) {
          const double point_proj_var = n_imu.dot(pt.covariance * n_imu);
          obs_var = std::max(kMinVarianceGuard, point_proj_var + plane_var);
        }
        const double weight = 1.0 / obs_var;

        Eigen::Matrix<double, 6, 1> h6;
        h6.head<3>() = pt.position.cross(n_imu);
        h6.tail<3>() = assoc.normal_W;

        acc.H6.noalias() += weight * (h6 * h6.transpose());
        acc.g6.noalias() -= (weight * residual) * h6;
        ++acc.count;
        acc.abs_res_sum += std::abs(residual);
      };

      Pose6Accum total_acc;
#if OMNICARTO_HAS_TBB
      const size_t grain = std::max<size_t>(64, config_.parallel_grain_size);
      if (num_pts >= grain) {
        total_acc = tbb::parallel_reduce(
            tbb::blocked_range<size_t>(0, num_pts, grain), Pose6Accum{},
            [&](const tbb::blocked_range<size_t>& r, Pose6Accum local) {
              for (size_t i = r.begin(); i != r.end(); ++i) {
                eval_point_6d(i, local);
              }
              return local;
            },
            [](Pose6Accum a, const Pose6Accum& b) {
              a.Join(b);
              return a;
            });
      } else {
        for (size_t i = 0; i < num_pts; ++i) {
          eval_point_6d(i, total_acc);
        }
      }
#else
      for (size_t i = 0; i < num_pts; ++i) {
        eval_point_6d(i, total_acc);
      }
#endif
      H_lidar.block<6, 6>(0, 0) = total_acc.H6;
      g_lidar.head<6>() = total_acc.g6;
      valid_count = total_acc.count;
      abs_residual_sum = total_acc.abs_res_sum;
    } else {
      // Extended state with online LiDAR extrinsics: TBB parallel block-sparse reduction
      // with zero per-point heap allocations!
      struct ExtNormalAccum {
        Eigen::MatrixXd H;
        Eigen::VectorXd g;
        size_t count{0};
        double abs_res_sum{0.0};

        explicit ExtNormalAccum(int d)
            : H(Eigen::MatrixXd::Zero(d, d)), g(Eigen::VectorXd::Zero(d)) {}

        void Join(const ExtNormalAccum& other) {
          H.noalias() += other.H;
          g.noalias() += other.g;
          count += other.count;
          abs_res_sum += other.abs_res_sum;
        }
      };

      const auto eval_point_ext = [&](size_t idx, ExtNormalAccum& acc) {
        const CachedPlaneAssoc& assoc = plane_cache[idx];
        if (!assoc.valid) {
          return;
        }
        const DeskewedPoint& pt = deskewed_cloud.points[idx];
        Eigen::Vector3d p_imu = pt.position;
        const auto eit = x_kappa.lidar_extrinsics.find(pt.sensor_id);
        const auto init_it = initial_ext_map.find(pt.sensor_id);
        Eigen::Matrix3d R_end_i = Eigen::Matrix3d::Identity();
        if (eit != x_kappa.lidar_extrinsics.end() && init_it != initial_ext_map.end()) {
          const Eigen::Vector3d p_l = pt.raw_lidar_point.cast<double>();
          R_end_i = pt.q_end_i.cast<double>().toRotationMatrix();
          p_imu += R_end_i * ((eit->second * p_l) - (init_it->second * p_l));
        }

        const Eigen::Vector3d p_W = R_kappa * p_imu + p_kappa;
        const double residual = assoc.normal_W.dot(p_W - assoc.centroid_W);
        if (std::abs(residual) > config_.max_point_to_plane_residual_m) {
          return;
        }

        const Eigen::Vector3d n_imu = R_kappa_T * assoc.normal_W;
        double obs_var = uniform_var;
        if (config_.enable_point_level_weighting) {
          obs_var = std::max(kMinVarianceGuard, n_imu.dot(pt.covariance * n_imu) + plane_var);
        }
        const double weight = 1.0 / obs_var;

        Eigen::Matrix<double, 6, 1> h_pose;
        h_pose.head<3>() = p_imu.cross(n_imu);
        h_pose.tail<3>() = assoc.normal_W;

        acc.H.block<6, 6>(0, 0).noalias() += weight * (h_pose * h_pose.transpose());
        acc.g.segment<6>(0).noalias() -= (weight * residual) * h_pose;

        const auto off_it = ext_offset_map.find(pt.sensor_id);
        if (off_it != ext_offset_map.end() && eit != x_kappa.lidar_extrinsics.end()) {
          const int off = off_it->second;
          const Eigen::Vector3d p_l = pt.raw_lidar_point.cast<double>();
          const Eigen::Vector3d n_imu_ti = R_end_i.transpose() * n_imu;
          const Eigen::Vector3d n_lidar = eit->second.RotationMatrix().transpose() * n_imu_ti;

          Eigen::Matrix<double, 6, 1> h_ext;
          h_ext.head<3>() = p_l.cross(n_lidar);
          h_ext.tail<3>() = n_imu_ti;

          const Eigen::Matrix<double, 6, 6> cross_pe = weight * (h_pose * h_ext.transpose());
          acc.H.block<6, 6>(0, off).noalias() += cross_pe;
          acc.H.block<6, 6>(off, 0).noalias() += cross_pe.transpose();
          acc.H.block<6, 6>(off, off).noalias() += weight * (h_ext * h_ext.transpose());
          acc.g.segment<6>(off).noalias() -= (weight * residual) * h_ext;
        }

        ++acc.count;
        acc.abs_res_sum += std::abs(residual);
      };

      ExtNormalAccum total_ext_acc(dim);
#if OMNICARTO_HAS_TBB
      const size_t grain = std::max<size_t>(64, config_.parallel_grain_size);
      if (num_pts >= grain) {
        total_ext_acc = tbb::parallel_reduce(
            tbb::blocked_range<size_t>(0, num_pts, grain),
            ExtNormalAccum(dim),
            [&](const tbb::blocked_range<size_t>& r, ExtNormalAccum local) {
              for (size_t i = r.begin(); i != r.end(); ++i) {
                eval_point_ext(i, local);
              }
              return local;
            },
            [](ExtNormalAccum a, const ExtNormalAccum& b) {
              a.Join(b);
              return a;
            });
      } else {
        for (size_t i = 0; i < num_pts; ++i) {
          eval_point_ext(i, total_ext_acc);
        }
      }
#else
      for (size_t i = 0; i < num_pts; ++i) {
        eval_point_ext(i, total_ext_acc);
      }
#endif
      H_lidar = std::move(total_ext_acc.H);
      g_lidar = std::move(total_ext_acc.g);
      valid_count = total_ext_acc.count;
      abs_residual_sum = total_ext_acc.abs_res_sum;
    }

    summary.valid_correspondences = valid_count;
    summary.mean_abs_residual_m =
        (valid_count > 0) ? (abs_residual_sum / static_cast<double>(valid_count)) : 0.0;

    // Analyze Hessian degeneracy on unprojected LiDAR Fisher information H_lidar[0..5, 0..5]
    final_degen_analysis = degeneracy_detector_.Analyze(
        deskewed_cloud.reference_timestamp_ns, H_lidar.block<6, 6>(0, 0), valid_count);

    // Apply Zhang solution-space remapping to block spurious LiDAR forces in degenerate nullspace
    degeneracy_detector_.ApplySolutionRemapping(final_degen_analysis, H_lidar, g_lidar);

    // Form SPD MAP normal equations:
    //   (J_kappa^T * P_hat^{-1} * J_kappa + H_lidar) * delta_x
    //     = -J_kappa^T * P_hat^{-1} * (x_kappa (-) x_hat) + g_lidar
    const Eigen::MatrixXd J_kappa = ComputeBoxMinusJacobian(x_kappa, x_hat);
    const Eigen::VectorXd dx_prior = x_kappa.BoxMinus(x_hat);
    const Eigen::MatrixXd P_kappa_inv = J_kappa.transpose() * P_hat_inv * J_kappa;

    final_Lambda_post = 0.5 * (P_kappa_inv + P_kappa_inv.transpose()) + H_lidar;
    const Eigen::VectorXd rhs = -(J_kappa.transpose() * (P_hat_inv * dx_prior)) + g_lidar;

    Eigen::LDLT<Eigen::MatrixXd> ldlt_step(final_Lambda_post);
    if (ldlt_step.info() != Eigen::Success) {
      final_Lambda_post += Eigen::MatrixXd::Identity(dim, dim) * 1e-6;
      ldlt_step.compute(final_Lambda_post);
    }

    Eigen::VectorXd delta_x = ldlt_step.solve(rhs);

    // Explicitly clamp pose increments along degenerate eigenvectors as second-layer protection
    if (degeneracy_detector_.config().enable_solution_remapping) {
      if (final_degen_analysis.status.is_rotation_degenerate) {
        delta_x.segment<3>(0) =
            final_degen_analysis.rotation_well_projector * delta_x.segment<3>(0);
      }
      if (final_degen_analysis.status.is_translation_degenerate) {
        delta_x.segment<3>(3) =
            final_degen_analysis.translation_well_projector * delta_x.segment<3>(3);
      }
    }

    x_kappa = x_kappa.BoxPlus(delta_x);

    const double step_norm = delta_x.head<6>().norm();
    if (step_norm < config_.convergence_eps) {
      summary.converged = true;
      break;
    }
  }

  // Update state, timestamp, and posterior covariance via LDLT solve
  state_ = x_kappa;
  if (deskewed_cloud.reference_timestamp_ns > timestamp_ns_) {
    timestamp_ns_ = deskewed_cloud.reference_timestamp_ns;
  }

  Eigen::LDLT<Eigen::MatrixXd> ldlt_cov(final_Lambda_post);
  if (ldlt_cov.info() == Eigen::Success) {
    P_ = ldlt_cov.solve(Eigen::MatrixXd::Identity(dim, dim));
    P_ = 0.5 * (P_ + P_.transpose());
  }

  summary.health = final_degen_analysis.status;
  summary.health.pose_covariance =
      degeneracy_detector_.InflatePoseCovariance(P_.block<6, 6>(0, 0), final_degen_analysis);

  return summary;
}

VelocityUpdateResult GeneralizedIESKF::UpdateExternalVelocity(
    const Eigen::Vector3d& measured_vel_in_body,
    const Eigen::Matrix3d& vel_covariance,
    const common::Pose3d& T_imu_body,
    const Eigen::Vector3d& latest_imu_gyro_raw,
    double* out_mahalanobis_sq) {
  if (!initialized_ || !measured_vel_in_body.allFinite() || !vel_covariance.allFinite()) {
    return VelocityUpdateResult::kInvalidInput;
  }

  const int dim = state_.TangentDim();
  const Eigen::Matrix3d R_W_I = state_.R_W_I.toRotationMatrix();
  const Eigen::Matrix3d R_I_W = R_W_I.transpose();
  const Eigen::Matrix3d R_B_I = T_imu_body.RotationMatrix().transpose();
  const Eigen::Vector3d p_I_B = T_imu_body.translation;

  const Eigen::Vector3d v_I = R_I_W * state_.v_W_I;
  const Eigen::Vector3d omega_I = latest_imu_gyro_raw - state_.b_g;
  const Eigen::Vector3d pred_vel_B = R_B_I * (v_I + omega_I.cross(p_I_B));
  const Eigen::Vector3d innovation = measured_vel_in_body - pred_vel_B;

  Eigen::MatrixXd H_v = Eigen::MatrixXd::Zero(3, dim);
  H_v.block<3, 3>(0, 0) = R_B_I * common::Hat(v_I);
  H_v.block<3, 3>(0, 6) = R_B_I * R_I_W;
  H_v.block<3, 3>(0, 9) = R_B_I * common::Hat(p_I_B);

  Eigen::Matrix3d R_v = 0.5 * (vel_covariance + vel_covariance.transpose());
  for (int i = 0; i < 3; ++i) {
    if (R_v(i, i) < kMinVarianceGuard) {
      R_v(i, i) = kMinVarianceGuard;
    }
  }

  Eigen::Matrix3d S_v = H_v * P_ * H_v.transpose() + R_v;
  S_v = 0.5 * (S_v + S_v.transpose());

  Eigen::LDLT<Eigen::Matrix3d> ldlt_S(S_v);
  if (ldlt_S.info() != Eigen::Success || (ldlt_S.vectorD().array() <= 0.0).any()) {
    return VelocityUpdateResult::kInvalidInput;
  }

  const Eigen::Vector3d S_inv_r = ldlt_S.solve(innovation);
  const double mahalanobis_sq = innovation.dot(S_inv_r);
  if (out_mahalanobis_sq != nullptr) {
    *out_mahalanobis_sq = mahalanobis_sq;
  }

  // Wheel slip / kinematic outlier chi^2 gate
  if (config_.wheel_slip_chi2_threshold > 0.0 &&
      mahalanobis_sq > config_.wheel_slip_chi2_threshold) {
    ++wheel_slip_rejections_;
    return VelocityUpdateResult::kRejectedSlipChi2;
  }

  const Eigen::MatrixXd K_v = (ldlt_S.solve(H_v * P_)).transpose();
  const Eigen::VectorXd delta_x = K_v * innovation;
  state_ = state_.BoxPlus(delta_x);

  // Joseph-form covariance update preserves strict symmetry and positive-definiteness
  const Eigen::MatrixXd I_KH = Eigen::MatrixXd::Identity(dim, dim) - K_v * H_v;
  P_ = I_KH * P_ * I_KH.transpose() + K_v * R_v * K_v.transpose();
  P_ = 0.5 * (P_ + P_.transpose());

  return VelocityUpdateResult::kAccepted;
}

bool GeneralizedIESKF::UpdateNonHolonomicConstraint(
    const common::Pose3d& T_imu_body,
    const Eigen::Vector3d& latest_imu_gyro_raw) {
  if (!initialized_) {
    return false;
  }

  const int dim = state_.TangentDim();
  const Eigen::Matrix3d R_W_I = state_.R_W_I.toRotationMatrix();
  const Eigen::Matrix3d R_I_W = R_W_I.transpose();
  const Eigen::Matrix3d R_B_I = T_imu_body.RotationMatrix().transpose();
  const Eigen::Vector3d p_I_B = T_imu_body.translation;

  const Eigen::Vector3d v_I = R_I_W * state_.v_W_I;
  const Eigen::Vector3d omega_I = latest_imu_gyro_raw - state_.b_g;
  const Eigen::Vector3d pred_vel_B = R_B_I * (v_I + omega_I.cross(p_I_B));

  // Observe lateral (y) and vertical (z) body velocities == 0
  const Eigen::Vector2d innovation(-pred_vel_B.y(), -pred_vel_B.z());

  Eigen::MatrixXd H_full = Eigen::MatrixXd::Zero(3, dim);
  H_full.block<3, 3>(0, 0) = R_B_I * common::Hat(v_I);
  H_full.block<3, 3>(0, 6) = R_B_I * R_I_W;
  H_full.block<3, 3>(0, 9) = R_B_I * common::Hat(p_I_B);

  const Eigen::MatrixXd H_nhc = H_full.bottomRows<2>();
  Eigen::Matrix2d R_nhc = Eigen::Matrix2d::Zero();
  R_nhc(0, 0) = std::max(kMinVarianceGuard,
                         config_.nhc_lateral_vel_sigma_mps * config_.nhc_lateral_vel_sigma_mps);
  R_nhc(1, 1) = std::max(kMinVarianceGuard,
                         config_.nhc_vertical_vel_sigma_mps * config_.nhc_vertical_vel_sigma_mps);

  Eigen::Matrix2d S = H_nhc * P_ * H_nhc.transpose() + R_nhc;
  S = 0.5 * (S + S.transpose());
  Eigen::LDLT<Eigen::Matrix2d> ldlt_S(S);
  if (ldlt_S.info() != Eigen::Success) {
    return false;
  }

  const Eigen::MatrixXd K = (ldlt_S.solve(H_nhc * P_)).transpose();
  state_ = state_.BoxPlus(K * innovation);
  const Eigen::MatrixXd I_KH = Eigen::MatrixXd::Identity(dim, dim) - K * H_nhc;
  P_ = I_KH * P_ * I_KH.transpose() + K * R_nhc * K.transpose();
  P_ = 0.5 * (P_ + P_.transpose());
  return true;
}

bool GeneralizedIESKF::UpdateZVelocityDamping(double sigma_vz_mps) {
  const int dim = state_.TangentDim();
  if (!initialized_ || dim < IeskfState::kCoreDim ||
      !std::isfinite(sigma_vz_mps) || sigma_vz_mps <= 0.0) {
    return false;
  }

  // H_z is unit basis row e_8^T (observing v_W_I.z() == 0): avoid dynamic RowVectorXd allocation
  constexpr int kVzIdx = 8;
  const double R_z = std::max(kMinVarianceGuard, sigma_vz_mps * sigma_vz_mps);
  const double S_z = P_(kVzIdx, kVzIdx) + R_z;
  if (S_z <= kMinVarianceGuard) {
    return false;
  }

  const Eigen::VectorXd K_z = P_.col(kVzIdx) / S_z;
  const double innovation = -state_.v_W_I.z();
  state_ = state_.BoxPlus(K_z * innovation);

  Eigen::MatrixXd I_KH = Eigen::MatrixXd::Identity(dim, dim);
  I_KH.col(kVzIdx) -= K_z;
  P_ = I_KH * P_ * I_KH.transpose() + (K_z * K_z.transpose()) * R_z;
  P_ = 0.5 * (P_ + P_.transpose());
  return true;
}

}  // namespace frontend
}  // namespace omnicarto
