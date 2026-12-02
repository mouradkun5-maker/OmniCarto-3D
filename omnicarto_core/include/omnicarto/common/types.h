#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace omnicarto {
namespace common {

// -----------------------------------------------------------------------------
// Nanosecond Timestamp & Overflow-Safe Time Utilities
// -----------------------------------------------------------------------------
using Timestamp = int64_t;

inline constexpr Timestamp kInvalidTimestamp = std::numeric_limits<Timestamp>::min();
inline constexpr Timestamp kNanosecondsPerSecond = 1'000'000'000LL;
inline constexpr Timestamp kNanosecondsPerMillisecond = 1'000'000LL;
inline constexpr Timestamp kNanosecondsPerMicrosecond = 1'000LL;

inline constexpr double kSecondsPerNanosecond = 1e-9;
inline constexpr double kSmallAngleThreshold = 1e-4;
inline constexpr double kLogSmallSinThreshold = 1e-7;
inline constexpr double kMinQuaternionNorm = 1e-12;
inline constexpr double kPi = 3.141592653589793238462643383279502884;

inline Timestamp SecondsToTimestamp(double seconds) {
  if (!std::isfinite(seconds)) {
    return 0;
  }
  const double scaled = seconds * static_cast<double>(kNanosecondsPerSecond);
  const double max_ns = static_cast<double>(std::numeric_limits<Timestamp>::max()) - 1024.0;
  const double min_ns = static_cast<double>(std::numeric_limits<Timestamp>::min() + 1024);
  if (scaled >= max_ns) {
    return std::numeric_limits<Timestamp>::max();
  }
  if (scaled <= min_ns) {
    return std::numeric_limits<Timestamp>::min() + 1;
  }
  return static_cast<Timestamp>(std::llround(scaled));
}

inline constexpr double TimestampToSeconds(Timestamp timestamp_ns) {
  return static_cast<double>(timestamp_ns) * kSecondsPerNanosecond;
}

// Computes (t_end - t_start) in seconds without signed int64_t overflow UB
// and preserves sub-nanosecond precision even at large Unix epoch timestamps.
inline double SafeDurationSeconds(Timestamp t_start, Timestamp t_end) {
  const Timestamp sec_end = t_end / kNanosecondsPerSecond;
  const Timestamp rem_end = t_end % kNanosecondsPerSecond;
  const Timestamp sec_start = t_start / kNanosecondsPerSecond;
  const Timestamp rem_start = t_start % kNanosecondsPerSecond;
  return static_cast<double>(sec_end - sec_start) +
         static_cast<double>(rem_end - rem_start) * kSecondsPerNanosecond;
}

// Clamped addition of two int64_t timestamps without signed integer overflow UB.
inline Timestamp SafeAddTimestamp(Timestamp base_ns, Timestamp delta_ns) {
  constexpr Timestamp kMaxTs = std::numeric_limits<Timestamp>::max();
  constexpr Timestamp kMinTs = std::numeric_limits<Timestamp>::min() + 1;
  if (delta_ns > 0 && base_ns > kMaxTs - delta_ns) {
    return kMaxTs;
  }
  if (delta_ns < 0 && base_ns < kMinTs - delta_ns) {
    return kMinTs;
  }
  return base_ns + delta_ns;
}

// -----------------------------------------------------------------------------
// SO(3) Lie Algebra / Lie Group Operations (Strictly Euler-Angle-Free)
// -----------------------------------------------------------------------------

// Skew-symmetric operator [omega]_x : R^3 -> so(3)
inline Eigen::Matrix3d Hat(const Eigen::Vector3d& omega) {
  Eigen::Matrix3d skew;
  skew << 0.0, -omega.z(), omega.y(),
          omega.z(), 0.0, -omega.x(),
          -omega.y(), omega.x(), 0.0;
  return skew;
}

// Inverse skew-symmetric operator (. )^v : so(3) -> R^3
// Symmetrized extraction suppresses minor floating-point asymmetry.
inline Eigen::Vector3d Vee(const Eigen::Matrix3d& skew) {
  return 0.5 * Eigen::Vector3d(skew(2, 1) - skew(1, 2),
                               skew(0, 2) - skew(2, 0),
                               skew(1, 0) - skew(0, 1));
}

// Normalizes a quaternion safely, defending against zero or NaN norm.
inline Eigen::Quaterniond NormalizeQuaternionSafe(const Eigen::Quaterniond& q) {
  const double sq_norm = q.coeffs().squaredNorm();
  if (!std::isfinite(sq_norm) || sq_norm < (kMinQuaternionNorm * kMinQuaternionNorm)) {
    return Eigen::Quaterniond::Identity();
  }
  const double inv_norm = 1.0 / std::sqrt(sq_norm);
  Eigen::Quaterniond normalized;
  normalized.coeffs() = q.coeffs() * inv_norm;
  return normalized;
}

// Canonicalizes unit quaternion to the unique hemisphere on S^3 / {+-1}
// (including deterministic tie-breaking on the equator w == 0 for theta == pi).
inline Eigen::Quaterniond CanonicalizeQuaternion(const Eigen::Quaterniond& q_in) {
  Eigen::Quaterniond q = NormalizeQuaternionSafe(q_in);
  bool should_negate = false;
  if (q.w() < 0.0) {
    should_negate = true;
  } else if (q.w() == 0.0) {
    if (q.x() < 0.0 ||
        (q.x() == 0.0 && (q.y() < 0.0 || (q.y() == 0.0 && q.z() < 0.0)))) {
      should_negate = true;
    }
  }
  if (should_negate) {
    q.coeffs() = -q.coeffs();
  }
  return q;
}

// Exponential map Exp : R^3 (axis-angle vector) -> SO(3) (unit Eigen::Quaterniond).
// Uses 6th-order Taylor expansion for small angles to guarantee smoothness and avoid 0/0.
inline Eigen::Quaterniond ExpSO3(const Eigen::Vector3d& omega) {
  const double theta_sq = omega.squaredNorm();
  if (!std::isfinite(theta_sq)) {
    return Eigen::Quaterniond::Identity();
  }

  double real_part = 1.0;
  double imag_scale = 0.5;

  if (theta_sq < (kSmallAngleThreshold * kSmallAngleThreshold)) {
    const double theta_4 = theta_sq * theta_sq;
    const double theta_6 = theta_4 * theta_sq;
    real_part = 1.0 - (theta_sq / 8.0) + (theta_4 / 384.0) - (theta_6 / 46080.0);
    imag_scale = 0.5 * (1.0 - (theta_sq / 24.0) + (theta_4 / 1920.0) - (theta_6 / 322560.0));
  } else {
    const double theta = std::sqrt(theta_sq);
    const double half_theta = 0.5 * theta;
    real_part = std::cos(half_theta);
    imag_scale = std::sin(half_theta) / theta;
  }

  const Eigen::Vector3d imag_vec = imag_scale * omega;
  return NormalizeQuaternionSafe(
      Eigen::Quaterniond(real_part, imag_vec.x(), imag_vec.y(), imag_vec.z()));
}

// Exponential map Exp : R^3 -> SO(3) (3x3 Rotation Matrix via Rodrigues' formula).
inline Eigen::Matrix3d ExpSO3Matrix(const Eigen::Vector3d& omega) {
  const double theta_sq = omega.squaredNorm();
  if (!std::isfinite(theta_sq)) {
    return Eigen::Matrix3d::Identity();
  }

  double coeff_a = 1.0;
  double coeff_b = 0.5;
  if (theta_sq < (kSmallAngleThreshold * kSmallAngleThreshold)) {
    const double theta_4 = theta_sq * theta_sq;
    const double theta_6 = theta_4 * theta_sq;
    coeff_a = 1.0 - (theta_sq / 6.0) + (theta_4 / 120.0) - (theta_6 / 5040.0);
    coeff_b = 0.5 - (theta_sq / 24.0) + (theta_4 / 720.0) - (theta_6 / 40320.0);
  } else {
    const double theta = std::sqrt(theta_sq);
    coeff_a = std::sin(theta) / theta;
    coeff_b = (1.0 - std::cos(theta)) / theta_sq;
  }

  const Eigen::Matrix3d omega_hat = Hat(omega);
  return Eigen::Matrix3d::Identity() + coeff_a * omega_hat + coeff_b * (omega_hat * omega_hat);
}

// Logarithmic map Log : SO(3) (unit Eigen::Quaterniond) -> R^3 (axis-angle vector).
// Uses atan2(n, w) and small-angle Taylor series to preserve machine precision across [0, pi].
inline Eigen::Vector3d LogSO3(const Eigen::Quaterniond& q_raw) {
  const Eigen::Quaterniond q = CanonicalizeQuaternion(q_raw);
  const Eigen::Vector3d vec = q.vec();
  const double vec_norm = vec.norm();
  const double w = q.w();

  double scale = 2.0;
  if (vec_norm < kLogSmallSinThreshold) {
    // Since w^2 + vec_norm^2 == 1 and w >= 0, here w > 0.999999999999, so division by w is safe.
    const double x = vec_norm / w;
    const double x2 = x * x;
    const double x4 = x2 * x2;
    const double x6 = x4 * x2;
    scale = (2.0 / w) * (1.0 - (x2 / 3.0) + (x4 / 5.0) - (x6 / 7.0));
  } else {
    const double half_theta = std::atan2(vec_norm, w);
    scale = (2.0 * half_theta) / vec_norm;
  }

  return scale * vec;
}

// Logarithmic map Log : SO(3) (3x3 Rotation Matrix) -> R^3.
inline Eigen::Vector3d LogSO3(const Eigen::Matrix3d& rotation_matrix) {
  return LogSO3(Eigen::Quaterniond(rotation_matrix));
}

// Right Jacobian J_r(omega) of SO(3).
inline Eigen::Matrix3d RightJacobianSO3(const Eigen::Vector3d& omega) {
  const double theta_sq = omega.squaredNorm();
  const Eigen::Matrix3d omega_hat = Hat(omega);

  double c1 = 0.5;
  double c2 = 1.0 / 6.0;
  if (theta_sq < (kSmallAngleThreshold * kSmallAngleThreshold)) {
    const double theta_4 = theta_sq * theta_sq;
    c1 = 0.5 - (theta_sq / 24.0) + (theta_4 / 720.0);
    c2 = (1.0 / 6.0) - (theta_sq / 120.0) + (theta_4 / 5040.0);
  } else {
    const double theta = std::sqrt(theta_sq);
    c1 = (1.0 - std::cos(theta)) / theta_sq;
    c2 = (theta - std::sin(theta)) / (theta_sq * theta);
  }

  return Eigen::Matrix3d::Identity() - c1 * omega_hat + c2 * (omega_hat * omega_hat);
}

// Inverse Right Jacobian J_r^{-1}(omega) of SO(3).
inline Eigen::Matrix3d RightJacobianInvSO3(const Eigen::Vector3d& omega) {
  const double theta_sq = omega.squaredNorm();
  const Eigen::Matrix3d omega_hat = Hat(omega);

  double coeff = 1.0 / 12.0;
  if (theta_sq < (kSmallAngleThreshold * kSmallAngleThreshold)) {
    const double theta_4 = theta_sq * theta_sq;
    coeff = (1.0 / 12.0) + (theta_sq / 720.0) + (theta_4 / 30240.0);
  } else {
    const double theta = std::sqrt(theta_sq);
    const double half_theta = 0.5 * theta;
    const double sin_half = std::sin(half_theta);
    // Guard against theta approaching 2*pi
    if (std::abs(sin_half) < 1e-9) {
      return Eigen::Matrix3d::Identity() + 0.5 * omega_hat;
    }
    const double cot_half = std::cos(half_theta) / sin_half;
    coeff = (1.0 / theta_sq) - (cot_half / (2.0 * theta));
  }

  return Eigen::Matrix3d::Identity() + 0.5 * omega_hat + coeff * (omega_hat * omega_hat);
}

// Geodesic SLERP interpolation on SO(3) manifold:
// q(alpha) = q0 * Exp(alpha * Log(q0^{-1} * q1)), alpha in [0, 1].
// Handles antipodal double-cover (q ~ -q) and arbitrarily small angles without singularity.
inline Eigen::Quaterniond SlerpSO3(const Eigen::Quaterniond& q0_raw,
                                   const Eigen::Quaterniond& q1_raw,
                                   double alpha) {
  const Eigen::Quaterniond q0 = NormalizeQuaternionSafe(q0_raw);
  const Eigen::Quaterniond q1 = NormalizeQuaternionSafe(q1_raw);
  const double clamped_alpha = std::clamp(alpha, 0.0, 1.0);

  Eigen::Quaterniond q_rel = q0.conjugate() * q1;
  if (q_rel.w() < 0.0) {
    q_rel.coeffs() = -q_rel.coeffs();
  }
  const Eigen::Vector3d delta_rot = LogSO3(q_rel);
  return NormalizeQuaternionSafe(q0 * ExpSO3(clamped_alpha * delta_rot));
}

// -----------------------------------------------------------------------------
// Unified SE(3) Rigid Transform Struct (Pose3d / SE3d)
// Thread-safety: Thread-compatible (value type).
// -----------------------------------------------------------------------------
struct alignas(16) Pose3d {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};

  Pose3d() = default;

  Pose3d(const Eigen::Quaterniond& rot, const Eigen::Vector3d& trans)
      : rotation(NormalizeQuaternionSafe(rot)), translation(trans) {}

  Pose3d(const Eigen::Matrix3d& rot_matrix, const Eigen::Vector3d& trans)
      : rotation(NormalizeQuaternionSafe(Eigen::Quaterniond(rot_matrix))),
        translation(trans) {}

  explicit Pose3d(const Eigen::Matrix4d& matrix)
      : rotation(NormalizeQuaternionSafe(Eigen::Quaterniond(matrix.block<3, 3>(0, 0)))),
        translation(matrix.block<3, 1>(0, 3)) {}

  static Pose3d Identity() { return Pose3d(); }

  void Normalize() { rotation = NormalizeQuaternionSafe(rotation); }

  Eigen::Matrix3d RotationMatrix() const { return rotation.toRotationMatrix(); }

  Eigen::Matrix4d Matrix() const {
    Eigen::Matrix4d mat = Eigen::Matrix4d::Identity();
    mat.block<3, 3>(0, 0) = rotation.toRotationMatrix();
    mat.block<3, 1>(0, 3) = translation;
    return mat;
  }

  Pose3d Inverse() const {
    const Eigen::Quaterniond q_inv = rotation.conjugate();
    return Pose3d(q_inv, -(q_inv * translation));
  }

  Pose3d operator*(const Pose3d& rhs) const {
    return Pose3d(NormalizeQuaternionSafe(rotation * rhs.rotation),
                  rotation * rhs.translation + translation);
  }

  Eigen::Vector3d TransformPoint(const Eigen::Vector3d& point) const {
    return rotation * point + translation;
  }

  Eigen::Vector3d operator*(const Eigen::Vector3d& point) const {
    return TransformPoint(point);
  }

  Eigen::Vector3d RotateVector(const Eigen::Vector3d& vec) const {
    return rotation * vec;
  }

  bool IsApprox(const Pose3d& other, double tolerance = 1e-9) const {
    const Eigen::Vector3d rot_err = LogSO3(rotation.conjugate() * other.rotation);
    const Eigen::Vector3d trans_err = translation - other.translation;
    return (rot_err.norm() <= tolerance) && (trans_err.norm() <= tolerance);
  }
};

using SE3d = Pose3d;
using TangentVector6d = Eigen::Matrix<double, 6, 1>;

// Decoupled SO(3) x R^3 continuous-time pose interpolation (SLERP + linear translation).
inline Pose3d InterpolateSE3(const Pose3d& pose0, const Pose3d& pose1, double alpha) {
  const double t = std::clamp(alpha, 0.0, 1.0);
  return Pose3d(SlerpSO3(pose0.rotation, pose1.rotation, t),
                (1.0 - t) * pose0.translation + t * pose1.translation);
}

// Coupled SE(3) Exponential map: xi = [omega(3), v(3)]^T -> SE(3).
inline Pose3d ExpSE3(const TangentVector6d& xi) {
  const Eigen::Vector3d omega = xi.head<3>();
  const Eigen::Vector3d v = xi.tail<3>();
  const Eigen::Matrix3d left_jacobian = RightJacobianSO3(-omega);
  return Pose3d(ExpSO3(omega), left_jacobian * v);
}

// Coupled SE(3) Logarithmic map: SE(3) -> xi = [omega(3), v(3)]^T.
inline TangentVector6d LogSE3(const Pose3d& pose) {
  const Eigen::Vector3d omega = LogSO3(pose.rotation);
  const Eigen::Matrix3d left_jacobian_inv = RightJacobianInvSO3(-omega);
  TangentVector6d xi;
  xi.head<3>() = omega;
  xi.tail<3>() = left_jacobian_inv * pose.translation;
  return xi;
}

// Timestamped SE(3) pose sample (used in IMU trajectory propagation & deskewing).
struct alignas(16) StampedPose {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Timestamp timestamp_ns{0};
  Pose3d pose{};

  StampedPose() = default;
  StampedPose(Timestamp ts, const Pose3d& p) : timestamp_ns(ts), pose(p) {}
};

}  // namespace common

// Expose core mathematical and time primitives in top-level namespace omnicarto.
using common::ExpSE3;
using common::ExpSO3;
using common::ExpSO3Matrix;
using common::Hat;
using common::InterpolateSE3;
using common::LogSE3;
using common::LogSO3;
using common::Pose3d;
using common::SE3d;
using common::SlerpSO3;
using common::StampedPose;
using common::Timestamp;
using common::Vee;

}  // namespace omnicarto
