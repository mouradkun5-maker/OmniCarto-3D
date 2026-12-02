#include <cmath>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "omnicarto/common/timer.h"
#include "omnicarto/common/types.h"

namespace omnicarto {
namespace common {
namespace {

TEST(SO3ManifoldTest, HatAndVeeIdentities) {
  const Eigen::Vector3d omega(0.35, -1.25, 2.10);
  const Eigen::Vector3d vec(-0.80, 0.45, 1.15);

  const Eigen::Matrix3d skew = Hat(omega);
  EXPECT_NEAR((skew + skew.transpose()).cwiseAbs().maxCoeff(), 0.0, 1e-15);
  EXPECT_NEAR((Vee(skew) - omega).norm(), 0.0, 1e-15);
  EXPECT_NEAR((skew * vec - omega.cross(vec)).norm(), 0.0, 1e-14);
}

TEST(SO3ManifoldTest, ExpLogRoundTripAcrossSmallAndLargeAngles) {
  const std::vector<Eigen::Vector3d> axes = {
      Eigen::Vector3d::UnitX(),
      Eigen::Vector3d::UnitY(),
      Eigen::Vector3d::UnitZ(),
      Eigen::Vector3d(1.0, -2.0, 3.0).normalized(),
      Eigen::Vector3d(-0.5, -0.7, 0.2).normalized(),
  };

  // Span from exact zero, deep Taylor regime, Taylor switch boundary (1e-4), up to pi - 1e-6
  const std::vector<double> angles = {
      0.0,
      1e-15,
      1e-12,
      1e-9,
      1e-7,
      1e-5,
      kSmallAngleThreshold - 1e-7,
      kSmallAngleThreshold + 1e-7,
      1e-2,
      0.25,
      1.2,
      2.6,
      kPi - 1e-6,
  };

  for (const auto& axis : axes) {
    for (double angle : angles) {
      const Eigen::Vector3d omega = angle * axis;
      const Eigen::Quaterniond q = ExpSO3(omega);
      const Eigen::Matrix3d rot_mat = ExpSO3Matrix(omega);

      ASSERT_TRUE(q.coeffs().allFinite());
      EXPECT_NEAR(q.norm(), 1.0, 1e-14);
      EXPECT_NEAR((q.toRotationMatrix() - rot_mat).cwiseAbs().maxCoeff(), 0.0, 1e-14);

      const Eigen::Vector3d recovered_q = LogSO3(q);
      const Eigen::Vector3d recovered_mat = LogSO3(rot_mat);

      EXPECT_NEAR((recovered_q - omega).norm(), 0.0, 1e-13)
          << "Failed quaternion Exp/Log round-trip at angle=" << angle;
      EXPECT_NEAR((recovered_mat - omega).norm(), 0.0, 1e-12)
          << "Failed matrix Exp/Log round-trip at angle=" << angle;
    }
  }
}

TEST(SO3ManifoldTest, PiBoundaryAndDoubleCoverInvariance) {
  const std::vector<Eigen::Vector3d> unit_axes = {
      Eigen::Vector3d::UnitX(),
      Eigen::Vector3d(1.0, 1.0, 1.0).normalized(),
      Eigen::Vector3d(-0.3, 0.8, -0.5).normalized(),
  };

  for (const auto& axis : unit_axes) {
    const Eigen::Vector3d omega_pi = kPi * axis;
    const Eigen::Quaterniond q_pi = ExpSO3(omega_pi);
    const Eigen::Matrix3d R_pi = q_pi.toRotationMatrix();

    // At theta = pi, omega and -omega map to the identical SO(3) rotation
    const Eigen::Vector3d log_q = LogSO3(q_pi);
    EXPECT_NEAR(log_q.norm(), kPi, 1e-12);
    EXPECT_NEAR((ExpSO3Matrix(log_q) - R_pi).cwiseAbs().maxCoeff(), 0.0, 1e-12);

    // Double-cover invariance: q and -q must produce identical LogSO3 vectors
    Eigen::Quaterniond neg_q;
    neg_q.coeffs() = -q_pi.coeffs();
    EXPECT_NEAR((LogSO3(q_pi) - LogSO3(neg_q)).norm(), 0.0, 1e-14);
  }
}

TEST(SO3ManifoldTest, RightJacobianConsistencyWithFiniteDifferences) {
  const Eigen::Vector3d omega(0.4, -0.6, 0.3);
  const Eigen::Matrix3d jr = RightJacobianSO3(omega);
  const Eigen::Matrix3d jr_inv = RightJacobianInvSO3(omega);
  EXPECT_NEAR((jr * jr_inv - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff(), 0.0, 1e-13);

  // Small-angle Jacobian check
  const Eigen::Vector3d small_omega(1e-7, -2e-7, 1.5e-7);
  EXPECT_NEAR((RightJacobianSO3(small_omega) * RightJacobianInvSO3(small_omega) -
               Eigen::Matrix3d::Identity())
                  .cwiseAbs()
                  .maxCoeff(),
              0.0, 1e-15);

  // First-order perturbation: Log(Exp(w)^{-1} * Exp(w + dw)) approx J_r(w) * dw
  const Eigen::Vector3d dw(1e-7, -1.5e-7, 0.8e-7);
  const Eigen::Quaterniond q_base = ExpSO3(omega);
  const Eigen::Quaterniond q_pert = ExpSO3(omega + dw);
  const Eigen::Vector3d exact_delta = LogSO3(q_base.conjugate() * q_pert);
  const Eigen::Vector3d linear_delta = jr * dw;
  EXPECT_NEAR((exact_delta - linear_delta).norm(), 0.0, 1e-12);
}

TEST(SE3ManifoldTest, SlerpAndPoseInterpolation) {
  const Pose3d T0(ExpSO3(Eigen::Vector3d(0.1, -0.2, 0.3)), Eigen::Vector3d(1.0, 2.0, 3.0));
  const Eigen::Vector3d rel_rot(0.5, 0.4, -0.3);
  const Pose3d T1(T0.rotation * ExpSO3(rel_rot), Eigen::Vector3d(5.0, -2.0, 7.0));

  EXPECT_TRUE(InterpolateSE3(T0, T1, 0.0).IsApprox(T0, 1e-14));
  EXPECT_TRUE(InterpolateSE3(T0, T1, 1.0).IsApprox(T1, 1e-14));

  const Pose3d T_mid = InterpolateSE3(T0, T1, 0.25);
  const Eigen::Quaterniond expected_rot = T0.rotation * ExpSO3(0.25 * rel_rot);
  const Eigen::Vector3d expected_trans(2.0, 1.0, 4.0);
  EXPECT_TRUE(T_mid.IsApprox(Pose3d(expected_rot, expected_trans), 1e-13));

  // Verify shortest-path SLERP when q1 has negated antipodal hemisphere sign
  Eigen::Quaterniond q1_neg;
  q1_neg.coeffs() = -T1.rotation.coeffs();
  const Eigen::Quaterniond slerp_pos = SlerpSO3(T0.rotation, T1.rotation, 0.5);
  const Eigen::Quaterniond slerp_neg = SlerpSO3(T0.rotation, q1_neg, 0.5);
  EXPECT_NEAR(LogSO3(slerp_pos.conjugate() * slerp_neg).norm(), 0.0, 1e-14);

  // Coupled SE(3) Exp/Log round-trip and group inverse
  const Pose3d T_composed = T0 * T1;
  const Eigen::Vector3d p(0.7, -1.3, 2.2);
  EXPECT_NEAR(((T_composed * p) - (T0 * (T1 * p))).norm(), 0.0, 1e-13);
  EXPECT_TRUE((T0 * T0.Inverse()).IsApprox(Pose3d::Identity(), 1e-14));

  TangentVector6d xi;
  xi << 1e-8, -2e-8, 3e-8, 1.5, -0.5, 0.25;
  EXPECT_NEAR((LogSE3(ExpSE3(xi)) - xi).norm(), 0.0, 1e-13);
}

TEST(TimestampSafetyTest, OverflowSafeDurationAndAddition) {
  const Timestamp epoch_start = 1'796'000'000'000'000'000LL;
  const Timestamp epoch_end = epoch_start + 50'000'000LL;  // +50 ms
  EXPECT_NEAR(SafeDurationSeconds(epoch_start, epoch_end), 0.05, 1e-12);

  // Extreme int64_t saturation without UB
  const Timestamp near_max = std::numeric_limits<Timestamp>::max() - 10;
  EXPECT_EQ(SafeAddTimestamp(near_max, 100), std::numeric_limits<Timestamp>::max());
}

TEST(TimerCollectorTest, MeanP95MaxAndScopedTimer) {
  TimerCollector collector;

  // Empty summary must not divide by zero
  const TimerSummary empty = collector.GetSummary("nonexistent");
  EXPECT_EQ(empty.count, 0u);
  EXPECT_DOUBLE_EQ(empty.mean_ms, 0.0);
  EXPECT_DOUBLE_EQ(empty.p95_ms, 0.0);
  EXPECT_DOUBLE_EQ(empty.max_ms, 0.0);

  // Record deterministic 1.0, 2.0, ..., 100.0 ms
  for (int i = 1; i <= 100; ++i) {
    collector.Record("ieskf_step", static_cast<double>(i));
  }

  const TimerSummary stats = collector.GetSummary("ieskf_step");
  EXPECT_EQ(stats.count, 100u);
  EXPECT_NEAR(stats.mean_ms, 50.5, 1e-9);
  // Continuous percentile at rank 0.95 * 99 = 94.05 -> value 95.05
  EXPECT_NEAR(stats.p95_ms, 95.05, 1e-9);
  EXPECT_NEAR(stats.max_ms, 100.0, 1e-9);
  EXPECT_NEAR(stats.min_ms, 1.0, 1e-9);

  // Verify RAII ScopedTimer records positive duration automatically
  {
    ScopedTimer timer(collector, "raii_sleep");
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  const TimerSummary raii_stats = collector.GetSummary("raii_sleep");
  EXPECT_EQ(raii_stats.count, 1u);
  EXPECT_GT(raii_stats.mean_ms, 0.5);

  const std::string report = collector.FormatReport();
  EXPECT_NE(report.find("ieskf_step"), std::string::npos);
  EXPECT_NE(report.find("P95(ms)"), std::string::npos);
}

}  // namespace
}  // namespace common
}  // namespace omnicarto
