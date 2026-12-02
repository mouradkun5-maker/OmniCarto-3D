#pragma once

#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>

#include "omnicarto/config/config_types.h"

namespace omnicarto {
namespace config {

struct ValidationIssue {
  std::string field_path;
  std::string message;
};

struct ValidationResult {
  std::vector<ValidationIssue> issues;

  bool ok() const noexcept { return issues.empty(); }

  void AddError(std::string field_path, std::string message) {
    issues.push_back(ValidationIssue{std::move(field_path), std::move(message)});
  }

  // Returns true if any reported issue matches `field_path` exactly or as a sub-field prefix.
  bool HasErrorOnField(std::string_view field_path) const;

  std::string FormatErrors() const;
};

// Validates physical, mathematical, and topological invariants of SystemConfig.
// Thread-safety: Thread-safe (stateless validator).
class ConfigValidator {
 public:
  static constexpr double kDefaultQuaternionNormTolerance = 1e-3;
  static constexpr double kMaxReasonableTimeOffsetSec = 10.0;
  static constexpr double kMaxCovarianceConditionNumber = 1e12;

  static ValidationResult Validate(
      const SystemConfig& config,
      double quaternion_norm_tolerance = kDefaultQuaternionNormTolerance);

  // Verifies that a square matrix is finite, symmetric, positive definite (LLT + eigenvalues > 0),
  // and well-conditioned.
  static bool CheckSymmetricPositiveDefinite(
      const Eigen::Ref<const Eigen::MatrixXd>& matrix,
      std::string* failure_reason = nullptr,
      double symmetry_rel_tol = 1e-8,
      double max_condition_number = kMaxCovarianceConditionNumber);

  static bool CheckUnitQuaternion(
      const Eigen::Quaterniond& q,
      double norm_tolerance,
      std::string* failure_reason = nullptr);
};

}  // namespace config
}  // namespace omnicarto
