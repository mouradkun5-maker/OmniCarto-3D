#!/usr/bin/env bash
# ==============================================================================
# OmniCarto-3D Live ROS 2 LifecycleNode & Service Integration Test Runner
# ==============================================================================
set -eo pipefail

WS_DIR="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
INSTALL_SETUP="${WS_DIR}/install/setup.bash"

if [[ -f "/opt/ros/humble/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
if [[ -f "${INSTALL_SETUP}" ]]; then
  # shellcheck disable=SC1090
  source "${INSTALL_SETUP}"
fi

set -u

TMP_WORK="$(mktemp -d /tmp/omnicarto_lifecycle_e2e.XXXXXX)"
trap 'rm -rf "${TMP_WORK}"' EXIT

BAG_DIR="${TMP_WORK}/synth_bag"
CFG_YAML="${TMP_WORK}/synth_config.yaml"
GT_TUM="${TMP_WORK}/ground_truth.tum"

GEN_BIN="${WS_DIR}/install/omnicarto_ros2/lib/omnicarto_ros2/generate_synthetic_bag"
NODE_BIN="${WS_DIR}/install/omnicarto_ros2/lib/omnicarto_ros2/omnicarto_node"
TEST_PY="${WS_DIR}/install/omnicarto_ros2/lib/omnicarto_ros2/lifecycle_integration_test.py"

echo "=== [Prep] Generating 5.5s synthetic multi-sensor rosbag2 ==="
"${GEN_BIN}" "${BAG_DIR}" "${CFG_YAML}" "${GT_TUM}" 5.5

export ROS_DOMAIN_ID=89
/usr/bin/python3 "${TEST_PY}" \
  --node-bin "${NODE_BIN}" \
  --bag-dir "${BAG_DIR}" \
  --config-yaml "${CFG_YAML}" \
  --work-dir "${TMP_WORK}"
