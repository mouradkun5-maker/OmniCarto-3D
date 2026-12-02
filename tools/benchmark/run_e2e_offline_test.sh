#!/usr/bin/env bash
# ==============================================================================
# OmniCarto-3D End-to-End Offline Rosbag2 Integration Test
# Pipeline:
#   1. Generate miniature synthetic multi-sensor rosbag2 + ground_truth.tum
#   2. Run `offline_runner --mode mapping` -> export `.omap`, `.pcd`, `mapping.tum`
#   3. Inspect `.omap` via `omap_cli info`
#   4. Run `offline_runner --mode localization --input-omap` -> export `loc.tum`
#   5. Verify both Mapping & Pure-Localization APE RMSE < 5 cm vs ground_truth.tum!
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

TMP_WORK="$(mktemp -d /tmp/omnicarto_e2e_bag.XXXXXX)"
trap 'rm -rf "${TMP_WORK}"' EXIT

BAG_DIR="${TMP_WORK}/synth_bag"
CFG_YAML="${TMP_WORK}/synth_config.yaml"
GT_TUM="${TMP_WORK}/ground_truth.tum"
MAP_OMAP="${TMP_WORK}/warehouse_map.omap"
MAP_PCD="${TMP_WORK}/warehouse_map.pcd"
MAP_TUM="${TMP_WORK}/mapping_traj.tum"
LOC_TUM="${TMP_WORK}/localization_traj.tum"

GEN_BIN="${WS_DIR}/install/omnicarto_ros2/lib/omnicarto_ros2/generate_synthetic_bag"
RUNNER_BIN="${WS_DIR}/install/omnicarto_ros2/lib/omnicarto_ros2/offline_runner"
OMAP_CLI_BIN="${WS_DIR}/install/omnicarto_core/bin/omap_cli"

echo "=== [1/5] Generating synthetic multi-sensor rosbag2 ==="
"${GEN_BIN}" "${BAG_DIR}" "${CFG_YAML}" "${GT_TUM}" 3.0

echo "=== [2/5] Running offline_runner in full-speed MAPPING mode ==="
"${RUNNER_BIN}" \
  --bag "${BAG_DIR}" \
  --config "${CFG_YAML}" \
  --mode mapping \
  --output-omap "${MAP_OMAP}" \
  --output-pcd "${MAP_PCD}" \
  --output-tum "${MAP_TUM}"

echo "=== [3/5] Inspecting exported .omap with omap_cli ==="
"${OMAP_CLI_BIN}" info "${MAP_OMAP}"

echo "=== [4/5] Running offline_runner in PURE_LOCALIZATION mode ==="
"${RUNNER_BIN}" \
  --bag "${BAG_DIR}" \
  --config "${CFG_YAML}" \
  --mode localization \
  --input-omap "${MAP_OMAP}" \
  --output-tum "${LOC_TUM}"

echo "=== [5/5] Evaluating TUM Trajectory APE RMSE vs Ground Truth ==="
python3 - "${GT_TUM}" "${MAP_TUM}" "${LOC_TUM}" <<'PYEOF'
import math
import sys

def load_tum(path):
    rows = {}
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = [float(x) for x in line.split()]
            t_key = round(parts[0], 4)
            rows[t_key] = (parts[1], parts[2], parts[3])
    return rows

def compute_rmse(gt, est, skip_first=5):
    keys = sorted(k for k in est.keys() if k in gt)
    if len(keys) > skip_first + 5:
        keys = keys[skip_first:]
    assert len(keys) >= 10, f"Too few matched timestamps: {len(keys)}"
    sq_sum = 0.0
    max_err = 0.0
    for k in keys:
        dx = est[k][0] - gt[k][0]
        dy = est[k][1] - gt[k][1]
        dz = est[k][2] - gt[k][2]
        err = math.sqrt(dx * dx + dy * dy + dz * dz)
        sq_sum += err * err
        max_err = max(max_err, err)
    return math.sqrt(sq_sum / len(keys)), max_err, len(keys)

gt = load_tum(sys.argv[1])
map_est = load_tum(sys.argv[2])
loc_est = load_tum(sys.argv[3])

map_rmse, map_max, map_n = compute_rmse(gt, map_est, skip_first=2)
loc_rmse, loc_max, loc_n = compute_rmse(gt, loc_est, skip_first=5)

print(f"  Mapping APE RMSE          : {map_rmse:.4f} m (max {map_max:.4f} m, N={map_n})")
print(f"  Pure Localization APE RMSE: {loc_rmse:.4f} m (max {loc_max:.4f} m, N={loc_n})")

assert map_rmse < 0.05, f"Mapping RMSE {map_rmse:.4f} m exceeded 0.05 m!"
assert loc_rmse < 0.05, f"Pure Localization RMSE {loc_rmse:.4f} m exceeded 0.05 m!"
print("=== [PASS] End-to-End Offline Mapping + .omap + Pure Localization Verified (< 5 cm)! ===")
PYEOF
