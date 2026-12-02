#!/usr/bin/env bash
# ==============================================================================
# OmniCarto Studio One-Click Single-Port Launcher
# Usage:
#   ./omnicarto_web/run_studio.sh [--port 8080] [--host 0.0.0.0] [--data-roots dir1:dir2] [--mock|--offline]
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BACKEND_DIR="${SCRIPT_DIR}/backend"

HOST="0.0.0.0"
PORT="8080"
DATA_ROOTS=""
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --host)
      HOST="$2"
      shift 2
      ;;
    --port)
      PORT="$2"
      shift 2
      ;;
    --data-roots)
      DATA_ROOTS="$2"
      shift 2
      ;;
    --mock|--offline)
      EXTRA_ARGS+=("$1")
      shift
      ;;
    -h|--help)
      echo "Usage: $0 [--host 0.0.0.0] [--port 8080] [--data-roots dir1:dir2] [--mock|--offline]"
      exit 0
      ;;
    *)
      echo "[run_studio] Unknown option: $1" >&2
      exit 1
      ;;
  esac
done

# Ensure ROS 2 & workspace shared libraries + Python packages are on PATH / LD_LIBRARY_PATH /
# AMENT_PREFIX_PATH / PYTHONPATH even when run_studio.sh is invoked from a fresh terminal.
for distro in humble jazzy iron; do
  if [[ -f "/opt/ros/${distro}/setup.bash" ]]; then
    set +u
    # shellcheck disable=SC1090
    source "/opt/ros/${distro}/setup.bash"
    set -u
    break
  fi
done
if [[ -f "${REPO_ROOT}/install/setup.bash" ]]; then
  set +u
  # shellcheck disable=SC1091
  source "${REPO_ROOT}/install/setup.bash"
  set -u
fi

# Smart Python interpreter probe avoiding Conda vs. ROS 2 system Python ABI conflicts:
#   Priority 1: Python that can import BOTH `rclpy` AND `fastapi` (enables LIVE_ROS2)
#   Priority 2: Python that can import `fastapi` + `uvicorn` (graceful OFFLINE / MOCK mode)
CANDIDATES=(
  "/usr/bin/python3"
  "$(command -v python3 || true)"
  "${HOME}/miniconda3/bin/python3"
  "${HOME}/anaconda3/bin/python3"
)

SELECTED_PYTHON=""
HAS_RCLPY="no"

for py in "${CANDIDATES[@]}"; do
  [[ -n "${py}" && -x "${py}" ]] || continue
  if "${py}" -c "import rclpy, fastapi, uvicorn" >/dev/null 2>&1; then
    SELECTED_PYTHON="${py}"
    HAS_RCLPY="yes"
    break
  fi
done

if [[ -z "${SELECTED_PYTHON}" ]]; then
  for py in "${CANDIDATES[@]}"; do
    [[ -n "${py}" && -x "${py}" ]] || continue
    if "${py}" -c "import fastapi, uvicorn" >/dev/null 2>&1; then
      SELECTED_PYTHON="${py}"
      break
    fi
  done
fi

if [[ -z "${SELECTED_PYTHON}" ]]; then
  echo "[run_studio] ERROR: No Python interpreter with fastapi + uvicorn found." >&2
  echo "  Install with: pip install -r ${BACKEND_DIR}/requirements.txt" >&2
  exit 1
fi

if [[ "${HAS_RCLPY}" == "yes" ]]; then
  echo "[run_studio] Selected ROS 2 compatible Python: ${SELECTED_PYTHON} (rclpy + fastapi OK)"
else
  echo "[run_studio] Selected Python: ${SELECTED_PYTHON} (fastapi OK, rclpy unavailable in this interpreter -> LIVE_ROS2 disabled, running in OFFLINE/MOCK mode)"
fi

if [[ -n "${DATA_ROOTS}" ]]; then
  export OMNICARTO_DATA_ROOTS="${DATA_ROOTS}"
fi

# Auto-build frontend SPA static bundle if missing and npm is available
if [[ ! -f "${BACKEND_DIR}/static/index.html" ]]; then
  echo "[run_studio] Frontend static bundle not found at ${BACKEND_DIR}/static/index.html."
  if command -v npm >/dev/null 2>&1 && [[ -d "${SCRIPT_DIR}/frontend/node_modules" ]]; then
    echo "[run_studio] Building production frontend bundle via 'npm run build' ..."
    (cd "${SCRIPT_DIR}/frontend" && npm run build)
  else
    echo "[run_studio] WARN: Run 'cd omnicarto_web/frontend && npm install && npm run build' to enable single-port UI hosting." >&2
  fi
fi

export PYTHONPATH="${BACKEND_DIR}${PYTHONPATH:+:${PYTHONPATH}}"
echo "[run_studio] Launching OmniCarto Studio on http://${HOST}:${PORT} ..."
exec "${SELECTED_PYTHON}" -m app.main --host "${HOST}" --port "${PORT}" "${EXTRA_ARGS[@]}"
