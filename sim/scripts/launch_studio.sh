#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
REPO_ROOT="$(cd "${SIM_DIR}/.." && pwd)"
VENV_PY="${SIM_DIR}/.venv/bin/python"
STUDIO_BIN="${SIM_DIR}/.venv/bin/mujoco-studio"
STUDIOD_PY="/home/fuchs/.gemini/config/plugins/robotics/skills/mujoco-studio-sidecar/scripts/studiod.py"

if [[ ! -x "${VENV_PY}" ]]; then
  echo "Error: ${VENV_PY} not found. Run: python3 -m venv sim/.venv && sim/.venv/bin/pip install -r sim/requirements.txt" >&2
  exit 1
fi

export PYTHONPATH="${REPO_ROOT}:${SIM_DIR}/studio_app:${PYTHONPATH:-}"
export MUJOCO_GL="${MUJOCO_GL:-egl}"

if [[ -f "${STUDIOD_PY}" ]]; then
  exec "${VENV_PY}" "${STUDIOD_PY}" \
    --workspace_dir="${SIM_DIR}/studio_app" \
    --no-scaffold \
    "$@"
fi

exec "${STUDIO_BIN}" \
  --plugins "${SIM_DIR}/studio_app/sim_plugin.py,${SIM_DIR}/studio_app/viewer_plugin.py" \
  --gfx web \
  --port 8080 \
  "$@"
