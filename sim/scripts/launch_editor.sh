#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
REPO_ROOT="$(cd "${SIM_DIR}/.." && pwd)"
VENV_PY="${SIM_DIR}/.venv/bin/python"

if [[ ! -x "${VENV_PY}" ]]; then
  echo "Error: ${VENV_PY} not found. Run: python3 -m venv sim/.venv && sim/.venv/bin/pip install -r sim/requirements.txt" >&2
  exit 1
fi

export PYTHONPATH="${REPO_ROOT}:${PYTHONPATH:-}"
exec "${VENV_PY}" -m uvicorn sim.editor_web.server:app --host 127.0.0.1 --port 8766 "$@"
