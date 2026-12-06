#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROOT_DIR="$(cd "${SIM_DIR}/.." && pwd)"

FW_DIR="${ROOT_DIR}/HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8"
BRIDGE_DIR="${SIM_DIR}/fw_bridge"
OUT_DIR="${SIM_DIR}/build"
OUT_SO="${OUT_DIR}/libhrc_v5_fw.so"

mkdir -p "${OUT_DIR}"

g++ -std=gnu++17 -O2 -shared -fPIC -DRUN_ONLY_64K \
    -Wall -Wextra \
    -I"${BRIDGE_DIR}/mock_hal" \
    -I"${BRIDGE_DIR}" \
    -I"${FW_DIR}/include" \
    "${BRIDGE_DIR}/sim_hal_shim.cpp" \
    "${FW_DIR}/src/controller.cpp" \
    "${FW_DIR}/src/encoder.cpp" \
    "${FW_DIR}/src/line_sensor.cpp" \
    "${FW_DIR}/src/motor.cpp" \
    "${FW_DIR}/src/tof_sensor.cpp" \
    -o "${OUT_SO}" \
    -lm

echo "Built ${OUT_SO}"
