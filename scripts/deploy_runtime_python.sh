#!/bin/bash
# Copy the two Python nodes that changed on 2026-12-08 from this repo into the runtime workspace
# the robot actually runs (~/yahboomcar_ros2_ws/yahboomcar_ws, outside git): src and install.
#   yahboomcar_ctrl/yahboom_joy_R2.py          r2_cmd_vel_topic / r2_standard_twist parameters
#   yahboomcar_bringup/Ackman_driver_R2.py     gate_enable parameter
# Both keep their old behaviour with default parameters, so the legacy stack is unchanged.
# A backup *.bak_<time> is written next to every replaced file. Run on the R2, stack stopped.
# Usage: bash scripts/deploy_runtime_python.sh [--dry-run]
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_SRC="${SCRIPT_DIR}/../code/yahboomcar_ros2_ws/src"
RUNTIME_WS="${NATIVE_WS_HOST:-${HOME}/yahboomcar_ros2_ws/yahboomcar_ws}"
PYVER="${PYVER:-python3.10}"
TS="$(date +%Y%m%d_%H%M%S)"
DRY=0
[[ "${1:-}" == "--dry-run" ]] && DRY=1

FILES=(
  "yahboomcar_ctrl/yahboomcar_ctrl/yahboom_joy_R2.py"
  "yahboomcar_bringup/yahboomcar_bringup/Ackman_driver_R2.py"
)

for rel in "${FILES[@]}"; do
  pkg="${rel%%/*}"
  mod="${rel#*/}"
  src="${REPO_SRC}/${rel}"
  for dst in "${RUNTIME_WS}/src/${rel}" \
             "${RUNTIME_WS}/install/${pkg}/lib/${PYVER}/site-packages/${mod}"; do
    if [[ ! -f "${dst}" ]]; then
      echo "SKIP (없음): ${dst}"
      continue
    fi
    if cmp -s "${src}" "${dst}"; then
      echo "같음: ${dst}"
      continue
    fi
    echo "변경: ${dst}"
    diff -u "${dst}" "${src}" | head -40 || true
    if [[ "${DRY}" -eq 0 ]]; then
      cp -p "${dst}" "${dst}.bak_${TS}"
      cp "${src}" "${dst}"
      echo "  복사함 (백업 ${dst}.bak_${TS})"
    fi
  done
done
[[ "${DRY}" -eq 1 ]] && echo "--dry-run: 아무것도 복사하지 않았습니다."
echo "완료. 되돌리기: 각 .bak_${TS} 파일을 원래 이름으로 복사"
