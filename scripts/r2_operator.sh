#!/bin/bash
# 2026-12-17: R2 operator app (code/yahboomcar_ros2_ws/src/r2_operator_gui). Desktop icon "R2 운용".
# Buttons: 주행 시작 / 맵핑 jog 시작 (continue the active map) / 맵핑 jog 완료 (save -> drive on it) / 정지.
# RViz keeps 2D Pose Estimate and 2D Goal Pose. Closing this window does not stop the robot stack.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GIT_REPO_PATH="${GIT_REPO_PATH:-$(cd "$SCRIPT_DIR/.." && pwd)}"
export LIBRARY_WS_HOST="${LIBRARY_WS_HOST:-$HOME/yahboomcar_ros2_ws/software/library_ws}"
export NATIVE_WS_HOST="${NATIVE_WS_HOST:-$HOME/yahboomcar_ros2_ws/yahboomcar_ws}"
LOG="${NAV_LOG_DIR:-$HOME/r2_exports/nav_logs}/operator_app.log"
mkdir -p "$(dirname "$LOG")"
# shellcheck source=native_ros_setup.bash
source "$SCRIPT_DIR/native_ros_setup.bash"
echo "$(date '+%F %T') start r2_operator_gui" >> "$LOG"
exec ros2 run r2_operator_gui r2_operator_gui >> "$LOG" 2>&1
