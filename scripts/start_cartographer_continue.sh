#!/bin/bash
# Continue mapping on top of an existing Cartographer map (pbstream) + RViz.
# Usage: start_cartographer_continue.sh [map.pbstream]   (default: newest in ~/maps/cartographer)
# Stop with the "R2 매핑 중지" icon (stop_robot_stack.sh): it writes a NEW pbstream/pgm/yaml,
# so the next run of this script continues from that one.
set -uo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LIBRARY_WS_HOST="${LIBRARY_WS_HOST:-$HOME/yahboomcar_ros2_ws/software/library_ws}"
export NATIVE_WS_HOST="${NATIVE_WS_HOST:-$HOME/yahboomcar_ros2_ws/yahboomcar_ws}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-28}"
export ROBOT_TYPE="${ROBOT_TYPE:-r2}"
export RPLIDAR_TYPE="${RPLIDAR_TYPE:-4ROS}"

PB="${1:-$(ls -1t "$HOME"/maps/cartographer/*.pbstream 2>/dev/null | head -1)}"
if [[ -z "$PB" || ! -f "$PB" ]]; then
  echo "이어 그릴 맵(.pbstream)이 없습니다. 'R2 Map' 아이콘으로 새 맵을 만드세요."
  exit 1
fi

bash "$SCRIPT_DIR/stop_robot_stack.sh"
pkill -x rviz2 2>/dev/null || true
set +u
source "$SCRIPT_DIR/native_ros_setup.bash"
set -u

echo "=== R2 Cartographer: 기존 맵에 이어서 그리기 ==="
echo "맵: $PB"
echo "로봇을 그 맵을 처음 만들 때 출발한 자리 근처에 두고 시작하면 기존 맵과 잘 이어집니다."
echo "조이스틱: 활성화 버튼(9번, START 아님 - START는 부저) 한 번 누른 뒤 왼쪽 스틱. 기어 버튼으로 1/4 -> 1/2 -> 3/4 -> 1."
echo "정지/저장: 'R2 매핑 중지' 아이콘"
echo ""

on_stop() {
  trap - EXIT INT TERM
  bash "$SCRIPT_DIR/stop_robot_stack.sh"
}
trap on_stop EXIT INT TERM
touch /tmp/r2_serial_for_driver
sleep 0.4

(sleep 6; exec rviz2 -d "$NATIVE_WS_HOST/src/yahboomcar_nav/rviz/map.rviz" >/dev/null 2>&1) &

ros2 launch "$SCRIPT_DIR/launch/cartographer_managed.launch.py" \
  load_state_filename:="$PB" \
  load_frozen_state:=false \
  start_trajectory_with_default_topics:=true
