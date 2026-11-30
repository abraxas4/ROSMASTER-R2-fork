#!/bin/bash
# Load a saved Cartographer yaml/pgm map, start Nav2 + AMCL, and wait for
# RViz waypoint / Nav2 Goal clicks. Does not send goals or start patrol.
# Usage: start_saved_map_nav.sh [--rviz] [--publish-initial-pose] [map.yaml]
# Stop: Ctrl-C or bash scripts/stop_robot_stack.sh
# Clicking Nav2 Goal / waypoint mode in RViz will move the robot.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Same path/env defaults as start_patrol.sh / run_docker_env.sh / native_ros_setup.bash.
# Do not source run_docker_env.sh: it exits if no Foxy Docker image is present,
# and this stack runs natively (Humble).
USER_HOME="$(eval echo ~"$USER")"
export GIT_REPO_PATH="${GIT_REPO_PATH:-${USER_HOME}/ROSMASTER-R2-fork}"
export LIBRARY_WS_HOST="${LIBRARY_WS_HOST:-${USER_HOME}/yahboomcar_ros2_ws/software/library_ws}"
export NATIVE_WS_HOST="${NATIVE_WS_HOST:-${USER_HOME}/yahboomcar_ros2_ws/yahboomcar_ws}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-28}"
export ROBOT_TYPE="${ROBOT_TYPE:-r2}"
export RPLIDAR_TYPE="${RPLIDAR_TYPE:-4ROS}"
export CAMERA_TYPE="${CAMERA_TYPE:-astraplus}"
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"

NAV_PARAMS="${NAV_PARAMS:-$SCRIPT_DIR/params/r2_nav_saved_map.yaml}"
BAG_ROOT="${BAG_ROOT:-/data/bags}"
RECORD_STATE="${BAG_ROOT}/.recording"
DEFAULT_MAP_YAML="${USER_HOME}/maps/cartographer/20261130_091200.yaml"
NAV2_LOG="/tmp/saved_map_nav_nav2.log"
LOC_LOG="/tmp/saved_map_nav_loc.log"
BAG_LOG="/tmp/saved_map_nav_bag.log"
RVIZ_CONFIG="${NATIVE_WS_HOST}/src/yahboomcar_nav/rviz/nav.rviz"

START_RVIZ=0
PUBLISH_INITIAL_POSE=0
MAP_YAML=""

usage() {
  echo "Usage: $0 [--rviz] [--publish-initial-pose] [map.yaml]"
  echo "  Default map: active entry in ~/maps/registry.json, else ${DEFAULT_MAP_YAML}"
  echo "  --publish-initial-pose  seed AMCL at map origin via publish_initial_pose.py"
  echo "                          (default: set 2D Pose Estimate in RViz yourself)"
  echo "  --rviz                  start rviz2 with ${RVIZ_CONFIG}"
  echo "  Stop: Ctrl-C or bash ${SCRIPT_DIR}/stop_robot_stack.sh"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --rviz)
      START_RVIZ=1
      shift
      ;;
    --publish-initial-pose)
      PUBLISH_INITIAL_POSE=1
      shift
      ;;
    --help|-h)
      usage
      exit 0
      ;;
    --*)
      echo "오류: 알 수 없는 옵션: $1" >&2
      usage >&2
      exit 1
      ;;
    *)
      if [[ -n "$MAP_YAML" ]]; then
        echo "오류: 맵 yaml은 하나만 지정하세요." >&2
        usage >&2
        exit 1
      fi
      MAP_YAML="$1"
      shift
      ;;
  esac
done

echo "=== R2 저장된 맵 클릭 주행 (자동 순찰 없음) ==="

bash "$SCRIPT_DIR/stop_robot_stack.sh"

if [[ -z "$MAP_YAML" ]]; then
  if python3 "$SCRIPT_DIR/map_registry.py" continue >/tmp/saved_map_nav_registry.env 2>/tmp/saved_map_nav_registry.err; then
    # shellcheck disable=SC1091
    source /tmp/saved_map_nav_registry.env
    MAP_YAML="${ACTIVE_MAP_YAML:?}"
  elif [[ -f "$DEFAULT_MAP_YAML" ]]; then
    echo "레지스트리 active 맵이 없어 기본 맵을 씁니다: ${DEFAULT_MAP_YAML}"
    MAP_YAML="$DEFAULT_MAP_YAML"
  else
    echo "오류: 쓸 맵 yaml이 없습니다. 레지스트리와 ${DEFAULT_MAP_YAML} 를 확인하세요."
    if [[ -s /tmp/saved_map_nav_registry.err ]]; then
      cat /tmp/saved_map_nav_registry.err
    fi
    exit 1
  fi
fi

MAP_LABEL="${ACTIVE_MAP_NAME:-${ACTIVE_MAP_ID:-$(basename "$MAP_YAML" .yaml)}}"

if [[ ! -f "$MAP_YAML" ]]; then
  echo "오류: Nav2 맵 yaml이 없습니다: ${MAP_YAML}"
  exit 1
fi
if [[ ! -f "$NAV_PARAMS" ]]; then
  echo "오류: Nav2 설정 파일이 없습니다: ${NAV_PARAMS}"
  exit 1
fi

set +u
# shellcheck source=native_ros_setup.bash
source "$SCRIPT_DIR/native_ros_setup.bash"
set -u

touch /tmp/r2_serial_for_driver
sleep 0.4

wait_for_topic() {
  local topic="$1"
  local timeout="$2"
  local elapsed=0
  while (( elapsed < timeout )); do
    if ros2 topic list 2>/dev/null | grep -qx "$topic"; then
      return 0
    fi
    sleep 1
    elapsed=$((elapsed + 1))
  done
  return 1
}

wait_for_lifecycle_active() {
  local node="$1"
  local timeout="${2:-90}"
  local elapsed=0
  local state=""
  while (( elapsed < timeout )); do
    state="$(timeout 4 ros2 lifecycle get "${node}" 2>/dev/null \
      | grep -Eo 'unconfigured|inactive|active|finalized' | tail -1 || true)"
    if [[ "${state}" == "active" ]]; then
      echo "  ${node}: active"
      return 0
    fi
    if grep -q 'Managed nodes are active' "${NAV2_LOG}" 2>/dev/null; then
      echo "  ${node}: active (nav2 log)"
      return 0
    fi
    if grep -q 'Failed to bring up all requested nodes' "${NAV2_LOG}" 2>/dev/null; then
      echo "오류: Nav2가 켜지다 실패했습니다. ${NAV2_LOG} 를 보세요."
      return 1
    fi
    sleep 2
    elapsed=$((elapsed + 2))
  done
  echo "오류: ${node} 가 ${timeout}초 안에 켜지지 않았습니다 (state=${state:-unknown})"
  return 1
}

LOC_PID=""
NAV_PID=""
BAG_SCRIPT_PID=""
RVIZ_PID=""

cleanup() {
  echo ""
  echo "저장된 맵 주행 스택을 정지합니다..."
  if [[ -n "${BAG_SCRIPT_PID}" ]]; then
    kill -TERM "${BAG_SCRIPT_PID}" 2>/dev/null || true
    wait "${BAG_SCRIPT_PID}" 2>/dev/null || true
  fi
  kill "$LOC_PID" "$NAV_PID" "$RVIZ_PID" 2>/dev/null || true
  wait "$LOC_PID" "$NAV_PID" "$RVIZ_PID" 2>/dev/null || true
  bash "$SCRIPT_DIR/stop_robot_stack.sh"
}
trap cleanup EXIT INT TERM

echo "[1/4] Lidar + odom (${MAP_LABEL})..."
echo "  맵: ${MAP_YAML}"
echo "  파라미터: ${NAV_PARAMS}"
# 드라이버·라이다를 켭니다. 조이스틱이 잡혀 있으면 로봇이 움직일 수 있습니다.
ros2 launch "$SCRIPT_DIR/launch/patrol_managed.launch.py" > "${LOC_LOG}" 2>&1 &
LOC_PID=$!
if ! wait_for_topic /scan 25; then
  echo "오류: 라이다(/scan)가 안 올라왔습니다. ${LOC_LOG} 를 보세요."
  tail -20 "${LOC_LOG}" 2>/dev/null || true
  exit 1
fi
if ! wait_for_topic /odom 20; then
  echo "오류: 오돔(/odom)이 안 나옵니다. ${LOC_LOG} 를 보세요."
  tail -20 "${LOC_LOG}" 2>/dev/null || true
  exit 1
fi

echo "[2/4] Nav2 + AMCL frozen map (${MAP_YAML})..."
# 목표는 보내지 않습니다. RViz에서 클릭하기 전에는 주행하지 않습니다.
ros2 launch nav2_bringup bringup_launch.py \
  map:="${MAP_YAML}" \
  params_file:="${NAV_PARAMS}" \
  use_sim_time:=false > "${NAV2_LOG}" 2>&1 &
NAV_PID=$!
echo "Waiting for map_server + AMCL + Nav2 (up to 120s)..."
if ! wait_for_lifecycle_active /map_server 120; then
  tail -20 "${NAV2_LOG}" 2>/dev/null || true
  exit 1
fi
if ! wait_for_lifecycle_active /amcl 60; then
  tail -20 "${NAV2_LOG}" 2>/dev/null || true
  exit 1
fi
if ! wait_for_lifecycle_active /bt_navigator 60; then
  tail -20 "${NAV2_LOG}" 2>/dev/null || true
  exit 1
fi

if [[ "${PUBLISH_INITIAL_POSE}" -eq 1 ]]; then
  echo "[2b/4] AMCL 초기 자세를 맵 원점에 넣습니다 (매핑을 시작했던 자리에 로봇을 두세요)."
  if ! python3 "$SCRIPT_DIR/publish_initial_pose.py"; then
    echo "WARN: initial pose publish failed — set 2D Pose Estimate in RViz"
  fi
  sleep 2
else
  echo "[2b/4] 초기 자세는 넣지 않았습니다. RViz에서 2D Pose Estimate로 현재 위치를 찍어 주세요."
fi

echo "[3/4] 녹화 시작 (주행 전에 확인)..."
# record_mapping_bag.sh 는 cmd_vel/목표를 발행하지 않음. 백그라운드 시작은 그 스크립트가 지원함.
bash "$SCRIPT_DIR/record_mapping_bag.sh" > "${BAG_LOG}" 2>&1 &
BAG_SCRIPT_PID=$!

BAG_DIR=""
elapsed=0
while (( elapsed < 25 )); do
  if [[ ! -f "${RECORD_STATE}" ]]; then
    if ! kill -0 "${BAG_SCRIPT_PID}" 2>/dev/null; then
      echo "오류: 녹화가 시작되지 않았습니다. ${BAG_LOG} 를 보세요."
      tail -30 "${BAG_LOG}" 2>/dev/null || true
      exit 1
    fi
    sleep 1
    elapsed=$((elapsed + 1))
    continue
  fi
  rec_bag_dir="$(awk -F= '/^bag_dir=/{print $2}' "${RECORD_STATE}" | tail -1 || true)"
  rec_bag_pid="$(awk -F= '/^bag_pid=/{print $2}' "${RECORD_STATE}" | tail -1 || true)"
  if [[ -n "${rec_bag_dir}" && -n "${rec_bag_pid}" ]] \
      && kill -0 "${rec_bag_pid}" 2>/dev/null \
      && [[ -d "${rec_bag_dir}" ]]; then
    BAG_DIR="${rec_bag_dir}"
    break
  fi
  if ! kill -0 "${BAG_SCRIPT_PID}" 2>/dev/null; then
    echo "오류: 녹화가 시작되지 않았습니다. ${BAG_LOG} 를 보세요."
    tail -30 "${BAG_LOG}" 2>/dev/null || true
    exit 1
  fi
  sleep 1
  elapsed=$((elapsed + 1))
done

if [[ -z "${BAG_DIR}" ]]; then
  echo "오류: 25초 안에 녹화를 확인하지 못했습니다. ${BAG_LOG} 와 ${RECORD_STATE} 를 보세요."
  tail -30 "${BAG_LOG}" 2>/dev/null || true
  exit 1
fi
echo "녹화 확인: ${BAG_DIR}"
echo "  상태 파일: ${RECORD_STATE}"

if [[ "${START_RVIZ}" -eq 1 ]]; then
  if [[ ! -f "${RVIZ_CONFIG}" ]]; then
    echo "WARN: RViz 설정이 없습니다: ${RVIZ_CONFIG}"
  else
    echo "[4/4] RViz: ${RVIZ_CONFIG}"
    rviz2 -d "${RVIZ_CONFIG}" >/dev/null 2>&1 &
    RVIZ_PID=$!
  fi
else
  echo "[4/4] RViz는 시작하지 않았습니다. 같은 ROS_DOMAIN_ID=${ROS_DOMAIN_ID} 에서 예를 들어:"
  echo "  rviz2 -d ${RVIZ_CONFIG}"
  echo "  또는: ros2 launch yahboomcar_nav display_nav_launch.py"
fi

echo ""
echo "=============================================="
echo "  준비됨. 맵: ${MAP_YAML}"
echo "  녹화: ${BAG_DIR}"
echo "  RViz에서 2D Pose Estimate로 자세를 맞춘 뒤"
echo "  Navigation 2 패널 / Nav2 Goal 로 waypoint를 찍으면"
echo "  로봇이 움직입니다."
echo "  자동 순찰은 켜져 있지 않습니다."
echo "  정지: Ctrl-C 또는"
echo "        bash ${SCRIPT_DIR}/stop_robot_stack.sh"
echo "=============================================="
echo ""

# 목표를 보내지 않습니다. 런치가 살아 있는 동안 대기.
wait "$NAV_PID"
