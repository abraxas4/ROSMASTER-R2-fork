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
NAV_LOG_DIR="${NAV_LOG_DIR:-${USER_HOME}/r2_exports/nav_logs}"
NAV2_LOG_LINK="/tmp/saved_map_nav_nav2.log"
# Per-run file is set in setup_nav_diagnostics after the previous stack stops.
NAV2_LOG=""
NAV_RUN_TS=""
LOC_LOG_LINK="/tmp/saved_map_nav_loc.log"
# Per-run file (~/r2_exports/nav_logs/loc_<time>.log) is set in setup_nav_diagnostics; the /tmp path links to it.
LOC_LOG=""
BAG_LOG="/tmp/saved_map_nav_bag.log"
# 2026-11-30: repo copy of yahboomcar nav.rviz with Frame Rate 1 (map check only; rviz2 used >1 core at 30 fps).
RVIZ_CONFIG="${RVIZ_CONFIG:-$SCRIPT_DIR/rviz/nav_saved_map.rviz}"

# 2026-12-08 standardisation switches (docs/R2_방향.html).
# 2026-12-11: defaults flipped to the standard stack (all four on). The pre-12-08 stack is
#   STD_CMD=0 CONTROLLER=rpp USE_CAMERA=0 DRIVER=python
#   STD_CMD=1          twist_mux + nav2_collision_monitor; one /cmd_vel publisher (twist_mux);
#                      driver scan gate off; slip halt via twist_mux lock /r2_halt;
#                      velocity_smoother/AMCL/global-scan values (params/r2_nav_overlay_std.yaml)
#   CONTROLLER=mppi    Nav2 MPPI (Ackermann) instead of RPP (params/r2_nav_overlay_mppi.yaml)
#   USE_CAMERA=1       Orbbec depth -> costmaps and collision_monitor
#   CAMERA_LAYER=nvblox local costmap camera layer: nvblox (default, GPU) or voxel (VoxelLayer, CPU)
#   DRIVER=ros2_control yahboom_r2_hardware + ackermann_steering_controller + EKF instead of
#                      Ackman_driver_R2.py (forces STD_CMD=1). STM32 firmware unchanged.
STD_CMD="${STD_CMD:-1}"
CONTROLLER="${CONTROLLER:-mppi}"
USE_CAMERA="${USE_CAMERA:-1}"
CAMERA_LAYER="${CAMERA_LAYER:-nvblox}"
DRIVER="${DRIVER:-ros2_control}"
case "${CONTROLLER}" in rpp|mppi) ;; *) echo "오류: CONTROLLER=rpp|mppi (${CONTROLLER})" >&2; exit 1;; esac
case "${CAMERA_LAYER}" in voxel|nvblox) ;; *) echo "오류: CAMERA_LAYER=voxel|nvblox (${CAMERA_LAYER})" >&2; exit 1;; esac
case "${DRIVER}" in python|ros2_control) ;; *) echo "오류: DRIVER=python|ros2_control (${DRIVER})" >&2; exit 1;; esac
if [[ "${DRIVER}" == "ros2_control" && "${STD_CMD}" != "1" ]]; then
  echo "DRIVER=ros2_control: STD_CMD=1 로 켭니다 (lock /r2_halt 와 표준 Twist 조이스틱이 필요)."
  STD_CMD=1
fi
# 2026-12-10 EKF params of the Python-driver stack (DRIVER=python only; ros2_control has its own EKF).
#   default            scripts/params/r2_ekf_python.yaml (copy of the installed ekf_x1_x3.yaml, see its header)
#   EKF_PARAMS=installed  installed Yahboom ekf_x1_x3.yaml (old behaviour)
#   EKF_PARAMS=/path.yaml any other file
EKF_PARAMS="${EKF_PARAMS:-$SCRIPT_DIR/params/r2_ekf_python.yaml}"
if [[ "${DRIVER}" != "python" ]]; then
  EKF_DESC="n/a (DRIVER=${DRIVER}: r2_bringup config/ekf.yaml)"
elif [[ "${EKF_PARAMS}" == "installed" ]]; then
  EKF_DESC="installed Yahboom ekf_x1_x3.yaml (EKF_PARAMS=installed)"
else
  if [[ ! -f "${EKF_PARAMS}" ]]; then
    echo "오류: EKF 설정 파일이 없습니다: ${EKF_PARAMS}" >&2
    exit 1
  fi
  EKF_DESC="${EKF_PARAMS}"
fi
BASE_NAV_PARAMS="${NAV_PARAMS}"
_b() { [[ "$1" == "1" ]] && echo true || echo false; }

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
  echo "  Env switches (default since 12-11 = standard stack, all on):"
  echo "    STD_CMD=1 CONTROLLER=mppi USE_CAMERA=1 DRIVER=ros2_control"
  echo "    old stack: STD_CMD=0 CONTROLLER=rpp USE_CAMERA=0 DRIVER=python"
  echo "  EKF_PARAMS=installed  old Yahboom ekf_x1_x3.yaml (default: params/r2_ekf_python.yaml, DRIVER=python)"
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

# 2027-01-02: record this start script PID so stop_robot_stack.sh can stop it even when it was
# started with a relative path (pgrep -f '/scripts/start_saved_map_nav.sh' misses "bash scripts/...").
# Written after the stop above, which would otherwise see this file.
START_PID_FILE=/tmp/r2_start_saved_map_nav.pid
echo "$$" > "${START_PID_FILE}"
echo "  시작 스크립트 pid $$ -> ${START_PID_FILE}"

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
    state="$(timeout --foreground 4 ros2 lifecycle get "${node}" 2>/dev/null \
      | grep -Eo 'unconfigured|inactive|active|finalized' | tail -1 || true)"
    if [[ "${state}" == "active" ]]; then
      echo "  ${node}: active"
      return 0
    fi
    # Per-node fallback. Do not treat localization's "Managed nodes are
    # active" as success for /bt_navigator (navigation activates later).
    node_short="${node#/}"
    if grep -q "Server ${node_short} connected with bond" "${NAV2_LOG}" 2>/dev/null; then
      echo "  ${node}: active (nav2 bond log)"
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

# Wait until /dev/myserial (and its resolved ttyUSB*) is not held by
# any process. The driver is not started yet, so any holder is foreign
# (typically battery_osd). Touch the flag first so battery_osd starts
# releasing the port.
wait_for_serial_handoff() {
  local timeout="${1:-10}"
  echo "시리얼 양도 대기: /dev/myserial 을 다른 프로세스가 놓는지 최대 ${timeout}초 확인합니다."
  touch /tmp/r2_serial_for_driver
  python3 - "$SCRIPT_DIR" "${timeout}" <<'PY'
import sys
import time

script_dir = sys.argv[1]
timeout = float(sys.argv[2])
sys.path.insert(0, script_dir)
import serial_owner_check as soc

device = soc.DEVICE_DEFAULT
deadline = time.monotonic() + timeout
last = None
while True:
    owners = soc.list_serial_owners(device)
    if not owners:
        desc = "none"
    else:
        desc = ", ".join(
            f"{o['pid']}:{o['comm']}(fd={o['fd']}->{o.get('fd_target', '')})"
            for o in owners
        )
    if desc != last:
        print(f"  시리얼 점유: {desc}", flush=True)
        last = desc
    if not owners:
        print("  시리얼 포트가 비었습니다. 드라이버를 시작합니다.", flush=True)
        sys.exit(0)
    if time.monotonic() >= deadline:
        print(
            f"오류: {timeout:.0f}초 안에 /dev/myserial 을 다른 프로세스가 놓지 않았습니다.",
            file=sys.stderr,
        )
        print(f"  점유 중인 프로세스: {desc}", file=sys.stderr)
        print(
            "  battery_osd가 포트를 안 놓은 상태이면 드라이버를 시작하지 않습니다.",
            file=sys.stderr,
        )
        print(
            f"  확인: python3 {script_dir}/serial_owner_check.py {device}",
            file=sys.stderr,
        )
        sys.exit(1)
    time.sleep(0.25)
PY
}

start_rviz_if_requested() {
  export DISPLAY="${DISPLAY:-:0}"
  export XAUTHORITY="${XAUTHORITY:-/run/user/1000/gdm/Xauthority}"
  if [[ "${START_RVIZ}" -ne 1 ]]; then
    echo "RViz는 --rviz 없이 시작하지 않았습니다. 같은 ROS_DOMAIN_ID=${ROS_DOMAIN_ID} 에서:"
    echo "  DISPLAY=${DISPLAY} rviz2 -d ${RVIZ_CONFIG}"
    return 0
  fi
  if [[ -n "${RVIZ_PID}" ]] && kill -0 "${RVIZ_PID}" 2>/dev/null; then
    return 0
  fi
  if [[ ! -f "${RVIZ_CONFIG}" ]]; then
    echo "WARN: RViz 설정이 없습니다: ${RVIZ_CONFIG}"
    return 0
  fi
  echo "RViz: ${RVIZ_CONFIG} (DISPLAY=${DISPLAY})"
  rviz2 -d "${RVIZ_CONFIG}" >/dev/null 2>&1 &
  RVIZ_PID=$!
  sleep 1
  if ! kill -0 "${RVIZ_PID}" 2>/dev/null; then
    echo "WARN: rviz2가 바로 종료되었습니다."
  fi
}

# Block until AMCL has an initial pose. No timeout — the user must click
# 2D Pose Estimate in RViz (or /initialpose is published another way).
# Success: map->odom TF, a /amcl_pose message, or a /initialpose message.
wait_for_initial_pose() {
  echo "[대기] RViz에서 2D Pose Estimate로 로봇 위치/방향을 찍으세요"
  python3 - <<'PY'
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

rclpy.init()
node = Node("saved_map_nav_wait_initial_pose")
buf = Buffer()
_listener = TransformListener(buf, node)
got = {"ok": False, "why": ""}


def _on_msg(_msg, why: str) -> None:
    got["ok"] = True
    got["why"] = why


qos = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
)
node.create_subscription(
    PoseWithCovarianceStamped, "/initialpose",
    lambda m: _on_msg(m, "/initialpose"), qos)
node.create_subscription(
    PoseWithCovarianceStamped, "/amcl_pose",
    lambda m: _on_msg(m, "/amcl_pose"), qos)

last = time.monotonic()
while rclpy.ok() and not got["ok"]:
    rclpy.spin_once(node, timeout_sec=0.25)
    try:
        if buf.can_transform("map", "odom", rclpy.time.Time()):
            got["ok"] = True
            got["why"] = "tf map->odom"
            break
    except Exception:
        pass
    now = time.monotonic()
    if now - last >= 30.0:
        print("[대기] RViz에서 2D Pose Estimate로 로봇 위치/방향을 찍으세요", flush=True)
        last = now

print(f"초기 자세 확인: {got['why']}", flush=True)
node.destroy_node()
rclpy.shutdown()
sys.exit(0)
PY
}

LOC_PID=""
NAV_PID=""
BAG_SCRIPT_PID=""
RVIZ_PID=""
CMD_CHAIN_PID=""

cleanup() {
  # 2027-01-02 (Claude review): clear traps so cleanup runs once (EXIT after INT/TERM ran it twice).
  trap - EXIT INT TERM
  echo ""
  echo "저장된 맵 주행 스택을 정지합니다..."
  # 2027-01-02 (Claude review fdca98f): stop FIRST, before waiting for the rosbag recording to close.
  # Previously the recording was stopped and waited for here, while Nav2 and the driver stayed alive.
  # stop_robot_stack.sh itself stops the recording (pkill record_mapping_bag.sh).
  _cl_t0=$(date +%s.%N)
  echo "CLEANUP $(date '+%Y-%m-%d %H:%M:%S.%3N %Z'): start; order = stop_robot_stack first, then recording kill/wait, then launch kill/wait (recording pid ${BAG_SCRIPT_PID:-none})"
  # 2027-01-02: run stop first, while the ros2 launch parent is still alive, so ros2_control_node
  # can finish its SIGINT shutdown (on_deactivate, on_shutdown) before the launch parent is killed.
  R2_STOP_FROM_CLEANUP=1 bash "$SCRIPT_DIR/stop_robot_stack.sh"
  echo "CLEANUP $(date '+%Y-%m-%d %H:%M:%S.%3N %Z'): stop_robot_stack returned, $(awk -v a="${_cl_t0}" -v b="$(date +%s.%N)" 'BEGIN{printf "%.3f", b-a}') s after cleanup start"
  if [[ -n "${BAG_SCRIPT_PID}" ]]; then
    _bag_alive=$(kill -0 "${BAG_SCRIPT_PID}" 2>/dev/null && echo 1 || echo 0)
    echo "CLEANUP $(date '+%Y-%m-%d %H:%M:%S.%3N %Z'): recording script pid ${BAG_SCRIPT_PID} alive=${_bag_alive} (1=still running, send TERM and wait)"
    kill -TERM "${BAG_SCRIPT_PID}" 2>/dev/null || true
    wait "${BAG_SCRIPT_PID}" 2>/dev/null || true
    echo "CLEANUP $(date '+%Y-%m-%d %H:%M:%S.%3N %Z'): recording script ended, $(awk -v a="${_cl_t0}" -v b="$(date +%s.%N)" 'BEGIN{printf "%.3f", b-a}') s after cleanup start"
  fi
  kill "$LOC_PID" "$NAV_PID" "$RVIZ_PID" "$CMD_CHAIN_PID" 2>/dev/null || true
  wait "$LOC_PID" "$NAV_PID" "$RVIZ_PID" "$CMD_CHAIN_PID" 2>/dev/null || true
}
trap cleanup EXIT
# 2027-01-02: on SIGINT/SIGTERM run cleanup and then exit. With "trap cleanup INT TERM" bash
# continued the script after the handler when the signal arrived during a foreground child
# (e.g. topic_rate_wait.py), so a stopped start script kept launching nodes.
trap 'cleanup; exit 130' INT
trap 'cleanup; exit 143' TERM

# Per-run Nav2 logs + read-only CPU/event diagnostics. Failure here must not
# block navigation. Sampler and watcher do not publish or send motion commands.
setup_nav_diagnostics() {
  mkdir -p "${NAV_LOG_DIR}"
  NAV_RUN_TS="$(date +%Y%m%d_%H%M%S)"
  NAV2_LOG="${NAV_LOG_DIR}/nav2_${NAV_RUN_TS}.log"
  : > "${NAV2_LOG}"
  ln -sfn "${NAV2_LOG}" "${NAV2_LOG_LINK}"
  # 2026-12-09: lidar+driver launch log kept per run; /tmp/saved_map_nav_loc.log links to the newest.
  LOC_LOG="${NAV_LOG_DIR}/loc_${NAV_RUN_TS}.log"
  : > "${LOC_LOG}"
  ln -sfn "${LOC_LOG}" "${LOC_LOG_LINK}"
  # Line-buffered ROS logs so a kill does not drop the last lines.
  # Env only; no Nav2 parameter or BT changes.
  export RCUTILS_LOGGING_BUFFERED_STREAM=0
  export RCUTILS_COLORIZED_OUTPUT="${RCUTILS_COLORIZED_OUTPUT:-0}"
  export PYTHONUNBUFFERED=1
  echo "  Nav2 로그: ${NAV2_LOG}"
  echo "  라이다·드라이버 launch 로그: ${LOC_LOG} (링크 ${LOC_LOG_LINK})"
  echo "  심볼릭 링크: ${NAV2_LOG_LINK}"
  echo "  성능 CSV: ${NAV_LOG_DIR}/perf_${NAV_RUN_TS}.csv"
  echo "  이벤트: ${NAV_LOG_DIR}/events_${NAV_RUN_TS}.log"
  if [[ -f "${SCRIPT_DIR}/nav_perf_sampler.py" ]]; then
    setsid python3 "${SCRIPT_DIR}/nav_perf_sampler.py" \
      --log-dir "${NAV_LOG_DIR}" \
      --run-ts "${NAV_RUN_TS}" \
      --pid-file /tmp/r2_nav_perf_sampler.pid \
      >/dev/null 2>&1 &
  else
    echo "WARN: nav_perf_sampler.py 가 없어 성능 로그를 시작하지 않습니다."
  fi
  if [[ -f "${SCRIPT_DIR}/nav_event_watcher.sh" ]]; then
    setsid bash "${SCRIPT_DIR}/nav_event_watcher.sh" \
      --log "${NAV2_LOG}" \
      --out "${NAV_LOG_DIR}/events_${NAV_RUN_TS}.log" \
      --pid-file /tmp/r2_nav_event_watcher.pid \
      >/dev/null 2>&1 &
  else
    echo "WARN: nav_event_watcher.sh 가 없어 이벤트 로그를 시작하지 않습니다."
  fi

  if [[ -f "${SCRIPT_DIR}/nav_progress_if_log.py" ]]; then
    echo "  progress if 변수: ${NAV_LOG_DIR}/progress_${NAV_RUN_TS}.log"
    setsid python3 "${SCRIPT_DIR}/nav_progress_if_log.py" \
      --out "${NAV_LOG_DIR}/progress_${NAV_RUN_TS}.log" \
      --nav2-log "${NAV2_LOG}" \
      --events "${NAV_LOG_DIR}/events_${NAV_RUN_TS}.log" \
      --pid-file /tmp/r2_progress_if_log.pid \
      >/tmp/r2_progress_if_log.err 2>&1 &
  else
    echo "WARN: nav_progress_if_log.py 가 없어 progress if 로그를 시작하지 않습니다."
  fi
  # 2026-12-02: read-only RPP collision-check replica (COL lines). No publishers, no cmd_vel.
  if [[ -f "${SCRIPT_DIR}/nav_collision_if_log.py" ]]; then
    echo "  collision 변수: ${NAV_LOG_DIR}/collision_${NAV_RUN_TS}.log"
    setsid python3 "${SCRIPT_DIR}/nav_collision_if_log.py" \
      --out "${NAV_LOG_DIR}/collision_${NAV_RUN_TS}.log" \
      --nav2-log "${NAV2_LOG}" \
      --events "${NAV_LOG_DIR}/events_${NAV_RUN_TS}.log" \
      --pid-file /tmp/r2_collision_if_log.pid \
      >/tmp/r2_collision_if_log.err 2>&1 &
  else
    echo "WARN: nav_collision_if_log.py 가 없어 collision 로그를 시작하지 않습니다."
  fi
}

setup_nav_diagnostics

# Effective Nav2 params: base file + overlays for the switches. Changed keys are logged.
FLAGS_LOG="${NAV_LOG_DIR}/flags_${NAV_RUN_TS}.txt"
{
  echo "run ${NAV_RUN_TS}"
  echo "STD_CMD=${STD_CMD} CONTROLLER=${CONTROLLER} USE_CAMERA=${USE_CAMERA} CAMERA_LAYER=${CAMERA_LAYER} DRIVER=${DRIVER}"
  echo "EKF params: ${EKF_DESC}"
  if [[ "${USE_CAMERA}" == "1" && "${CAMERA_LAYER}" == "nvblox" ]]; then
    echo "NVBLOX params: ${SCRIPT_DIR}/params/r2_nvblox.yaml"
    echo "NOTE: NvbloxCostmapLayer::reset() is empty; Nav2 costmap clear does not clear nvblox marks (cleared by TSDF decay ~8s)."
  fi
  echo "git $(git -C "${SCRIPT_DIR}/.." rev-parse --short HEAD 2>/dev/null || echo '?') $(git -C "${SCRIPT_DIR}/.." status --porcelain 2>/dev/null | wc -l) uncommitted"
} > "${FLAGS_LOG}"
OVERLAYS=()
[[ "${STD_CMD}" == "1" ]] && OVERLAYS+=("${SCRIPT_DIR}/params/r2_nav_overlay_std.yaml")
[[ "${CONTROLLER}" == "mppi" ]] && OVERLAYS+=("${SCRIPT_DIR}/params/r2_nav_overlay_mppi.yaml")
if [[ "${USE_CAMERA}" == "1" ]]; then
  if [[ "${CAMERA_LAYER}" == "nvblox" ]]; then
    OVERLAYS+=("${SCRIPT_DIR}/params/r2_nav_overlay_camera_nvblox.yaml")
  else
    OVERLAYS+=("${SCRIPT_DIR}/params/r2_nav_overlay_camera.yaml")
  fi
fi
if (( ${#OVERLAYS[@]} > 0 )); then
  NAV_PARAMS="${NAV_LOG_DIR}/nav_params_${NAV_RUN_TS}.yaml"
  if ! python3 "${SCRIPT_DIR}/nav_params_overlay.py" "${BASE_NAV_PARAMS}" "${OVERLAYS[@]}" \
      -o "${NAV_PARAMS}" --log "${FLAGS_LOG}"; then
    echo "오류: Nav2 파라미터 합치기 실패 (${FLAGS_LOG})"
    exit 1
  fi
fi
# Configured limits of this run (rule: every limit is logged). Runtime: cmd_limit_watch.py.
python3 "${SCRIPT_DIR}/limits_report.py" --nav-params "${NAV_PARAMS}" \
  --driver "${DRIVER}" --std "${STD_CMD}" >> "${FLAGS_LOG}" 2>&1 \
  || echo "WARN: limits_report.py 실패 (${FLAGS_LOG})"
echo "  스위치: STD_CMD=${STD_CMD} CONTROLLER=${CONTROLLER} USE_CAMERA=${USE_CAMERA} CAMERA_LAYER=${CAMERA_LAYER} DRIVER=${DRIVER}"
echo "  스위치·제한값 기록: ${FLAGS_LOG}"
echo "  EKF 파라미터: ${EKF_DESC}"

echo "[1/4] Lidar + odom (${MAP_LABEL})..."
echo "  맵: ${MAP_YAML}"
echo "  파라미터: ${NAV_PARAMS}"
if ! wait_for_serial_handoff 10; then
  exit 1
fi
# 드라이버·라이다를 켭니다. 조이스틱이 잡혀 있으면 로봇이 움직일 수 있습니다.
if [[ "${DRIVER}" == "ros2_control" ]]; then
  echo "  드라이버: ros2_control (yahboom_r2_hardware, STM32 펌웨어 그대로)"
  ros2 launch "$SCRIPT_DIR/launch/r2_ros2_control_stack.launch.py" \
    use_camera:="$(_b "${USE_CAMERA}")" > "${LOC_LOG}" 2>&1 &
else
  echo "  드라이버: Ackman_driver_R2.py"
  EKF_LAUNCH_ARGS=()
  [[ "${EKF_PARAMS}" != "installed" ]] && EKF_LAUNCH_ARGS=(ekf_params:="${EKF_PARAMS}")
  ros2 launch "$SCRIPT_DIR/launch/patrol_managed.launch.py" \
    std_cmd:="$(_b "${STD_CMD}")" use_camera:="$(_b "${USE_CAMERA}")" \
    "${EKF_LAUNCH_ARGS[@]+"${EKF_LAUNCH_ARGS[@]}"}" > "${LOC_LOG}" 2>&1 &
fi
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

# 2026-12-09: real /scan rate (the topic name alone does not prove the lidar delivers data).
# Failure condition: < 5 Hz in 5 s -> LIDAR FAIL line (screen + flags), stack down (EXIT trap runs
# stop_robot_stack.sh), exit 1. Both outcomes log the measured value and the threshold.
if ! python3 "${SCRIPT_DIR}/lidar_watch.py" --measure 5 --min-hz 5.0 --flags "${FLAGS_LOG}"; then
  echo "오류: LIDAR FAIL — 라이다 /scan 이 5 Hz 미만입니다. 스택을 내립니다. (${FLAGS_LOG}, ${LOC_LOG})"
  tail -20 "${LOC_LOG}" 2>/dev/null || true
  exit 1
fi
# Runtime watch: logs LIDAR LOST / LIDAR BACK only. Read-only; stop_robot_stack.sh kills it.
LIDAR_WATCH_LOG="${NAV_LOG_DIR}/lidar_watch_${NAV_RUN_TS}.log"
echo "  라이다 감시 로그: ${LIDAR_WATCH_LOG}"
setsid python3 "${SCRIPT_DIR}/lidar_watch.py" --out "${LIDAR_WATCH_LOG}" \
  --pid-file /tmp/r2_lidar_watch.pid >/dev/null 2>&1 &

# 2026-12-11: command chain (twist_mux + collision_monitor) starts right after the driver/lidar
# checks, before RViz / initial pose / Nav2 lifecycle, so the joystick works before the pose is set
# (before: it started only after bt_navigator was active, so /cmd_vel had no publisher until then).
if [[ "${STD_CMD}" == "1" ]]; then
  # 2026-12-11 (prepared): wait until /scan and /odom run at normal rate before the command chain starts.
  # Proposed values: /scan >= 5 Hz (same threshold as the LIDAR OK check above), /odom >= 20 Hz (normal ~30 Hz),
  # each measured over a 3 s window, total wait per topic <= 30 s. Every result line (measured Hz, count,
  # window, waited, timeout) goes to the screen and FLAGS_LOG. On timeout: WARN and start the chain anyway
  # (the joystick chain is not blocked); nothing is stopped.
  if ! python3 "${SCRIPT_DIR}/topic_rate_wait.py" --topic /scan --type scan --min-hz 5 --window 3 --timeout 30 --flags "${FLAGS_LOG}"; then
    echo "WARN: /scan 이 30초 안에 5 Hz 이상이 되지 않았습니다. 명령 체인은 그대로 시작합니다. (${FLAGS_LOG})"
  fi
  if ! python3 "${SCRIPT_DIR}/topic_rate_wait.py" --topic /odom --type odom --min-hz 20 --window 3 --timeout 30 --flags "${FLAGS_LOG}"; then
    echo "WARN: /odom 이 30초 안에 20 Hz 이상이 되지 않았습니다. 명령 체인은 그대로 시작합니다. (${FLAGS_LOG})"
  fi
  echo "[1b/4] 속도 명령 체인: collision_monitor + twist_mux (초기 위치·Nav2를 기다리지 않음)..."
  CMD_LOG="${NAV_LOG_DIR}/cmd_chain_${NAV_RUN_TS}.log"
  LIMIT_LOG="${NAV_LOG_DIR}/limits_${NAV_RUN_TS}.log"
  echo "  제한 동작 로그(LIMIT/MUX/LOCK): ${LIMIT_LOG}"
  stdbuf -oL -eL ros2 launch "$SCRIPT_DIR/launch/r2_cmd_chain.launch.py" \
    use_camera:="$(_b "${USE_CAMERA}")" limit_log:="${LIMIT_LOG}" > "${CMD_LOG}" 2>&1 &
  CMD_CHAIN_PID=$!
  if ! wait_for_lifecycle_active /collision_monitor 30; then
    echo "오류: collision_monitor 가 active 가 아닙니다. ${CMD_LOG} 를 보세요."
    tail -20 "${CMD_LOG}" 2>/dev/null || true
    exit 1
  fi
  if ! wait_for_topic /cmd_vel 10; then
    echo "WARN: /cmd_vel 토픽이 아직 없습니다 (twist_mux). ${CMD_LOG}"
  fi
  # One publisher on /cmd_vel is the point of STD_CMD. Log it for every run.
  pubs="$(ros2 topic info /cmd_vel 2>/dev/null | awk -F': ' '/Publisher count/{print $2}')"
  echo "/cmd_vel publisher count: ${pubs:-?} (expected 1: twist_mux)" | tee -a "${FLAGS_LOG}"
  if [[ "${pubs:-0}" != "1" ]]; then
    ros2 topic info /cmd_vel --verbose 2>/dev/null | grep -E "Node name|Topic type" | tee -a "${FLAGS_LOG}" || true
  fi
fi

NVBLOX_PID=""
NVBLOX_LOG=""
NVBLOX_HEALTH_LOG=""
if [[ "${USE_CAMERA}" == "1" && "${CAMERA_LAYER}" == "nvblox" ]]; then
  echo "[1c/4] nvblox_node (GPU 3D 장애물 지도) + 상태 감시 노드 시작..."
  NVBLOX_LOG="${NAV_LOG_DIR}/nvblox_${NAV_RUN_TS}.log"
  NVBLOX_HEALTH_LOG="${NAV_LOG_DIR}/nvblox_health_${NAV_RUN_TS}.log"
  stdbuf -oL -eL ros2 launch "$SCRIPT_DIR/launch/r2_nvblox.launch.py"     params_file:="$SCRIPT_DIR/params/r2_nvblox.yaml" > "${NVBLOX_LOG}" 2>&1 &
  NVBLOX_PID=$!
  echo "  nvblox 로그: ${NVBLOX_LOG} (pid ${NVBLOX_PID})"
  if [[ -f "${SCRIPT_DIR}/nvblox_health_log.py" ]]; then
    python3 "${SCRIPT_DIR}/nvblox_health_log.py"       --out "${NVBLOX_HEALTH_LOG}"       --events "${NAV_LOG_DIR}/events_${NAV_RUN_TS}.log"       --slice-stale-s 1.0       --pid-file /tmp/r2_nvblox_health.pid &
    echo "  nvblox 상태 로그: ${NVBLOX_HEALTH_LOG}"
  fi
fi

echo "[2/4] Nav2 + AMCL frozen map (${MAP_YAML})..."
# 목표는 보내지 않습니다. RViz에서 클릭하기 전에는 주행하지 않습니다.
# use_composition:=False: standalone nodes. Default True loads
# localization + navigation into one container in parallel and can
# time out load_node when the driver stack is also starting.
# stdbuf line-buffers the redirected log (stdout is not a tty).
if [[ "${STD_CMD}" == "1" ]]; then
  NAV2_LAUNCH=("$SCRIPT_DIR/launch/nav2_bringup_r2.launch.py")   # smoother -> cmd_vel_smoothed
else
  NAV2_LAUNCH=(nav2_bringup bringup_launch.py)
fi
stdbuf -oL -eL ros2 launch "${NAV2_LAUNCH[@]}" \
  map:="${MAP_YAML}" \
  params_file:="${NAV_PARAMS}" \
  use_sim_time:=false \
  use_composition:=False > "${NAV2_LOG}" 2>&1 &
NAV_PID=$!
echo "Waiting for map_server + AMCL (up to 120s)..."
if ! wait_for_lifecycle_active /map_server 120; then
  tail -20 "${NAV2_LOG}" 2>/dev/null || true
  exit 1
fi
if ! wait_for_lifecycle_active /amcl 60; then
  tail -20 "${NAV2_LOG}" 2>/dev/null || true
  exit 1
fi

# RViz first so the user can set 2D Pose Estimate. planner_server /
# bt_navigator stay inactive until map->odom exists.
start_rviz_if_requested

if [[ "${PUBLISH_INITIAL_POSE}" -eq 1 ]]; then
  echo "[2b/4] AMCL 초기 자세를 맵 원점에 넣습니다 (매핑을 시작했던 자리에 로봇을 두세요)."
  if ! python3 "$SCRIPT_DIR/publish_initial_pose.py"; then
    echo "WARN: initial pose publish failed — set 2D Pose Estimate in RViz"
    wait_for_initial_pose
  else
    sleep 2
  fi
else
  wait_for_initial_pose
fi

echo "Waiting for planner + controller + bt_navigator + waypoint_follower..."
if ! wait_for_lifecycle_active /controller_server 60; then
  tail -20 "${NAV2_LOG}" 2>/dev/null || true
  exit 1
fi
if ! wait_for_lifecycle_active /planner_server 120; then
  tail -20 "${NAV2_LOG}" 2>/dev/null || true
  exit 1
fi
if ! wait_for_lifecycle_active /bt_navigator 60; then
  tail -20 "${NAV2_LOG}" 2>/dev/null || true
  exit 1
fi
if ! wait_for_lifecycle_active /waypoint_follower 60; then
  tail -20 "${NAV2_LOG}" 2>/dev/null || true
  exit 1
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
  if [[ -n "${RVIZ_PID}" ]] && kill -0 "${RVIZ_PID}" 2>/dev/null; then
    echo "[4/4] RViz는 이미 실행 중입니다 (pid ${RVIZ_PID})."
  else
    echo "[4/4] RViz가 없습니다. 다시 시작합니다."
    start_rviz_if_requested
  fi
else
  echo "[4/4] RViz는 --rviz 없이 시작하지 않았습니다."
fi

echo ""
echo "=============================================="
echo "  준비됨. 맵: ${MAP_YAML}"
echo "  녹화: ${BAG_DIR}"
echo "  Nav2 로그: ${NAV2_LOG}"
echo "  성능 CSV: ${NAV_LOG_DIR}/perf_${NAV_RUN_TS}.csv"
echo "  이벤트: ${NAV_LOG_DIR}/events_${NAV_RUN_TS}.log"
echo "  초기 자세는 확인했습니다."
echo "  Navigation 2 패널 / Nav2 Goal 로 waypoint를 찍으면"
echo "  로봇이 움직입니다."
echo "  자동 순찰은 켜져 있지 않습니다."
echo "  스위치: STD_CMD=${STD_CMD} CONTROLLER=${CONTROLLER} USE_CAMERA=${USE_CAMERA} CAMERA_LAYER=${CAMERA_LAYER} DRIVER=${DRIVER}"
echo "  스위치·파라미터 기록: ${FLAGS_LOG}"
echo "  EKF 파라미터: ${EKF_DESC}"
[[ -n "${CMD_CHAIN_PID}" ]] && echo "  명령 체인(twist_mux+collision_monitor): pid ${CMD_CHAIN_PID}, ${CMD_LOG}, 제한 로그 ${LIMIT_LOG}"
[[ -n "${NVBLOX_PID}" ]] && echo "  nvblox(GPU): pid ${NVBLOX_PID}, ${NVBLOX_LOG}, 상태 로그 ${NVBLOX_HEALTH_LOG}"
echo "  정지: Ctrl-C 또는"
echo "        bash ${SCRIPT_DIR}/stop_robot_stack.sh"
echo "=============================================="
echo ""

# 목표를 보내지 않습니다. 런치가 살아 있는 동안 대기.
wait "$NAV_PID"
