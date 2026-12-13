#!/usr/bin/env bash
# 맵 작성·모방학습용 rosbag 녹화. Ctrl-C 로 종료.
# /cmd_vel 을 발행하지 않고, Nav2 목표나 탐색도 시작하지 않음.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAG_ROOT="${BAG_ROOT:-/data/bags}"
MIN_FREE_GB="${MIN_FREE_GB:-5}"
MAX_BAG_DURATION="${MAX_BAG_DURATION:-60}"
REPO="${REPO:-$HOME/ROSMASTER-R2-fork}"
FORK_WS="${FORK_WS:-$REPO/code/yahboomcar_ros2_ws}"
LIBRARY_WS="${LIBRARY_WS:-$HOME/yahboomcar_ros2_ws/software/library_ws}"
RECORD_STATE="${BAG_ROOT}/.recording"

set +u
source /opt/ros/humble/setup.bash
if [[ -f "${LIBRARY_WS}/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${LIBRARY_WS}/install/setup.bash"
fi
if [[ -f "${FORK_WS}/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${FORK_WS}/install/setup.bash"
fi
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-28}"
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"

mkdir -p "${BAG_ROOT}"

free_bytes="$(df -B1 --output=avail "${BAG_ROOT}" | tail -1 | tr -d ' ')"
free_gb="$(awk -v b="${free_bytes}" 'BEGIN { printf "%.1f", b/1024/1024/1024 }')"
if awk -v b="${free_bytes}" -v min="${MIN_FREE_GB}" 'BEGIN { exit (b >= min*1024*1024*1024) ? 0 : 1 }'; then
  echo "디스크 여유: ${free_gb} GB (${BAG_ROOT})"
else
  echo "오류: ${BAG_ROOT} 여유 공간이 ${free_gb} GB 뿐입니다. ${MIN_FREE_GB} GB 이상일 때만 녹화합니다." >&2
  exit 1
fi

# 카메라가 꺼져 있으면 라이다·odom 위주. 카메라(640x480, 30 Hz 원본)까지 넣으면
# 수백 MB/min ~ 수 GB/min 까지 늘어날 수 있음. 압축 토픽이 있으면 그걸 씀.
echo "용량 추정: 카메라 영상이 없으면 분당 수십 MB 수준(실측은 녹화 후 ros2 bag info)."
echo "           카메라 원본 RGB+깊이가 붙으면 분당 수 GB 가까이 늘 수 있어, 압축 토픽을 우선합니다."
awk -v free="${free_bytes}" 'BEGIN {
  # 예시값: 카메라 없음 40 MB/min, 압축 영상 200 MB/min, 원본 영상 3000 MB/min
  for (mb in m) {}
  split("40 200 3000", rates, " ")
  names[1]="카메라 없음(예시값)"; names[2]="압축 영상(예시값)"; names[3]="원본 영상(예시값)"
  for (i=1;i<=3;i++) {
    min = free / (rates[i]*1024*1024)
    printf "  - %s %d MB/min 이면 약 %.0f 분 녹화 가능\n", names[i], rates[i], min
  }
}'

topic_exists() {
  local t="$1"
  printf '%s\n' "${TOPIC_LIST}" | grep -Fxq -- "${t}"
}

TOPIC_LIST="$(ros2 topic list 2>/dev/null || true)"
if [[ -z "${TOPIC_LIST}" ]]; then
  echo "오류: ros2 topic list 가 비었습니다. ROS_DOMAIN_ID=${ROS_DOMAIN_ID} 와 실행 중인 스택을 확인하세요." >&2
  exit 1
fi

REQUIRED=(
  /scan
  /tf
  /tf_static
  /odom
  /ackermann_steering_controller/odometry
  /imu/data_raw
  /cmd_vel
  /battery_voltage
  /map
)

missing=()
for t in "${REQUIRED[@]}"; do
  if ! topic_exists "${t}"; then
    missing+=("${t}")
  fi
done
if (( ${#missing[@]} > 0 )); then
  echo "경고: 지금 그래프에 없는 토픽이 있습니다. 나중에 발행되면 같이 기록합니다: ${missing[*]}"
fi

# 이미지: 압축 토픽이 있으면 그걸 쓰고, 없으면 image_raw.
pick_image() {
  local compressed="$1"
  local raw="$2"
  if topic_exists "${compressed}"; then
    printf '%s\n' "${compressed}"
  elif topic_exists "${raw}"; then
    printf '%s\n' "${raw}"
  else
    # 카메라가 나중에 켜질 수 있음. 원본 이름을 예약하고 경고.
    printf '%s\n' "${raw}"
    return 1
  fi
}

CAMERA_TOPICS=()
CAM_WARN=0
# 2026-12-11: raw images (/camera/color/image_raw, /camera/depth/image_raw) are NOT recorded any more
# (09:19 manual bag: about 1 GB/min with raw images). Compressed copies are recorded only if they exist.
# Analysis uses /camera/depth/points (below) instead of images.
for img in /camera/color/image_raw/compressed /camera/depth/image_raw/compressedDepth /camera/depth/image_raw/compressed; do
  if topic_exists "${img}"; then
    CAMERA_TOPICS+=("${img}")
    echo "카메라 압축 영상 기록: ${img}"
  fi
done
echo "카메라 원본 영상(/camera/color/image_raw, /camera/depth/image_raw): 기록하지 않음 (2026-12-11 변경, 용량)"

for info in /camera/color/camera_info /camera/depth/camera_info; do
  CAMERA_TOPICS+=("${info}")
  if ! topic_exists "${info}"; then
    CAM_WARN=1
  fi
done
# 2026-12-11: /camera/depth/points recorded as is (no topic_tools throttle; full rate, about 10 Hz).
# 2026-12-13 (RECORD_CLOUD_HZ, approved "가"): point cloud recording rate.
#   N>0 (default 2): topic_tools throttle republishes /camera/depth/points_5hz (the 5 Hz copy made by
#                    r2_bringup.launch.py, 2026-12-13; the raw topic is NOT subscribed) at N Hz on
#                    /camera/depth/points_rec, and only points_rec is recorded.
#   0             : point cloud not recorded.
#   full          : original /camera/depth/points recorded as before (no throttle).
RECORD_CLOUD_HZ="${RECORD_CLOUD_HZ:-2}"
CLOUD_MODE=""
if [[ "${RECORD_CLOUD_HZ}" == "full" ]]; then
  CLOUD_MODE="full"
elif [[ "${RECORD_CLOUD_HZ}" =~ ^([0-9]+([.][0-9]*)?|[.][0-9]+)$ ]]; then
  if awk -v n="${RECORD_CLOUD_HZ}" 'BEGIN { exit (n > 0) ? 0 : 1 }'; then
    CLOUD_MODE="throttle"
  else
    CLOUD_MODE="none"
  fi
else
  echo "오류: RECORD_CLOUD_HZ='${RECORD_CLOUD_HZ}' 는 숫자(>0), 0, full 중 하나여야 합니다." >&2
  exit 1
fi
echo "RECORD_CLOUD_HZ=${RECORD_CLOUD_HZ} (mode=${CLOUD_MODE})"
THROTTLE_PID=""
if [[ "${CLOUD_MODE}" == "full" ]]; then
  CAMERA_TOPICS+=(/camera/depth/points)
elif [[ "${CLOUD_MODE}" == "throttle" ]]; then
  if ! ros2 pkg prefix topic_tools >/dev/null 2>&1; then
    echo "오류: topic_tools 가 없습니다 (ros-humble-topic-tools). RECORD_CLOUD_HZ=full 로 원본을 기록하거나 설치하세요." >&2
    exit 1
  fi
  CAMERA_TOPICS+=(/camera/depth/points_rec)
else
  echo "깊이 포인트클라우드: 기록하지 않음 (RECORD_CLOUD_HZ=0)"
fi
CLOUD_IN=/camera/depth/points
[[ "${CLOUD_MODE}" == "throttle" ]] && CLOUD_IN=/camera/depth/points_5hz
if topic_exists "${CLOUD_IN}"; then
  if [[ "${CLOUD_MODE}" == "full" ]]; then
    echo "깊이 포인트클라우드(/camera/depth/points): 원본 그대로 기록 (RECORD_CLOUD_HZ=full)"
  elif [[ "${CLOUD_MODE}" == "throttle" ]]; then
    echo "깊이 포인트클라우드: /camera/depth/points_5hz 를 ${RECORD_CLOUD_HZ} Hz 로 솎아 /camera/depth/points_rec 로 기록"
  fi
else
  echo "경고: ${CLOUD_IN} 토픽이 지금 없습니다(RECORD_CLOUD_HZ=0 이면 무시). 생기면 이어서 기록합니다."
  CAM_WARN=1
fi

if (( CAM_WARN == 1 )); then
  echo "경고: Orbbec(astra) 카메라 영상·camera_info 토픽이 지금 없습니다."
  echo "      장치 이름은 /camera/color/image_raw, /camera/depth/image_raw, /camera/*/camera_info 입니다."
  echo "      카메라가 꺼져 있으면 이 토픽은 빈 채로 두고, 켜지면 이어서 기록합니다."
  echo "      카메라는 이 스크립트가 시작하지 않습니다."
fi

# 2026-12-08: Nav2 진단 토픽. 정지·후진 원인(RPP collision ahead 등)을 사후에 보려고 기록.
# 코스트맵은 always_send_full_costmap=true 라 costmap(전체)만 나가고 *_updates 는 발행되지 않아 넣지 않음.
# 실측(12 s, 정지 상태): local costmap 6.2 KB/s, global costmap 185 KB/msg x 약 0.65 Hz.
# zstd(file) 후 합계 약 0.15 MB/min (global+local+local_raw 3개 프로브 기준).
# --include-unpublished-topics 라서 목표가 없을 때 안 나오는 /plan, /local_plan 도 나중에 기록됨.
NAV_DIAG=(
  /plan
  /local_plan
  /local_costmap/costmap
  /global_costmap/costmap
  # 2026-12-08 command chain (STD_CMD=1): every stage of the velocity path + halt lock + zones
  /cmd_vel_nav
  /cmd_vel_smoothed
  /cmd_vel_nav_safe
  /cmd_vel_recovery
  /cmd_vel_joy
  /r2_halt
  /polygon_stop
  /polygon_slowdown
  /ackermann_steering_controller/odometry
)
# 2026-12-10: EKF inputs (Madgwick output and wheel odometry), to compare yaw sources afterwards.
# Both publish RELIABLE, so no QoS override entry is needed.
EKF_DIAG=(
  /imu/data
  /odom_raw
)
# 2026-12-11: standard stack (DRIVER=ros2_control) first run: joint states of the controller.
# /imu/data_raw, /ackermann_steering_controller/odometry, /cmd_vel_smoothed and /cmd_vel_nav_safe are
# already recorded above (REQUIRED / NAV_DIAG).
STD_DIAG=(
  /joint_states
)
TOPICS=("${REQUIRED[@]}" "${CAMERA_TOPICS[@]}" "${NAV_DIAG[@]}" "${EKF_DIAG[@]}" "${STD_DIAG[@]}")
# unique, keep order
UNIQ=()
for t in "${TOPICS[@]}"; do
  skip=0
  for u in "${UNIQ[@]+"${UNIQ[@]}"}"; do
    [[ "${u}" == "${t}" ]] && { skip=1; break; }
  done
  (( skip == 0 )) && UNIQ+=("${t}")
done
TOPICS=("${UNIQ[@]}")

STORAGE="sqlite3"
if ros2 bag record -h 2>&1 | grep -q -- '--storage' && ros2 bag record -h 2>&1 | grep -E -q '\{.*mcap.*\}'; then
  STORAGE="mcap"
fi

# 파일 단위 zstd 는 1분 분할이 닫힐 때 한 번씩만 압축해서 부담이 작음.
COMP_ARGS=()
if ros2 bag record -h 2>&1 | grep -q -- '--compression-mode'; then
  COMP_ARGS=(--compression-mode file --compression-format zstd)
fi

STAMP="$(date +%Y%m%d_%H%M%S)"
BAG_DIR="${BAG_ROOT}/mapping_${STAMP}"

echo "저장 형식: ${STORAGE}  압축: ${COMP_ARGS[*]:-없음}  분할: ${MAX_BAG_DURATION}s"
echo "출력: ${BAG_DIR}"
echo "토픽:"
printf '  %s\n' "${TOPICS[@]}"
echo "Ctrl-C 로 중지합니다."

stop_throttle() {
  if [[ -n "${THROTTLE_PID:-}" ]]; then
    if kill -0 "${THROTTLE_PID}" 2>/dev/null; then
      kill -INT "${THROTTLE_PID}" 2>/dev/null || true
      for _i in 1 2 3 4 5 6 7 8 9 10; do
        kill -0 "${THROTTLE_PID}" 2>/dev/null || break
        sleep 0.2
      done
      if kill -0 "${THROTTLE_PID}" 2>/dev/null; then
        kill -TERM "${THROTTLE_PID}" 2>/dev/null || true
      fi
    fi
    wait "${THROTTLE_PID}" 2>/dev/null || true
    # also catch any throttle left over from this recording (e.g. re-parented child)
    # 2026-12-13: match ONLY the recording throttle (output points_rec). The bringup throttle
    # '... messages /camera/depth/points 5.0 /camera/depth/points_5hz' must never be killed here.
    pkill -INT -f '^/opt/ros/humble/lib/topic_tools/throttle messages /camera/depth/points_5hz [0-9.]+ /camera/depth/points_rec( |$)' 2>/dev/null || true
    sleep 0.5
    if kill -0 "${THROTTLE_PID}" 2>/dev/null; then
      echo "경고: throttle(pid ${THROTTLE_PID}) 가 종료되지 않았습니다." >&2
    else
      echo "throttle 종료: pid ${THROTTLE_PID}"
    fi
    THROTTLE_PID=""
  fi
}

cleanup() {
  local ec=$?
  rm -f "${RECORD_STATE}"
  stop_throttle
  if [[ -n "${BAG_PID:-}" ]] && kill -0 "${BAG_PID}" 2>/dev/null; then
    kill -INT "${BAG_PID}" 2>/dev/null || true
    wait "${BAG_PID}" 2>/dev/null || true
  fi
  exit "${ec}"
}
# Background start (foo.sh &) inherits SIG_IGN for INT; restore so TERM/INT work.
trap - INT
trap cleanup INT TERM EXIT

{
  echo "pid=$$"
  echo "bag_dir=${BAG_DIR}"
  echo "started=$(date -Iseconds)"
} > "${RECORD_STATE}"

QOS_FILE="${QOS_FILE:-${SCRIPT_DIR}/params/record_mapping_bag_qos.yaml}"
QOS_ARGS=()
if [[ -f "${QOS_FILE}" ]]; then
  QOS_ARGS=(--qos-profile-overrides-path "${QOS_FILE}")
  echo "QoS 오버라이드: ${QOS_FILE}"
fi

# --include-unpublished-topics: 카메라나 /cmd_vel 이 나중에 떠도 기록
ros2 bag record \
  -s "${STORAGE}" \
  "${COMP_ARGS[@]}" \
  "${QOS_ARGS[@]}" \
  --max-bag-duration "${MAX_BAG_DURATION}" \
  --include-unpublished-topics \
  -o "${BAG_DIR}" \
  "${TOPICS[@]}" &
BAG_PID=$!
# record state should track the bag process too
{
  echo "pid=$$"
  echo "bag_pid=${BAG_PID}"
  echo "bag_dir=${BAG_DIR}"
  echo "started=$(date -Iseconds)"
} > "${RECORD_STATE}"

if [[ "${CLOUD_MODE}" == "throttle" ]]; then
  # Humble topic_tools throttle takes positional args: <throttle_type> <input_topic> <rate> <output_topic>
  # (verified 2026-12-13: 'messages /camera/depth/points 2 /camera/depth/points_rec' -> points_rec about 2 Hz).
  # Run the throttle binary directly (not via 'ros2 run'): 'ros2 run' is a wrapper whose child
  # /opt/ros/humble/lib/topic_tools/throttle survived when the wrapper got SIGINT (orphan seen 2026-12-13 10:38).
  /opt/ros/humble/lib/topic_tools/throttle messages /camera/depth/points_5hz "${RECORD_CLOUD_HZ}" /camera/depth/points_rec \
    > "${BAG_DIR}_throttle.log" 2>&1 &
  THROTTLE_PID=$!
  sleep 1
  if ! kill -0 "${THROTTLE_PID}" 2>/dev/null; then
    echo "오류: topic_tools throttle 가 시작되지 않았습니다. ${BAG_DIR}_throttle.log 를 보세요." >&2
    tail -10 "${BAG_DIR}_throttle.log" >&2 || true
    exit 1
  fi
  echo "throttle 시작: pid ${THROTTLE_PID} (로그 ${BAG_DIR}_throttle.log)"
fi

wait "${BAG_PID}"
BAG_PID=""
stop_throttle
rm -f "${RECORD_STATE}"
trap - INT TERM EXIT
echo "녹화 종료: ${BAG_DIR}"
if [[ -d "${BAG_DIR}" ]]; then
  du -sh "${BAG_DIR}" || true
  ros2 bag info "${BAG_DIR}" || true
fi
