#!/bin/bash
# Stop ROS nodes for mapping / patrol. Saves Cartographer state first if it is running.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 2027-01-02: clock starts at the stop call, before the caller log (that log's ps calls took up to 2.5 s).
_STOP_T0=$(date +%s.%N)

# 2027-01-02 (Claude review): stop the driver first so the motor-stop command below goes out early.
# Placed before the caller log and the Cartographer save check.
# pkill -f and fuser sometimes took 0.6-2.2 s each, and each python3 start sometimes took about 1 s
# (measured 01:35-01:50), so one python3 process finds and stops the driver, waits for the serial
# port (max 1.0 s) on the driver PIDs' own file descriptors, and sends the motor-stop command.
# Same pkill lines also remain below (harmless).
_drv_info=$(python3 - <<'PY'
import os, signal, sys, time
_status_fd = os.dup(1)
os.dup2(2, 1)  # Rosmaster prints to fd 1 (also "serial Close!" at exit); status line goes to the saved stdout
pats = ('yahboomcar_bringup/Ackman_driver', 'r2_ros2_control_stack.launch.py', 'controller_manager/ros2_control_node')
me = os.getpid()
drv = []
for pid in os.listdir('/proc'):
    if not pid.isdigit() or int(pid) == me:
        continue
    try:
        cmd = open(f'/proc/{pid}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='replace')
    except Exception:
        continue
    if any(p in cmd for p in pats):
        drv.append(int(pid))
# 2027-01-02: SIGTERM to the ros2 launch parent kills it at once (it ignores SIGINT because the
# start script runs it in the background, and it installs no SIGTERM handler). Its stdout pipe then
# has no reader, and ros2_control_node dies of SIGPIPE during its own shutdown, before on_shutdown.
# So send SIGINT to ros2_control_node only, while the launch parent is still alive, and wait for it
# to exit (max 2.0 s) before anything else is signalled.
nodes = []
for pid in drv:
    try:
        cmd = open(f'/proc/{pid}/cmdline', 'rb').read().replace(b'\0', b' ').decode(errors='replace')
    except Exception:
        cmd = ''
    if 'controller_manager/ros2_control_node' in cmd:
        nodes.append(pid)
for pid in nodes:
    try:
        os.kill(pid, signal.SIGINT)
    except Exception:
        pass
exit_start = time.time()
node_exited = 0
while True:
    alive = [pid for pid in nodes if os.path.exists(f'/proc/{pid}')]
    if not alive:
        node_exited = 1
        break
    if time.time() - exit_start >= 2.0:
        break
    time.sleep(0.02)
exit_wait = time.time() - exit_start
for pid in drv:
    if pid in nodes and node_exited:
        continue
    try:
        os.kill(pid, signal.SIGTERM)
    except Exception:
        pass
dev = os.path.realpath('/dev/myserial')
start = time.time()
free = 0
holders = []
while True:
    holders = []
    for pid in drv:
        try:
            fds = os.listdir(f'/proc/{pid}/fd')
        except Exception:
            continue
        for fd in fds:
            try:
                if os.readlink(f'/proc/{pid}/fd/{fd}') == dev:
                    holders.append(pid)
                    break
            except Exception:
                pass
    if not holders:
        free = 1
        break
    if time.time() - start >= 1.0:
        break
    time.sleep(0.02)
waited = time.time() - start
rc = 0
try:
    import sys
    sys.stdout = sys.stderr  # library prints "Rosmaster Serial Opened!"; keep stdout for the status line
    from Rosmaster_Lib import Rosmaster
    car = Rosmaster()
    time.sleep(0.2)
    for _ in range(5):
        car.set_beep(0)
    car.set_car_motion(0, 0, 0)
    car.reset_car_state()
    time.sleep(0.1)
    car.set_beep(0)
except Exception as e:
    rc = 1
    print(f'motor stop error: {e!r}', file=__import__('sys').stderr)
os.write(_status_fd, ('%s|%s|%.3f|%d|%s|%s|%s|%s|%s|%.3f' % (dev, free, waited, len(drv), ",".join(map(str, drv)) or "-", ",".join(map(str, holders)) or "-", rc, ",".join(map(str, nodes)) or "-", node_exited, exit_wait) + chr(10)).encode())
PY
)
_drv_info="$(printf '%s\n' "${_drv_info}" | awk -F"|" "NF>=7{line=\$0} END{print line}")"
IFS="|" read -r _serial_dev _serial_free _serial_wait _drv_n _drv_pids _serial_holders _motor_rc _node_pids _node_exited _node_exit_wait <<< "${_drv_info:-/dev/myserial|0|0.000|0|-|-|1}"
echo "  드라이버 정지: pids=${_drv_pids} (count=${_drv_n}); 시리얼 ${_serial_dev} 해제 대기: free=${_serial_free} (1=해제됨, 0=1.0s 뒤에도 사용 중), waited=${_serial_wait}s (limit 1.0s), holders=${_serial_holders}; ros2_control_node SIGINT pids=${_node_pids}, exited=${_node_exited} (1=exited, 0=still alive after 2.0s), exit_wait=${_node_exit_wait}s (limit 2.0s)"
echo "MOTOR STOP SENT $(date '+%Y-%m-%d %H:%M:%S.%3N %Z'): $(awk -v a="${_STOP_T0}" -v b="$(date +%s.%N)" 'BEGIN{printf "%.3f", b-a}') s after stop_robot_stack call (limit 2.0 s), rc=${_motor_rc}, serial_free=${_serial_free}"



# 2026-12-09: one line per call (who stopped the stack): KST time, parent and grandparent.
_stop_call_log() {
  local d="${NAV_LOG_DIR:-${HOME}/r2_exports/nav_logs}"
  mkdir -p "$d" 2>/dev/null || return 0
  local pp="${PPID}" gp
  gp="$(ps -o ppid= -p "${pp}" 2>/dev/null | tr -d ' ')"
  _proc() {
    local p="$1"
    [[ -n "$p" && -r "/proc/$p/cmdline" ]] || { echo "pid=${p:-?} (gone)"; return; }
    echo "pid=$p comm=$(ps -o comm= -p "$p" 2>/dev/null) cmdline=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null)"
  }
  echo "$(date '+%Y-%m-%d %H:%M:%S.%3N %Z') stop_robot_stack called: parent[$(_proc "${pp}")] grandparent[$(_proc "${gp}")]" \
    >> "$d/stop_calls.log" 2>/dev/null || true
}

_stop_call_log

echo "Stopping robot ROS stack..."

# 2026-12-17: R2_SKIP_MAP_SAVE=1 when the caller already saved (r2_operator_gui "맵핑 jog 완료" saves first,
# checks that a new map was registered, then stops; without this the map would be saved twice).
if [[ "${R2_SKIP_MAP_SAVE:-0}" == "1" ]]; then
  echo "R2_SKIP_MAP_SAVE=1: map already saved by the caller, not saving again."
elif pgrep -f "^/opt/ros/humble/lib/cartographer_ros/cartographer_node" >/dev/null 2>&1; then  # anchored: plain string also matches the GUI pgrep cmdline  # -x fails: comm is truncated to 15 chars
  echo "Cartographer is running — saving map before stop..."
  bash "$SCRIPT_DIR/save_cartographer_map.sh" || echo "WARN: map save failed; continuing stop"
fi

pkill -f '/home/jetson/Rosmaster/rosmaster/rosmaster_main.py' 2>/dev/null || true
pkill -f 'yahboomcar_bringup_R2_launch.py' 2>/dev/null || true
pkill -f 'yahboomcar_bringup_X3_launch.py' 2>/dev/null || true
pkill -f 'laser_bringup_launch.py' 2>/dev/null || true
pkill -f 'laser_bringup_no_odom_launch.py' 2>/dev/null || true
pkill -f 'bringup_no_odom_launch.py' 2>/dev/null || true
pkill -f 'ydlidar_raw_launch.py' 2>/dev/null || true
pkill -f 'ydlidar_ros2_driver_node' 2>/dev/null || true
pkill -f 'yahboomcar_bringup/Ackman_driver' 2>/dev/null || true
pkill -f 'yahboomcar_bringup/Mcnamu_driver' 2>/dev/null || true
pkill -f 'yahboomcar_ctrl/yahboom_joy' 2>/dev/null || true
pkill -x joy_node 2>/dev/null || true
pkill -f 'imu_filter_madgwick/imu_filter_madgwick_node' 2>/dev/null || true  # -x fails: comm truncated to 15 chars
pkill -f 'base_node_R2' 2>/dev/null || true
pkill -f 'robot_state_publisher' 2>/dev/null || true
pkill -f 'joint_state_publisher' 2>/dev/null || true
pkill -f 'astra_camera_node' 2>/dev/null || true
pkill -f 'astro_pro_plus.launch.xml' 2>/dev/null || true
pkill -f 'map_gmapping_4ros_launch.py' 2>/dev/null || true
pkill -f 'slam_gmapping' 2>/dev/null || true
pkill -f 'robot_localization/ekf_node' 2>/dev/null || true
pkill -f 'static_transform_publisher' 2>/dev/null || true
pkill -f 'geofence_patrol.py' 2>/dev/null || true
pkill -f 'cartographer_managed.launch.py' 2>/dev/null || true
pkill -f 'patrol_managed.launch.py' 2>/dev/null || true
pkill -f 'map_cartographer_launch.py' 2>/dev/null || true
pkill -x cartographer_node 2>/dev/null || true
pkill -x cartographer_occupancy_grid_node 2>/dev/null || true
pkill -f '^/opt/ros/humble/lib/cartographer_ros/cartographer_node' 2>/dev/null || true  # anchored so the GUI pgrep is not matched
pkill -f 'cartographer_occupancy_grid_node' 2>/dev/null || true
pkill -f '/mapping_speed_guard.py' 2>/dev/null || true
pkill -f '/tf_to_odom.py' 2>/dev/null || true
pkill -f '/slip_stop.py' 2>/dev/null || true
pkill -f 'r2_bringup/slip_stop_node' 2>/dev/null || true  # 2026-12-11 C++ port
pkill -f '/lidar_watch.py' 2>/dev/null || true  # 2026-12-09 read-only /scan monitor
# 2026-12-08 STD_CMD / DRIVER=ros2_control / USE_CAMERA processes (start_saved_map_nav.sh switches)
pkill -f 'r2_cmd_chain.launch.py' 2>/dev/null || true
pkill -f '/cmd_limit_watch.py' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_collision_monitor/collision_monitor' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/twist_mux/twist_mux' 2>/dev/null || true
pkill -f 'r2_ros2_control_stack.launch.py' 2>/dev/null || true
pkill -f 'r2_bringup.launch.py' 2>/dev/null || true

pkill -f 'controller_manager/spawner' 2>/dev/null || true
pkill -f 'controller_manager/ros2_control_node' 2>/dev/null || true

pkill -f 'r2_camera.launch.py' 2>/dev/null || true
pkill -f 'r2_nvblox.launch.py' 2>/dev/null || true
pkill -x nvblox_node 2>/dev/null || true
pkill -f '/nvblox_ros/nvblox_node' 2>/dev/null || true
pkill -f 'nav2_bringup_r2.launch.py' 2>/dev/null || true
# 2026-12-13: point-cloud throttle (r2_bringup.launch.py / r2_camera.launch.py, use_camera). Test 15:18: after
# SIGTERM to its 'ros2 launch' parent the throttle child kept running (orphan), so stop it here
# (SIGINT = clean shutdown). Matches the bringup throttle '... messages /camera/depth/points 5.0 /camera/depth/points_5hz'
# and the recording throttle (output points_rec); both must be gone after a stack stop.
pkill -INT -f '^/opt/ros/humble/lib/topic_tools/throttle messages /camera/depth/points' 2>/dev/null || true
pkill -f '/log_ackermann_calib.py' 2>/dev/null || true
# Stop mapping bag first so metadata.yaml is written (record_mapping_bag.sh: kill -TERM <pid>).
RECORD_STATE="${BAG_ROOT:-/data/bags}/.recording"
if [[ -f "${RECORD_STATE}" ]]; then
  rec_pid="$(awk -F= '/^pid=/{print $2}' "${RECORD_STATE}" | tail -1 || true)"
  if [[ -n "${rec_pid}" ]]; then
    kill -TERM "${rec_pid}" 2>/dev/null || true
  fi
fi
pkill -f '/record_mapping_bag.sh' 2>/dev/null || true

# Nav2: do not use pkill -x — comm is truncated to 15 chars
# (waypoint_follower, lifecycle_manager, behavior_server, ...).
# Kill both the composed container (use_composition:=True) and the
# standalone node exe paths used by start_saved_map_nav.sh
# (use_composition:=False).
pkill -f 'nav2_bringup' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/rclcpp_components/component_container_isolated' 2>/dev/null || true
pkill -f '__node:=nav2_container' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_controller/controller_server' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_planner/planner_server' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_bt_navigator/bt_navigator' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_waypoint_follower/waypoint_follower' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_map_server/map_server' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_amcl/amcl' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_behaviors/behavior_server' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_smoother/smoother_server' 2>/dev/null || true
pkill -f '/opt/ros/humble/lib/nav2_velocity_smoother/velocity_smoother' 2>/dev/null || true
# Fallback short patterns (already used by this script).
pkill -f 'controller_server' 2>/dev/null || true
pkill -f 'planner_server' 2>/dev/null || true
pkill -f 'bt_navigator' 2>/dev/null || true
pkill -f 'waypoint_follower' 2>/dev/null || true
pkill -f 'lifecycle_manager' 2>/dev/null || true
pkill -f 'map_server' 2>/dev/null || true
pkill -f 'amcl' 2>/dev/null || true
pkill -f 'behavior_server' 2>/dev/null || true
pkill -f 'smoother_server' 2>/dev/null || true
pkill -f 'velocity_smoother' 2>/dev/null || true

# Read-only diagnostic loggers started by start_saved_map_nav.sh.
# Do not pkill tegrastats by name (that could be a user's own session).
_kill_pidfile() {
  local f="$1"
  if [[ -f "$f" ]]; then
    local pid
    pid="$(tr -dc '0-9' < "$f" 2>/dev/null || true)"
    if [[ -n "$pid" ]]; then
      kill "$pid" 2>/dev/null || true
      kill -TERM -- "-$pid" 2>/dev/null || true
    fi
    rm -f "$f"
  fi
}
_kill_pidfile /tmp/r2_nav_event_watcher.pid
_kill_pidfile /tmp/r2_nav_perf_sampler.pid
_kill_pidfile /tmp/r2_nav_tegrastats.pid
_kill_pidfile /tmp/r2_collision_if_log.pid
_kill_pidfile /tmp/r2_lidar_watch.pid
_kill_pidfile /tmp/r2_nvblox_health.pid
pkill -f '/scripts/nav_event_watcher.sh' 2>/dev/null || true
pkill -f '/scripts/nav_perf_sampler.py' 2>/dev/null || true
pkill -f '/scripts/nav_collision_if_log.py' 2>/dev/null || true
# 2026-12-11 (prepared): nav_progress_if_log.py was left running after stop (seen 09:27 and 09:33).
pkill -f '/scripts/nav_progress_if_log.py' 2>/dev/null || true
pkill -f '/scripts/nvblox_health_log.py' 2>/dev/null || true

# 2026-12-12 (user approved, [pt366u]): leftovers seen after earlier stops (start script, its
# initial-pose waiter "python3 -", RViz with the nav config). nav_progress_if_log, nav_collision_if_log,
# slip_stop_node and cmd_limit_watch are killed by the lines above.
# Ancestors of this script are never killed (start_saved_map_nav.sh runs this from its EXIT trap).
# 2027-01-02 (Claude review): when start_saved_map_nav.sh cleanup calls this stop, do not look for and
# kill start scripts: the old start script's cleanup could otherwise kill a newly started one.
_skip_start_kill=0
if [[ "${R2_STOP_FROM_CLEANUP:-0}" == "1" ]]; then
  _skip_start_kill=1
  echo "  R2_STOP_FROM_CLEANUP=1: 시작 스크립트 찾기·종료(pgrep, PID 파일) 건너뜀"
fi
_anc=" $$ "
_p="${PPID}"
while [[ -n "${_p}" && "${_p}" != "0" && "${_p}" != "1" ]]; do
  _anc+="${_p} "
  _p="$(ps -o ppid= -p "${_p}" 2>/dev/null | tr -d ' ')"
done
_is_anc() { [[ "${_anc}" == *" $1 "* ]]; }
pkill -f 'rviz2 -d /home/jetson/ROSMASTER-R2-fork/scripts/rviz/nav_saved_map.rviz' 2>/dev/null || true
if [[ "${_skip_start_kill}" != "1" ]]; then
for _spid in $(pgrep -f '/scripts/start_saved_map_nav.sh' 2>/dev/null); do
  _is_anc "${_spid}" && continue
  # The initial-pose waiter is a foreground "python3 -" child; bash runs its EXIT trap only after it ends.
  for _c in $(pgrep -P "${_spid}" 2>/dev/null); do
    if [[ "$(tr '\0' ' ' < "/proc/${_c}/cmdline" 2>/dev/null)" == "python3 - "* ]]; then
      kill "${_c}" 2>/dev/null || true
    fi
  done
  kill "${_spid}" 2>/dev/null || true
  pkill -TERM -P "${_spid}" -f topic_rate_wait.py 2>/dev/null || true
  # 2027-01-02: wait for its EXIT trap (calls this stop script) to finish before continuing.
  for _i in $(seq 1 450); do
    kill -0 "${_spid}" 2>/dev/null || break
    sleep 0.1
  done
  if kill -0 "${_spid}" 2>/dev/null; then
    echo "  시작 스크립트 pid ${_spid} 가 SIGTERM 뒤 45.0s 안에 끝나지 않음"
  fi
done
# 2027-01-02: also stop the start script recorded in its PID file (covers relative-path starts).
# Only killed if that PID is still a start_saved_map_nav.sh bash process and not an ancestor of this stop.
_start_pid_file=/tmp/r2_start_saved_map_nav.pid
if [[ -f "${_start_pid_file}" ]]; then
  _fp="$(tr -dc '0-9' < "${_start_pid_file}" 2>/dev/null || true)"
  if [[ -n "${_fp}" ]] && [[ -r "/proc/${_fp}/cmdline" ]]; then
    _fc="$(tr '\0' ' ' < "/proc/${_fp}/cmdline" 2>/dev/null)"
    if [[ "${_fc}" == *start_saved_map_nav.sh* ]] && ! _is_anc "${_fp}"; then
      for _c in $(pgrep -P "${_fp}" 2>/dev/null); do
        if [[ "$(tr '\0' ' ' < "/proc/${_c}/cmdline" 2>/dev/null)" == "python3 - "* ]]; then
          kill "${_c}" 2>/dev/null || true
        fi
      done
      echo "  시작 스크립트 정지 (pid 파일 ${_start_pid_file}): pid ${_fp}, cmdline: ${_fc}"
      kill "${_fp}" 2>/dev/null || true
      pkill -TERM -P "${_fp}" -f topic_rate_wait.py 2>/dev/null || true
      # Wait until it has exited, so its EXIT trap (which calls this stop script) finishes
      # before the caller continues; otherwise that trap could stop a newly starting stack.
      for _i in $(seq 1 450); do
        kill -0 "${_fp}" 2>/dev/null || break
        sleep 0.1
      done
      if kill -0 "${_fp}" 2>/dev/null; then
        echo "  시작 스크립트 pid ${_fp} 가 SIGTERM 뒤 45.0s 안에 끝나지 않음"
      fi
    elif [[ "${_fc}" != *start_saved_map_nav.sh* ]]; then
      echo "  pid 파일 ${_start_pid_file}: pid ${_fp} 는 start_saved_map_nav.sh 가 아님 (cmdline: ${_fc}), 건너뜀"
    fi
  fi
  rm -f "${_start_pid_file}"
fi
fi

# Motor stop moved above (2027-01-02): sent right after the driver is stopped and the serial is free.

rm -f /tmp/r2_serial_for_driver /tmp/r2_halt
: > /tmp/r2_status.txt 2>/dev/null || true
sleep 2
echo "Done."
