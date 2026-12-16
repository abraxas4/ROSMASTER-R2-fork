# -*- coding: utf-8 -*-
"""Mode logic of the R2 operator app, kept free of Qt and ROS so it can be unit tested.

The app only calls the repo scripts that already run the robot (scripts/*.sh, map_registry.py):
  navigation      start_saved_map_nav.sh --rviz          (active map in ~/maps/registry.json)
  mapping start   start_cartographer_continue.sh <pbstream of the active map>
  mapping finish  save_cartographer_map.sh (write_state -> yaml/pgm -> register as active)
                  -> kill the mapping wrapper without its trap -> R2_SKIP_MAP_SAVE=1 stop_robot_stack.sh
                  -> start_saved_map_nav.sh --rviz (now on the new map)
  stop            stop_robot_stack.sh (saves the map itself if Cartographer is running)
"""
from __future__ import annotations

import os
import re
import shlex
import signal
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Optional

HOME = Path.home()
REPO = Path(os.environ.get('GIT_REPO_PATH', HOME / 'ROSMASTER-R2-fork'))
SCRIPTS = REPO / 'scripts'
LOG_DIR = Path(os.environ.get('NAV_LOG_DIR', HOME / 'r2_exports' / 'nav_logs'))
BATTERY_SHM = Path('/dev/shm/r2_battery_v')   # written by the ros2_control stack (battery_osd.py reads it too)

# pgrep -f patterns
NAV_WRAPPER = 'scripts/start_saved_map_nav.sh'
MAP_WRAPPERS = ('scripts/start_cartographer_continue.sh', 'scripts/start_cartographer.sh')
CARTOGRAPHER = 'cartographer_ros/cartographer_node'
NAV2 = 'nav2_bt_navigator/bt_navigator'

# Lines printed by start_saved_map_nav.sh (Korean, as the script prints them)
NAV_WAIT_POSE = '[대기] RViz에서 2D Pose Estimate'
NAV_READY = '준비됨. 맵:'
SAVE_OK = re.compile(r'Saved Nav2 map: (\S+)')

MODE_IDLE, MODE_NAV, MODE_MAPPING, MODE_BUSY = 'idle', 'nav', 'mapping', 'busy'


def pids(pattern: str) -> list[int]:
    try:
        out = subprocess.run(['pgrep', '-f', pattern], capture_output=True, text=True, timeout=3).stdout
    except (OSError, subprocess.TimeoutExpired):
        return []
    own = os.getpid()
    return [int(p) for p in out.split() if p.isdigit() and int(p) != own]


def detect_mode() -> str:
    if pids(CARTOGRAPHER) or any(pids(w) for w in MAP_WRAPPERS):
        return MODE_MAPPING
    if pids(NAV_WRAPPER) or pids(NAV2):
        return MODE_NAV
    return MODE_IDLE


def parse_registry_env(text: str) -> dict[str, str]:
    """Parse `map_registry.py continue` output (KEY=shell-quoted value lines)."""
    env: dict[str, str] = {}
    for line in text.splitlines():
        if '=' not in line or not line[:1].isupper():
            continue
        key, _, val = line.partition('=')
        try:
            parts = shlex.split(val)
        except ValueError:
            continue
        env[key] = parts[0] if parts else ''
    return env


def active_map() -> dict[str, str]:
    """ACTIVE_MAP_ID / _NAME / _PBSTREAM / _YAML / _PGM of ~/maps/registry.json, {} if none."""
    try:
        r = subprocess.run(['python3', str(SCRIPTS / 'map_registry.py'), 'continue'],
                           capture_output=True, text=True, timeout=10)
    except (OSError, subprocess.TimeoutExpired):
        return {}
    return parse_registry_env(r.stdout)


def battery_v() -> Optional[float]:
    try:
        return float(BATTERY_SHM.read_text().split()[0])
    except (OSError, ValueError, IndexError):
        return None


@dataclass
class Step:
    """Result of one action step, shown in the app's log box."""
    ok: bool
    text: str


class Runner:
    """Starts the long-running scripts in their own session (they outlive the app) with output in one log."""

    def __init__(self, log: Callable[[str], None]):
        self.log = log
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        self.out_path = LOG_DIR / time.strftime('operator_%Y%m%d_%H%M%S.log')

    def _env(self) -> dict[str, str]:
        env = dict(os.environ)
        env.setdefault('ROS_DOMAIN_ID', '28')
        return env

    def start_bg(self, args: list[str]) -> int:
        with open(self.out_path, 'a', encoding='utf-8') as fh:
            fh.write(f'\n===== {time.strftime("%H:%M:%S")} start: {" ".join(args)}\n')
            fh.flush()
            p = subprocess.Popen(args, stdout=fh, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                 cwd=str(SCRIPTS), env=self._env(), start_new_session=True)
        self.log(f'시작: {" ".join(Path(a).name if "/" in a else a for a in args)} (pid {p.pid})')
        return p.pid

    def run(self, args: list[str], timeout: float, env_extra: Optional[dict[str, str]] = None) -> tuple[int, str]:
        env = self._env()
        env.update(env_extra or {})
        try:
            r = subprocess.run(args, capture_output=True, text=True, timeout=timeout, cwd=str(SCRIPTS), env=env)
            out, rc = r.stdout + r.stderr, r.returncode
        except subprocess.TimeoutExpired as e:
            def _s(x):
                return x.decode('utf-8', 'replace') if isinstance(x, bytes) else (x or '')
            out, rc = _s(e.stdout) + _s(e.stderr) + f'\n[timeout {timeout:.0f} s]', -1
        with open(self.out_path, 'a', encoding='utf-8') as fh:
            fh.write(f'\n===== {time.strftime("%H:%M:%S")} run: {" ".join(args)} rc={rc}\n{out}\n')
        return rc, out

    def tail(self, n_bytes: int = 4000) -> str:
        try:
            with open(self.out_path, 'rb') as fh:
                fh.seek(0, os.SEEK_END)
                fh.seek(max(0, fh.tell() - n_bytes))
                return fh.read().decode('utf-8', 'replace')
        except OSError:
            return ''


def stop_stack(run: Runner, skip_map_save: bool = False) -> Step:
    extra = {'R2_SKIP_MAP_SAVE': '1'} if skip_map_save else None
    rc, _ = run.run(['bash', str(SCRIPTS / 'stop_robot_stack.sh')], timeout=90, env_extra=extra)
    for _ in range(20):            # launch children can take a few seconds to exit
        if detect_mode() == MODE_IDLE:
            return Step(True, '스택 정지됨')
        time.sleep(0.5)
    return Step(rc == 0 and detect_mode() == MODE_IDLE, f'스택 정지 rc={rc}, 남은 모드={detect_mode()}')


def start_nav(run: Runner) -> Step:
    m = active_map()
    run.start_bg(['bash', str(SCRIPTS / 'start_saved_map_nav.sh'), '--rviz'])
    return Step(True, f'주행 시작: 지도 {m.get("ACTIVE_MAP_NAME") or m.get("ACTIVE_MAP_ID", "?")}')


def start_mapping(run: Runner) -> Step:
    m = active_map()
    pb = m.get('ACTIVE_MAP_PBSTREAM', '')
    if not pb or not Path(pb).is_file():
        return Step(False, f'이어 그릴 지도(pbstream)가 없습니다: "{pb}"')
    st = stop_stack(run)
    if not st.ok:
        return Step(False, '주행 스택을 내리지 못했습니다: ' + st.text)
    run.start_bg(['bash', str(SCRIPTS / 'start_cartographer_continue.sh'), pb])
    return Step(True, f'맵핑 시작: {Path(pb).name} 에 이어 그립니다')


def finish_mapping(run: Runner) -> Step:
    """Save first; only if the save registered a new active map, stop mapping and drive on it."""
    if not pids(CARTOGRAPHER):
        return Step(False, '맵핑이 돌고 있지 않습니다')
    before = active_map().get('ACTIVE_MAP_ID', '')
    rc, out = run.run(['bash', str(SCRIPTS / 'save_cartographer_map.sh')], timeout=180)
    saved = SAVE_OK.search(out)
    after = active_map()
    if rc != 0 or not saved or after.get('ACTIVE_MAP_ID', '') in ('', before):
        return Step(False, f'저장 실패 (rc={rc}). 맵핑은 계속 켜 둡니다. 다시 눌러 보세요.')
    # The mapping wrapper's trap would call stop_robot_stack.sh, which saves a second copy while
    # Cartographer is still alive. Kill only the wrapper (no trap), then stop with the save skipped.
    for w in MAP_WRAPPERS:
        for p in pids(w):
            try:
                os.kill(p, signal.SIGKILL)
            except OSError:
                pass
    st = stop_stack(run, skip_map_save=True)
    if not st.ok:
        return Step(False, f'새 지도 {after["ACTIVE_MAP_ID"]} 저장됨. 그러나 맵핑 정지 실패: {st.text}')
    run.start_bg(['bash', str(SCRIPTS / 'start_saved_map_nav.sh'), '--rviz'])
    return Step(True, f'새 지도 {after["ACTIVE_MAP_ID"]} 저장, 그 지도로 주행 시작')


def nav_phase(log_tail: str) -> str:
    """Last navigation phase seen in the run log: '' / 'wait_pose' / 'ready'."""
    i_ready, i_wait = log_tail.rfind(NAV_READY), log_tail.rfind(NAV_WAIT_POSE)
    if i_ready >= 0 and i_ready > i_wait:
        return 'ready'
    if i_wait >= 0:
        return 'wait_pose'
    return ''
