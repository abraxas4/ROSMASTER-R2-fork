#!/usr/bin/env python3
"""Always-on-top battery percent for the Ubuntu desktop. One instance.

Voltage comes from MCU auto-report (FUNC_REPORT_SPEED byte / 10).
Keeps a receive thread on /dev/myserial unless mapping/patrol needs the port
(/tmp/r2_serial_for_driver). Then it switches to ROS /voltage.
CPU note (2026-12-11, user approved): while the stack is up (flag present) and this process
holds no serial port, the serial-owner scan of /proc/*/fd runs every 10 s (was every 0.5 s,
~61 ms CPU per scan, ~20 % of a core) and the window tick is 2000 ms (was 400 ms). The battery %
stays on screen from the ROS /voltage topic. Mode changes are logged in battery_osd.log
('serial owner scan period ...', 'tick period ...').
2026-12-12 (user approved, [pt366u]): with the ros2_control driver nothing publishes /voltage, so the
window froze ("N초 전"). While the stack is up (flag present) and this process holds no serial port,
the voltage is read at every window tick (2000 ms) from /dev/shm/r2_battery_v, which the
yahboom_r2_hardware system plugin rewrites at ~1 Hz ("12.3\n", 0.1 V steps, atomic rename). One log
line is written when the source switches to it. If that file is missing/stale/unreadable for
SHM_STALE_CLOSE_S (30 s) while the stack is up, the window is closed (log line) instead of staying
frozen.
Diagnostic logs: ~/.ros/r2_logs/battery_osd.log and serial_owner.log
(RotatingFileHandler, 1MB x 5). Applied on the next process start.
"""

from __future__ import annotations

import fcntl
import os
import sys
import threading
import time
import traceback
from pathlib import Path

LOCK_PATH = '/tmp/r2_battery_osd.lock'
DRIVER_FLAG = '/tmp/r2_serial_for_driver'
TICK_MS_DEFAULT = 400
TICK_MS_STACK_UP = 2000
SCAN_S_DEFAULT = 0.5   # serial-owner scan period, stack down
SCAN_S_STACK_UP = 10.0  # stack up and car None (user approved 2026-12-11 13:01)
STATUS_FILE = '/tmp/r2_status.txt'
SHM_FILE = '/dev/shm/r2_battery_v'   # written ~1 Hz by yahboom_r2_hardware (r2_system.cpp)
SHM_FRESH_S = 5.0                    # file mtime older than this = stale
SHM_STALE_CLOSE_S = 30.0             # stale/missing this long while stack is up -> close the window
SERIAL_DEVICE = '/dev/myserial'
HOLD_WARN_INTERVAL_S = 10.0

# 3셀 리튬(3S) 대략 곡선. 전압(팩) → %.
_LIPO_3S = (
    (9.90, 0), (10.20, 8), (10.50, 20), (10.80, 38),
    (11.10, 52), (11.40, 66), (11.70, 78), (12.00, 88),
    (12.30, 96), (12.60, 100),
)

try:
    import serial_owner_check as _soc
except Exception:  # pragma: no cover - keep OSD up even if helper is missing
    _soc = None


def _loggers():
    if _soc is None:
        return None, None
    osd = _soc.setup_logger('battery_osd', 'battery_osd.log')
    own = _soc.setup_logger('r2.serial_owner', 'serial_owner.log')
    return osd, own


LOG, OWNER_LOG = _loggers()


def _diag(level: str, msg: str, also_owner: bool = False) -> None:
    log = LOG
    if log is None:
        return
    getattr(log, level, log.info)(msg)
    if also_owner and OWNER_LOG is not None and OWNER_LOG is not log:
        getattr(OWNER_LOG, level, OWNER_LOG.info)(msg)


def pct_from_volts(v: float) -> int:
    if v <= 0.1:
        return -1
    if v <= _LIPO_3S[0][0]:
        return 0
    if v >= _LIPO_3S[-1][0]:
        return 100
    for (v0, p0), (v1, p1) in zip(_LIPO_3S, _LIPO_3S[1:]):
        if v <= v1:
            t = (v - v0) / (v1 - v0)
            return int(round(p0 + t * (p1 - p0)))
    return 100


def format_line(v: float, charge: str) -> str:
    p = pct_from_volts(v)
    if p < 0:
        return '배터리 --'
    if charge == 'charging':
        tag = '충전 중'
    elif charge == 'idle':
        tag = '충전 안 함'
    else:
        tag = '상태 확인 중'
    return f'배터리 {p:3d}%   {v:4.1f}V   {tag}'


def read_status() -> str:
    try:
        return Path(STATUS_FILE).read_text(encoding='utf-8').strip()
    except Exception:
        return ''


def take_lock():
    fh = open(LOCK_PATH, 'w')
    try:
        fcntl.flock(fh, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        fh.close()
        return None
    fh.write(str(os.getpid()))
    fh.flush()
    return fh


class VoltageSource:
    def __init__(self) -> None:
        self.volts = 0.0
        self.updated_at = 0.0
        self.charge = 'unknown'
        self._lock = threading.Lock()
        self._ros_ok = False
        self._ros_seen = 0.0
        self._car = None
        self._hist: list[tuple[float, float]] = []
        self._flag_present = os.path.exists(DRIVER_FLAG)
        self._shm_bad_since = 0.0
        self._shm_state = 'unknown'
        self._source = 'none'
        self._last_hold_warn = 0.0
        self._scan_s = SCAN_S_DEFAULT
        self._last_scan_mono = 0.0
        self._serial_thread: threading.Thread | None = None
        self._ros_thread: threading.Thread | None = None
        self._ros_thread = threading.Thread(target=self._ros_loop, name='osd-ros', daemon=True)
        self._serial_thread = threading.Thread(target=self._serial_loop, name='osd-serial', daemon=True)
        self._ros_thread.start()
        self._serial_thread.start()

    def get(self) -> tuple[float, float, str]:
        with self._lock:
            return self.volts, self.updated_at, self.charge

    def _set(self, v: float) -> None:
        v = float(v)
        now = time.time()
        with self._lock:
            self._hist.append((now, v))
            cutoff = now - 240.0
            self._hist = [(t, x) for t, x in self._hist if t >= cutoff]
            vals = [x for _, x in self._hist[-20:]]
            self.volts = sorted(vals)[len(vals) // 2]
            self.updated_at = now
            self.charge = self._charge_locked(now)

    def _charge_locked(self, now: float) -> str:
        """Latch charge state. MCU voltage is 0.1V steps; charging can sit still."""
        prev = self.charge
        if len(self._hist) < 10:
            return prev
        old = [x for t, x in self._hist if now - 180.0 <= t <= now - 90.0]
        new = [x for t, x in self._hist if t >= now - 25.0]
        if not new:
            return prev
        new_m = sorted(new)[len(new) // 2]
        if new_m >= 12.35:
            return 'charging'
        if not old:
            return prev
        old_m = sorted(old)[len(old) // 2]
        if new_m - old_m >= 0.09:
            return 'charging'
        if old_m - new_m >= 0.09:
            return 'idle'
        return prev

    def car_held(self) -> bool:
        return self._car is not None

    def poll_shm(self) -> str:
        """Read SHM_FILE once (window tick, stack up, car not held). Returns ok/missing/stale/bad."""
        now = time.time()
        try:
            st = os.stat(SHM_FILE)
            age = now - st.st_mtime
            txt = Path(SHM_FILE).read_text(encoding='utf-8').strip()
            v = float(txt)
        except FileNotFoundError:
            state, detail = 'missing', 'file not found'
        except Exception as e:
            state, detail = 'bad', f'read/parse failed: {e!r}'
        else:
            if age > SHM_FRESH_S:
                state, detail = 'stale', f'mtime age {age:.1f}s > {SHM_FRESH_S}s value={txt!r}'
            elif v <= 0.2:
                state, detail = 'bad', f'value {txt!r} <= 0.2'
            else:
                self._set(v)
                self._set_source(SHM_FILE)
                self._shm_bad_since = 0.0
                return 'ok'
        if not self._shm_bad_since:
            self._shm_bad_since = now
            _diag('warning', f'{SHM_FILE} {state}: {detail} (window closes after {SHM_STALE_CLOSE_S:.0f}s of this)')
        self._shm_state = state
        return state

    def shm_bad_for(self) -> float:
        return time.time() - self._shm_bad_since if self._shm_bad_since else 0.0

    def _owners(self) -> str:
        if _soc is None:
            return 'helper-unavailable'
        try:
            return _soc.format_owners(_soc.list_serial_owners(SERIAL_DEVICE))
        except Exception as e:
            return f'owner-check-failed:{e}'

    def _shm(self) -> str:
        if _soc is None:
            return '/dev/shm/r2_battery_v unknown'
        try:
            return _soc.format_shm(_soc.shm_battery_state())
        except Exception as e:
            return f'shm-check-failed:{e}'

    def _thread_state(self) -> str:
        def st(t: threading.Thread | None) -> str:
            if t is None:
                return 'none'
            return f'{t.name}:{"alive" if t.is_alive() else "dead"} ident={t.ident}'
        return f'serial({st(self._serial_thread)}) ros({st(self._ros_thread)})'

    def _set_source(self, src: str) -> None:
        prev = self._source
        if src == prev:
            return
        self._source = src
        _diag('info', f'voltage source {prev} -> {src}; shm={self._shm()}', also_owner=True)

    def _warn_hold(self, reason: str) -> None:
        now = time.time()
        if now - self._last_hold_warn < HOLD_WARN_INTERVAL_S:
            return
        self._last_hold_warn = now
        _diag(
            'warning',
            'flag present but serial may still be held: '
            f'{reason}; car={"yes" if self._car is not None else "no"} '
            f'ros_ok={self._ros_ok} owners={self._owners()} {self._thread_state()}',
            also_owner=True,
        )

    def _serial_handles(self, obj):
        """Pyserial-like objects on a Rosmaster (or similar) instance."""
        handles = []
        for name in ('ser', '_ser', 'serial', 'usart'):
            handle = getattr(obj, name, None)
            if handle is not None and handle not in handles:
                handles.append(handle)
        return handles

    def _close_serial_handle(self, handle) -> tuple[bool, str]:
        try:
            closer = getattr(handle, 'close', None)
            if callable(closer):
                closer()
            return True, ''
        except Exception as e:
            return False, f'{type(e).__name__}: {e}'

    def _close_own_serial_fds(self) -> list[int]:
        """Last resort: close this process's leftover fds on the MCU port."""
        closed: list[int] = []
        if _soc is None:
            return closed
        try:
            owners = _soc.list_serial_owners(SERIAL_DEVICE)
        except Exception:
            return closed
        for o in owners:
            if o.get('pid') != os.getpid():
                continue
            try:
                fd = int(o['fd'])
            except (TypeError, ValueError, KeyError):
                continue
            try:
                os.close(fd)
                closed.append(fd)
                _diag('info', f'closed leftover serial fd={fd} -> {o.get("fd_target")}')
            except OSError as e:
                _diag('warning', f'failed to close leftover serial fd={fd}: {e}')
        return closed

    def _close_car(self) -> None:
        # Rosmaster has no close(); __del__ closes self.ser, but
        # create_receive_threading() keeps a self reference so del is not
        # enough and the fd stays open. Close ser explicitly; if this pid
        # still holds the port, close leftover fds.
        car = self._car
        self._car = None
        close_ok = True
        close_exc = ''
        still = False
        if car is not None:
            attrs = [name for name in ('close', 'ser', '_ser', 'serial', 'usart')
                     if hasattr(car, name)]
            _diag(
                'info',
                f'serial close begin type={type(car).__name__} attrs={attrs} '
                f'owners_before={self._owners()}',
            )
            try:
                # Do NOT disable MCU auto-report here: the driver (Ackman_driver_R2)
                # never re-enables it, so /vel_raw and /imu/data_raw would read 0.
                closer = getattr(car, 'close', None)
                if callable(closer):
                    try:
                        closer()
                    except Exception as e:
                        close_ok = False
                        close_exc = f'{type(e).__name__}: {e}'
                for handle in self._serial_handles(car):
                    ok, err = self._close_serial_handle(handle)
                    if not ok:
                        close_ok = False
                        if err:
                            close_exc = (close_exc + '; ' if close_exc else '') + err
            except Exception as e:
                close_ok = False
                close_exc = f'{type(e).__name__}: {e}'
            time.sleep(0.1)
        else:
            held = False
            if _soc is not None:
                try:
                    held = _soc.self_holds_port(_soc.list_serial_owners(SERIAL_DEVICE))
                except Exception:
                    held = False
            if not held:
                return
            _diag(
                'info',
                f'serial close begin (leftover fds, car already None) '
                f'owners_before={self._owners()}',
            )

        owners = self._owners()
        if _soc is not None:
            try:
                still = _soc.self_holds_port(_soc.list_serial_owners(SERIAL_DEVICE))
            except Exception:
                still = False
        if still:
            leftover = self._close_own_serial_fds()
            time.sleep(0.05)
            if _soc is not None:
                try:
                    still = _soc.self_holds_port(_soc.list_serial_owners(SERIAL_DEVICE))
                except Exception:
                    still = False
            owners = self._owners()
            if leftover:
                _diag(
                    'info',
                    f'closed leftover serial fds={leftover} still={still} '
                    f'owners_after={owners}',
                )
        if close_ok and not still:
            _diag('info', f'serial close done owners_after={owners}')
        else:
            _diag(
                'warning',
                f'serial close incomplete ok={close_ok} exc={close_exc or "none"} '
                f'self_still_holds={still} owners_after={owners} {self._thread_state()}',
                also_owner=True,
            )

    def _ros_loop(self) -> None:
        try:
            import rclpy
            from rclpy.node import Node
            from std_msgs.msg import Float32
        except Exception as e:
            _diag('warning', f'rclpy import failed; /voltage source unavailable: {e}')
            return
        _diag('info', 'ros loop starting, will subscribe to /voltage')
        while True:
            try:
                if not rclpy.ok():
                    rclpy.init()
                node = Node('battery_osd')

                def on_v(msg: Float32) -> None:
                    if msg.data > 0.2:
                        self._set(msg.data)
                        was = self._ros_ok
                        self._ros_ok = True
                        self._ros_seen = time.time()
                        if not was:
                            _diag('info', f'/voltage received data={msg.data:.2f}')
                        self._set_source('voltage_topic')

                node.create_subscription(Float32, '/voltage', on_v, 10)
                while rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.5)
                    if time.time() - self._ros_seen > 8.0:
                        if self._ros_ok:
                            _diag('info', '/voltage stale >8s, ros_ok -> False')
                        self._ros_ok = False
            except Exception as e:
                if self._ros_ok:
                    _diag('warning', f'ros loop exception: {e}')
                self._ros_ok = False
                time.sleep(2.0)

    def _note_flag(self, present: bool) -> None:
        if present == self._flag_present:
            return
        prev = self._flag_present
        self._flag_present = present
        flag_txt = 'present' if present else 'absent'
        prev_txt = 'present' if prev else 'absent'
        extra = ''
        if _soc is not None:
            try:
                extra = f' { _soc.format_flag(_soc.flag_state()) }'
            except Exception:
                extra = ''
        _diag(
            'info',
            f'driver flag {prev_txt} -> {flag_txt};{extra} car={"yes" if self._car is not None else "no"} '
            f'ros_ok={self._ros_ok} source={self._source} owners={self._owners()} shm={self._shm()} '
            f'{self._thread_state()}',
            also_owner=True,
        )

    def _serial_loop(self) -> None:
        _diag('info', f'serial loop starting device={SERIAL_DEVICE}')
        while True:
            flag_now = os.path.exists(DRIVER_FLAG)
            self._note_flag(flag_now)
            # 2026-12-11 (user approved 13:01): while the driver stack is up and this process
            # holds no serial port (car None), the /proc/*/fd ownership scan (61 ms CPU per call,
            # measured, ~20 % of a core at 2 scans / 0.62 s) runs every SCAN_S_STACK_UP seconds
            # instead of every 0.5 s. The battery % keeps coming from the ROS voltage topic
            # (osd-ros thread, unaffected). If the car is held, closing it is NOT delayed.
            want_scan_s = SCAN_S_STACK_UP if (flag_now and self._car is None) else SCAN_S_DEFAULT
            if want_scan_s != self._scan_s:
                _diag(
                    'info',
                    f'serial owner scan period {self._scan_s} s -> {want_scan_s} s '
                    f'(reason: driver flag {"present" if flag_now else "absent"}, '
                    f'car={"held" if self._car is not None else "none"}, '
                    f'ros_ok={self._ros_ok}; battery % from ROS voltage while stack is up)',
                )
                self._scan_s = want_scan_s
                self._last_scan_mono = 0.0  # scan right away on a mode change
            if flag_now and self._car is None and want_scan_s > SCAN_S_DEFAULT:
                if time.monotonic() - self._last_scan_mono < want_scan_s:
                    time.sleep(0.5)
                    continue
                self._last_scan_mono = time.monotonic()
            if flag_now or self._ros_ok:
                if flag_now:
                    held = self._car is not None
                    if not held and _soc is not None:
                        try:
                            held = _soc.self_holds_port(_soc.list_serial_owners(SERIAL_DEVICE))
                        except Exception:
                            held = False
                    if held:
                        self._warn_hold('close attempted because flag is present')
                self._close_car()
                time.sleep(0.5)
                continue
            try:
                if self._car is None:
                    _diag('info', f'serial open begin device={SERIAL_DEVICE} owners={self._owners()}')
                    from Rosmaster_Lib import Rosmaster
                    car = Rosmaster(car_type=5, com=SERIAL_DEVICE)
                    car.create_receive_threading()
                    try:
                        car.set_auto_report_state(True, False)
                    except Exception as e:
                        _diag('warning', f'set_auto_report_state failed (continuing): {e}')
                    time.sleep(0.4)
                    self._car = car
                    _diag(
                        'info',
                        f'serial open success owners={self._owners()} flag={os.path.exists(DRIVER_FLAG)}',
                        also_owner=True,
                    )
                v = self._car.get_battery_voltage()
                if v and v > 0.2:
                    self._set(v)
                    self._set_source('serial')
            except Exception as e:
                _diag(
                    'warning',
                    f'serial open/read failed: {type(e).__name__}: {e} owners={self._owners()}\n'
                    + traceback.format_exc(),
                )
                self._close_car()
            time.sleep(0.5)


def run_gui(src: VoltageSource) -> None:
    import tkinter as tk

    root = tk.Tk()
    root.title('R2 배터리')
    root.attributes('-topmost', True)
    root.resizable(False, False)
    root.configure(bg='#111827')
    try:
        root.attributes('-type', 'utility')
    except tk.TclError:
        pass
    bat = tk.Label(
        root, text=format_line(0.0, 'unknown'), font=('Noto Sans CJK KR', 16, 'bold'),
        fg='#f8fafc', bg='#111827', padx=14, pady=6,
    )
    bat.pack()
    err = tk.Label(
        root, text='', font=('Noto Sans CJK KR', 13, 'bold'),
        fg='#fbbf24', bg='#111827', padx=14, pady=4, wraplength=360, justify='left',
    )
    err.pack()

    def place() -> None:
        root.update_idletasks()
        w = root.winfo_width()
        sw = root.winfo_screenwidth()
        root.geometry(f'+{max(24, sw - w - 28)}+18')

    color_mode = {'v': 'green'}
    tick_ms = {'v': TICK_MS_DEFAULT}

    def tick() -> None:
        # Stack up (driver flag) and no serial port held here: voltage from /dev/shm/r2_battery_v.
        if os.path.exists(DRIVER_FLAG) and not src.car_held():
            if src.poll_shm() != 'ok' and not src._ros_ok and src.shm_bad_for() >= SHM_STALE_CLOSE_S:
                _diag('warning',
                      f'closing battery window: {SHM_FILE} {src._shm_state} for {src.shm_bad_for():.0f}s '
                      'while the stack is up (a frozen window is worse than none)',
                      also_owner=True)
                root.destroy()
                return
        v, ts, charge = src.get()
        p = pct_from_volts(v)
        age = time.time() - ts if ts else 1e9
        if p < 0:
            fg = '#94a3b8'
        elif p <= 12:
            fg = '#f87171'
            color_mode['v'] = 'red'
        else:
            # Hysteresis so 26%↔32% does not flip yellow/green every 0.1V.
            if color_mode['v'] == 'yellow':
                if p >= 34:
                    color_mode['v'] = 'green'
            else:
                if p <= 24:
                    color_mode['v'] = 'yellow'
            fg = '#fbbf24' if color_mode['v'] == 'yellow' else '#4ade80'
        live = '●' if age < 5.0 else '○'
        bat.config(text=f'{live}  {format_line(v, charge)}', fg=fg)
        st = read_status()
        if st:
            extra = st
        elif age > 8.0 and p >= 0:
            extra = f'마지막 값 · {int(age)}초 전 (실시간 아님)'
        else:
            extra = ''
        err.config(text=extra)
        # 2026-12-11 (user approved 12:33): refresh every 2000 ms while the driver stack is up
        # (/tmp/r2_serial_for_driver exists), 400 ms otherwise. One log line per switch.
        want = TICK_MS_STACK_UP if os.path.exists(DRIVER_FLAG) else TICK_MS_DEFAULT
        if want != tick_ms['v']:
            _diag(
                'info',
                f'tick period {tick_ms["v"]} ms -> {want} ms '
                f'(reason: driver flag {DRIVER_FLAG} '
                f'{"present: stack up" if want == TICK_MS_STACK_UP else "absent: stack down"})',
            )
            tick_ms['v'] = want
        root.after(tick_ms['v'], tick)

    root.after(100, place)
    root.after(200, tick)
    root.mainloop()


def run_text(src: VoltageSource) -> None:
    while True:
        v, _, charge = src.get()
        print(format_line(v, charge), flush=True)
        time.sleep(2.0)


def main() -> int:
    src_path = os.path.abspath(__file__)
    flag_now = os.path.exists(DRIVER_FLAG)
    _diag(
        'info',
        f'start pid={os.getpid()} file={src_path} flag={"present" if flag_now else "absent"} '
        f'device={SERIAL_DEVICE} argv={sys.argv!r}',
        also_owner=True,
    )
    if _soc is not None:
        try:
            _diag('info', f'at start owners={_soc.format_owners(_soc.list_serial_owners(SERIAL_DEVICE))} '
                  f'{_soc.format_flag(_soc.flag_state())} {_soc.format_shm(_soc.shm_battery_state())}',
                  also_owner=True)
        except Exception as e:
            _diag('warning', f'owner check at start failed: {e}')
    lock = take_lock()
    if lock is None:
        _diag('info', f'lock busy at {LOCK_PATH}; another instance running, exiting')
        return 0
    src = VoltageSource()
    try:
        run_gui(src)
    except Exception as e:
        _diag('warning', f'gui failed, falling back to text: {e}')
        run_text(src)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
