#!/usr/bin/env python3
"""Lightweight 1 Hz CPU/RSS sampler for Nav2 stack diagnostics.

Read-only: uses /proc (and optional tegrastats). No ROS node, no publishers,
no parameter changes, no motion commands.
"""

from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple

TARGETS = [
    "planner_server",
    "controller_server",
    "bt_navigator",
    "amcl",
    "behavior_server",
    "velocity_smoother",
    "Ackman_driver_R2",
    "ydlidar",
    "rosbag2",
    "rviz2",
]

# comm is truncated to 16 bytes including NUL (15 visible chars).
_COMM_PREFIX = (
    "planner_server",
    "controller_serv",
    "bt_navigator",
    "amcl",
    "behavior_server",
    "velocity_smooth",
    "Ackman_driver",
    "ydlidar",
    "rosbag2",
    "rviz2",
    "python3",
    "python",
    "ros2",
)

CLK_TCK = os.sysconf("SC_CLK_TCK") or 100
PAGE_SIZE = os.sysconf("SC_PAGE_SIZE") or 4096


def _parse_args() -> argparse.Namespace:
    user_home = str(Path.home())
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--log-dir", default=os.path.join(user_home, "r2_exports", "nav_logs"))
    p.add_argument("--run-ts", default="", help="Timestamp suffix shared with nav2_<ts>.log")
    p.add_argument("--interval", type=float, default=1.0, help="Sample period in seconds")
    p.add_argument("--pid-file", default="/tmp/r2_nav_perf_sampler.pid")
    p.add_argument("--tegrastats-pid-file", default="/tmp/r2_nav_tegrastats.pid")
    p.add_argument("--no-tegrastats", action="store_true")
    return p.parse_args()


def _write_pid(path: str, pid: int) -> None:
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="ascii") as f:
        f.write(f"{pid}\n")
    os.replace(tmp, path)


def _unlink(path: str) -> None:
    try:
        os.unlink(path)
    except FileNotFoundError:
        pass


def _cpu_times() -> Optional[Tuple[Tuple[int, int], List[Tuple[int, int]]]]:
    """Return ((total, idle), [(core_total, core_idle), ...]) from /proc/stat."""
    try:
        with open("/proc/stat", "r", encoding="ascii") as f:
            lines = f.readlines()
    except OSError:
        return None
    cores: List[Tuple[int, int]] = []
    overall: Optional[Tuple[int, int]] = None
    for line in lines:
        if not line.startswith("cpu"):
            break
        parts = line.split()
        # user nice system idle iowait irq softirq steal ...
        if len(parts) < 5:
            continue
        nums = [int(x) for x in parts[1:8]]
        while len(nums) < 7:
            nums.append(0)
        total = sum(nums)
        idle = nums[3] + nums[4]  # idle + iowait
        if parts[0] == "cpu":
            overall = (total, idle)
        else:
            cores.append((total, idle))
    if overall is None:
        return None
    return overall, cores


def _proc_cpu_ticks(pid: int) -> Optional[int]:
    """Sum utime+stime across all threads (leader /proc/pid/stat is one thread)."""
    task = f"/proc/{pid}/task"
    try:
        tids = os.listdir(task)
    except OSError:
        return None
    total = 0
    seen = False
    for tid in tids:
        try:
            with open(f"{task}/{tid}/stat", "rb") as f:
                data = f.read()
        except OSError:
            continue
        rp = data.rfind(b")")
        if rp < 0:
            continue
        rest = data[rp + 2 :].split()
        if len(rest) < 13:
            continue
        try:
            total += int(rest[11]) + int(rest[12])
            seen = True
        except ValueError:
            continue
    return total if seen else None


def _proc_rss_kb(pid: int) -> Optional[int]:
    try:
        with open(f"/proc/{pid}/statm", "r", encoding="ascii") as f:
            parts = f.read().split()
        if len(parts) < 2:
            return None
        return int(parts[1]) * PAGE_SIZE // 1024
    except OSError:
        return None


def _interesting_comm(comm: str) -> bool:
    if comm in ("python3", "python", "ros2"):
        return True
    for prefix in _COMM_PREFIX:
        if comm.startswith(prefix):
            return True
    return False


def _matches(name: str, comm: str, cmd: str) -> bool:
    if name == "planner_server":
        return comm.startswith("planner_server") or "/nav2_planner/planner_server" in cmd
    if name == "controller_server":
        return comm.startswith("controller_serv") or "/nav2_controller/controller_server" in cmd
    if name == "bt_navigator":
        return comm.startswith("bt_navigator") or "/nav2_bt_navigator/bt_navigator" in cmd
    if name == "amcl":
        return comm == "amcl" or "/nav2_amcl/amcl" in cmd
    if name == "behavior_server":
        return comm.startswith("behavior_server") or "/nav2_behaviors/behavior_server" in cmd
    if name == "velocity_smoother":
        return comm.startswith("velocity_smooth") or "/nav2_velocity_smoother/velocity_smoother" in cmd
    if name == "Ackman_driver_R2":
        return comm.startswith("Ackman_driver") or "Ackman_driver_R2" in cmd
    if name == "ydlidar":
        return comm.startswith("ydlidar") or "ydlidar_ros2_driver_node" in cmd
    if name == "rosbag2":
        if comm.startswith("rosbag2"):
            return True
        if "rosbag2_recorder" in cmd or "rosbag2_transport" in cmd:
            return True
        # Actual recorder, not record_mapping_bag.sh.
        padded = f" {cmd} "
        return " bag record " in padded or " bag\trecord " in padded
    if name == "rviz2":
        if comm == "rviz2":
            return True
        first = cmd.split(" ", 1)[0]
        return first.endswith("/rviz2") or first == "rviz2"
    return False


def _scan_pids() -> Dict[str, List[int]]:
    found: Dict[str, List[int]] = {name: [] for name in TARGETS}
    try:
        entries = os.listdir("/proc")
    except OSError:
        return found
    my_pid = os.getpid()
    for ent in entries:
        if not ent.isdigit():
            continue
        pid = int(ent)
        if pid == my_pid:
            continue
        try:
            with open(f"/proc/{pid}/comm", "r", encoding="utf-8", errors="replace") as f:
                comm = f.read().strip()
        except OSError:
            continue
        if not _interesting_comm(comm):
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                cmd = f.read().replace(b"\x00", b" ").decode("utf-8", "replace").strip()
        except OSError:
            cmd = ""
        for name in TARGETS:
            if _matches(name, comm, cmd):
                found[name].append(pid)
                break
    return found


TOP_N = 15
_SHORT_INTERPRETERS = ("python3", "python", "ros2", "bash", "sh")


def _all_proc_ticks() -> Dict[int, Tuple[int, int, str]]:
    """pid -> (utime+stime ticks of the whole process, rss_kb, comm) from /proc/<pid>/stat.

    One small read per process (no per-thread walk), so the sampler itself stays cheap.
    """
    out: Dict[int, Tuple[int, int, str]] = {}
    try:
        entries = os.listdir("/proc")
    except OSError:
        return out
    for ent in entries:
        if not ent.isdigit():
            continue
        try:
            with open(f"/proc/{ent}/stat", "r", encoding="utf-8", errors="replace") as f:
                raw = f.read()
        except OSError:
            continue
        lp = raw.find("(")
        rp = raw.rfind(")")
        if lp < 0 or rp < 0:
            continue
        comm = raw[lp + 1:rp]
        rest = raw[rp + 2:].split()
        try:
            ticks = int(rest[11]) + int(rest[12])  # fields 14, 15 = utime, stime
            rss_kb = int(rest[21]) * PAGE_SIZE // 1024  # field 24 = rss (pages)
        except (IndexError, ValueError):
            continue
        out[int(ent)] = (ticks, rss_kb, comm)
    return out


_NAME_CACHE: Dict[int, str] = {}


def _short_name(pid: int, comm: str) -> str:
    """comm, or the script/binary name for interpreters (read cmdline only for the top N)."""
    key = pid
    if key in _NAME_CACHE:
        return _NAME_CACHE[key]
    name = comm
    if comm in _SHORT_INTERPRETERS or comm.startswith("python"):
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                args = f.read().split(b"\x00")
            for a in args[1:]:
                t = a.decode("utf-8", "replace")
                if t and not t.startswith("-"):
                    name = os.path.basename(t)
                    break
            else:
                name = comm + " " + (args[1].decode("utf-8", "replace") if len(args) > 1 else "")
        except OSError:
            pass
    name = "".join(c if c not in ",;: \n\t" else "_" for c in name.strip())[:40]
    _NAME_CACHE[key] = name
    return name


def _pct(used: int, total: int) -> Optional[float]:
    if total <= 0:
        return None
    val = 100.0 * used / total
    if val < 0:
        return 0.0
    return val


def _fmt(val: Optional[float], digits: int = 1) -> str:
    if val is None:
        return ""
    return f"{val:.{digits}f}"


def _fmt_int(val: Optional[int]) -> str:
    if val is None:
        return ""
    return str(val)


def _wall_now() -> Tuple[int, str]:
    now = time.time()
    epoch_ms = int(now * 1000)
    local = time.localtime(now)
    ms = epoch_ms % 1000
    zone = time.strftime("%Z", local) or "KST"
    kst = time.strftime("%Y-%m-%d %H:%M:%S", local) + f".{ms:03d} {zone}"
    return epoch_ms, kst


def _start_tegrastats(log_path: Path, pid_file: str) -> Optional[subprocess.Popen]:
    exe = "/usr/bin/tegrastats"
    if not os.path.isfile(exe) or not os.access(exe, os.X_OK):
        return None
    # Foreground child + --logfile. Do not use --start/--stop (those affect
    # any tegrastats instance on the machine).
    try:
        proc = subprocess.Popen(
            [exe, "--interval", "1000", "--logfile", str(log_path)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
    except OSError as exc:
        print(f"warn: tegrastats not started: {exc}", file=sys.stderr)
        return None
    _write_pid(pid_file, proc.pid)
    return proc


class Sampler:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.tegra: Optional[subprocess.Popen] = None
        self.stop = False
        self.pid_file = args.pid_file
        self.tegra_pid_file = args.tegrastats_pid_file

    def request_stop(self, *_unused: object) -> None:
        self.stop = True

    def cleanup(self) -> None:
        if self.tegra is not None:
            try:
                if self.tegra.poll() is None:
                    self.tegra.terminate()
                    try:
                        self.tegra.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        self.tegra.kill()
            except OSError:
                pass
            self.tegra = None
        _unlink(self.tegra_pid_file)
        if self.pid_file:
            try:
                with open(self.pid_file, "r", encoding="ascii") as f:
                    stored = f.read().strip()
                if stored == str(os.getpid()):
                    _unlink(self.pid_file)
            except OSError:
                pass

    def run(self) -> int:
        log_dir = Path(self.args.log_dir)
        log_dir.mkdir(parents=True, exist_ok=True)
        run_ts = self.args.run_ts or time.strftime("%Y%m%d_%H%M%S")
        csv_path = log_dir / f"perf_{run_ts}.csv"
        if self.pid_file:
            _write_pid(self.pid_file, os.getpid())

        if not self.args.no_tegrastats:
            tegra_log = log_dir / f"tegrastats_{run_ts}.log"
            self.tegra = _start_tegrastats(tegra_log, self.tegra_pid_file)

        header_cols = [
            "epoch_ms",
            "kst",
            "cpu_total_pct",
            "cpu_core_max_pct",
            "load1",
            "load5",
            "load15",
        ]
        for name in TARGETS:
            header_cols.append(f"{name}_cpu")
            header_cols.append(f"{name}_rss_kb")
        # 2026-12-11 (user approved): columns appended AFTER the old ones (old CSVs stay comparable).
        header_cols += ["all_proc_cpu_sum", "logged_cpu_sum", "unlogged_cpu", "top15"]

        with open(csv_path, "w", encoding="utf-8", buffering=1) as out:
            out.write(
                "# nav_perf_sampler.py interval="
                f"{self.args.interval}s. "
                "cpu_total_pct: 0-100 system utilization (all cores). "
                "cpu_core_max_pct: 0-100 busiest core. "
                "<name>_cpu: percent of one core over the last interval "
                "(may exceed 100 if multi-threaded). "
                "<name>_rss_kb: RSS in kB. Empty process fields mean not found. "
                "all_proc_cpu_sum: sum of %CPU (percent of one core) over ALL processes; "
                "logged_cpu_sum: sum of the <name>_cpu columns; unlogged_cpu = difference; "
                f"top15: top {TOP_N} processes by %CPU as pid:name:cpu:rss_kb joined by ';'.\n"
            )
            out.write(",".join(header_cols) + "\n")
            out.flush()

            prev_cpu = _cpu_times()
            prev_pids = _scan_pids()
            prev_ticks: Dict[int, int] = {}
            for pids in prev_pids.values():
                for pid in pids:
                    ticks = _proc_cpu_ticks(pid)
                    if ticks is not None:
                        prev_ticks[pid] = ticks
            prev_all = _all_proc_ticks()
            prev_mono = time.monotonic()
            interval = max(0.2, float(self.args.interval))
            next_t = prev_mono + interval

            while not self.stop:
                # Sleep in short slices so SIGTERM is noticed quickly.
                while not self.stop:
                    now = time.monotonic()
                    remain = next_t - now
                    if remain <= 0:
                        break
                    time.sleep(min(0.1, remain))
                if self.stop:
                    break
                sample_mono = time.monotonic()
                elapsed = sample_mono - prev_mono
                if elapsed <= 0:
                    next_t += interval
                    continue

                cpu = _cpu_times()
                epoch_ms, wall = _wall_now()
                try:
                    load1, load5, load15 = os.getloadavg()
                except OSError:
                    load1 = load5 = load15 = float("nan")

                total_pct: Optional[float] = None
                core_max: Optional[float] = None
                if cpu is not None and prev_cpu is not None:
                    (tot, idle), cores = cpu
                    (ptot, pidle), pcores = prev_cpu
                    total_pct = _pct((tot - ptot) - (idle - pidle), tot - ptot)
                    core_pcts: List[float] = []
                    for i, (ctot, cidle) in enumerate(cores):
                        if i >= len(pcores):
                            break
                        pt, pi = pcores[i]
                        pct = _pct((ctot - pt) - (cidle - pi), ctot - pt)
                        if pct is not None:
                            core_pcts.append(pct)
                    if core_pcts:
                        core_max = max(core_pcts)

                pids_now = _scan_pids()
                ticks_now: Dict[int, int] = {}
                proc_cpu: Dict[str, Optional[float]] = {}
                proc_rss: Dict[str, Optional[int]] = {}
                for name in TARGETS:
                    cpu_sum = 0.0
                    rss_sum = 0
                    have_cpu = False
                    have_rss = False
                    for pid in pids_now.get(name, []):
                        ticks = _proc_cpu_ticks(pid)
                        rss = _proc_rss_kb(pid)
                        if ticks is not None:
                            ticks_now[pid] = ticks
                            if pid in prev_ticks:
                                delta = ticks - prev_ticks[pid]
                                if delta < 0:
                                    delta = ticks  # wrap or pid reuse; use current window
                                cpu_sum += 100.0 * delta / (CLK_TCK * elapsed)
                                have_cpu = True
                        if rss is not None:
                            rss_sum += rss
                            have_rss = True
                    proc_cpu[name] = cpu_sum if have_cpu else None
                    proc_rss[name] = rss_sum if have_rss else None

                now_all = _all_proc_ticks()
                cpu_by_pid: List[Tuple[float, int, int, str]] = []
                for apid, (aticks, arss, acomm) in now_all.items():
                    if apid in prev_all:
                        d = aticks - prev_all[apid][0]
                        if d < 0:
                            d = 0
                    else:
                        d = 0  # new process: no baseline yet
                    cpu_by_pid.append((100.0 * d / (CLK_TCK * elapsed), apid, arss, acomm))
                all_sum = sum(c[0] for c in cpu_by_pid)
                logged_sum = sum(v for v in proc_cpu.values() if v is not None)
                cpu_by_pid.sort(reverse=True)
                top15 = ";".join(
                    f"{apid}:{_short_name(apid, acomm)}:{pcpu:.1f}:{arss}"
                    for pcpu, apid, arss, acomm in cpu_by_pid[:TOP_N]
                )
                if len(_NAME_CACHE) > 4096:
                    _NAME_CACHE.clear()
                prev_all = now_all

                row = [
                    str(epoch_ms),
                    wall,
                    _fmt(total_pct),
                    _fmt(core_max),
                    _fmt(load1, 2) if load1 == load1 else "",
                    _fmt(load5, 2) if load5 == load5 else "",
                    _fmt(load15, 2) if load15 == load15 else "",
                ]
                for name in TARGETS:
                    row.append(_fmt(proc_cpu[name]))
                    row.append(_fmt_int(proc_rss[name]))
                row += [_fmt(all_sum), _fmt(logged_sum), _fmt(all_sum - logged_sum), top15]
                out.write(",".join(row) + "\n")
                out.flush()

                prev_cpu = cpu
                prev_ticks = ticks_now
                prev_mono = sample_mono
                next_t += interval
                # If we fell more than one interval behind, skip catch-up bursts.
                if next_t < time.monotonic() - interval:
                    next_t = time.monotonic() + interval

        return 0


def main() -> int:
    args = _parse_args()
    sampler = Sampler(args)
    signal.signal(signal.SIGINT, sampler.request_stop)
    signal.signal(signal.SIGTERM, sampler.request_stop)
    try:
        return sampler.run()
    finally:
        sampler.cleanup()


if __name__ == "__main__":
    sys.exit(main())
