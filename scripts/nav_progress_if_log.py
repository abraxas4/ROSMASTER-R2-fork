#!/usr/bin/env python3
"""Log the variables Humble 1.1.18 SimpleProgressChecker::check() uses.

Read-only. No publishers, no parameter changes, no cmd_vel, no Goal.

Installed check():

    if ((!baseline_pose_set_) || (isRobotMovedEnough(current_pose2d))) {
      resetBaselinePose(current_pose2d);
      return true;
    }
    return !((clock_->now() - baseline_time_) > time_allowance_);

isRobotMovedEnough: hypot(x-x0, y-y0) > required_movement_radius.
Pose is ControllerServer::getRobotPose() = local_costmap robot pose
(global_frame=odom). This replica uses /odom (same frame). It is not
Nav2's plugin. Replica baseline resets when the Nav2 log shows
"Received a goal, begin computing control effort", which is when
controller_server calls progress_checker_->reset().

While follow_path is active, one PROG line per second, and immediately
when the replica would return false, and again when Nav2 logs
"Failed to make progress". Lines go to --out and --events so they
are at the end of the event log.
"""

from __future__ import annotations

import argparse
import math
import os
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time


def _now_wall() -> str:
    t = time.time()
    return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t)) + f".{int((t % 1) * 1000):03d} KST"


class ProgressIfLog(Node):
    def __init__(self, out_path: Path, nav2_log: Path, events_path: Path, radius: float, allowance: float):
        super().__init__("r2_progress_if_log")
        self.out_path = out_path
        self.events_path = events_path
        self.nav2_log = nav2_log
        self.radius = radius
        self.allowance = allowance

        self._lock = threading.Lock()
        self.baseline_set = False
        self.bx = 0.0
        self.by = 0.0
        self.btime = None
        self.cx = 0.0
        self.cy = 0.0
        self.odom_t = None
        self.odom_vx = float("nan")
        self.odom_wz = float("nan")
        self.cmd_lx = float("nan")
        self.cmd_az = float("nan")
        self.cmd_stamp = 0.0
        self.vr_lx = float("nan")
        self.vr_az = float("nan")
        self.vr_stamp = 0.0
        self.following = False
        self.last_periodic = 0.0
        self.last_fail_log = 0.0
        self.pre_reset_dist = float("nan")

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        self.create_subscription(Odometry, "/odom", self._on_odom, qos)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, qos)
        self.create_subscription(Twist, "/vel_raw", self._on_vel_raw, qos)
        self.create_subscription(Twist, "/vel_raw", self._on_vel_raw, qos_profile_sensor_data)

        self._append(
            f"# nav_progress_if_log.py out={out_path}\n"
            f"# nav2_log={nav2_log}\n"
            f"# Humble 1.1.18 SimpleProgressChecker::check replica "
            f"radius={radius} allowance={allowance} pose=/odom "
            f"(local_costmap global_frame=odom)\n"
            f"# read-only: no publishers\n"
        )
        threading.Thread(target=self._tail_nav2, daemon=True).start()

    def _append(self, line: str) -> None:
        if not line.endswith("\n"):
            line += "\n"
        with open(self.out_path, "a", encoding="utf-8") as f:
            f.write(line)
        with open(self.events_path, "a", encoding="utf-8") as f:
            f.write(line)

    def _age(self, stamp: float) -> str:
        if stamp <= 0.0:
            return "never"
        return f"{time.time() - stamp:.2f}s"

    def _on_cmd(self, msg: Twist) -> None:
        with self._lock:
            self.cmd_lx = msg.linear.x
            self.cmd_az = msg.angular.z
            self.cmd_stamp = time.time()

    def _on_vel_raw(self, msg: Twist) -> None:
        with self._lock:
            self.vr_lx = msg.linear.x
            self.vr_az = msg.angular.z
            self.vr_stamp = time.time()

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        tw = msg.twist.twist
        stamp = Time.from_msg(msg.header.stamp)
        with self._lock:
            self.cx = p.x
            self.cy = p.y
            self.odom_t = stamp
            self.odom_vx = tw.linear.x
            self.odom_wz = tw.angular.z
            if not self.following:
                return
            line, would_fail = self._eval_locked("odom")
        noww = time.time()
        if would_fail:
            if noww - self.last_fail_log >= 0.2:
                self.last_fail_log = noww
                self._append(line)
        elif noww - self.last_periodic >= 1.0:
            self.last_periodic = noww
            self._append(line)

    def _eval_locked(self, reason: str) -> tuple[str, bool]:
        """Same short-circuit as C++ check(). Caller holds self._lock."""
        now = self.get_clock().now()
        if self.odom_t is None:
            line = (
                f"PROG {_now_wall()} reason={reason} check=NO_ODOM "
                f"cmd_lx={self.cmd_lx:.4f} cmd_az={self.cmd_az:.4f} "
                f"cmd_age={self._age(self.cmd_stamp)} "
                f"vel_raw_lx={self.vr_lx:.4f} vel_raw_az={self.vr_az:.4f} "
                f"vel_raw_age={self._age(self.vr_stamp)}"
            )
            return line, False

        bset = self.baseline_set
        bx, by = self.bx, self.by
        if not bset:
            dist = float("nan")
            moved = False
            elapsed = float("nan")
        else:
            dist = math.hypot(self.cx - bx, self.cy - by)
            moved = dist > self.radius
            elapsed = (now - self.btime).nanoseconds / 1e9

        # Log the values used in the if, then apply resetBaselinePose if it passed.
        if (not bset) or moved:
            check_ok = True
            time_ok = 1
            branch = "if_passed_reset_baseline"
            self.bx = self.cx
            self.by = self.cy
            self.btime = now
            self.baseline_set = True
        else:
            time_ok = 0 if elapsed > self.allowance else 1
            check_ok = bool(time_ok)
            branch = "if_failed_then_elapsed_vs_allowance"

        would_fail = not check_ok
        dist_s = "nan" if not bset else f"{dist:.4f}"
        el_s = "nan" if not bset else f"{elapsed:.3f}"
        line = (
            f"PROG {_now_wall()} reason={reason} check={'ok' if check_ok else 'FAIL'} "
            f"branch={branch} baseline_set={1 if bset else 0} "
            f"baseline=({bx:.4f},{by:.4f}) current=({self.cx:.4f},{self.cy:.4f}) "
            f"dist={dist_s} radius={self.radius:.3f} moved_enough={1 if moved else 0} "
            f"elapsed={el_s} allowance={self.allowance:.3f} time_ok={time_ok} "
            f"cmd_lx={self.cmd_lx:.4f} cmd_az={self.cmd_az:.4f} cmd_age={self._age(self.cmd_stamp)} "
            f"odom_vx={self.odom_vx:.4f} odom_wz={self.odom_wz:.4f} "
            f"vel_raw_lx={self.vr_lx:.4f} vel_raw_az={self.vr_az:.4f} "
            f"vel_raw_age={self._age(self.vr_stamp)} "
            f"odom_stamp={self.odom_t.nanoseconds / 1e9:.3f}"
        )
        return line, would_fail

    def _tail_nav2(self) -> None:
        waited = 0.0
        while not self.nav2_log.exists() and waited < 120.0:
            time.sleep(0.2)
            waited += 0.2
        with open(self.nav2_log, "r", encoding="utf-8", errors="replace") as f:
            f.seek(0, os.SEEK_END)
            while rclpy.ok():
                line = f.readline()
                if not line:
                    time.sleep(0.05)
                    continue
                self._on_nav2_line(line.rstrip("\n"))

    def _on_nav2_line(self, line: str) -> None:
        keep = (
            "Begin navigating" in line
            or "Received a goal, begin computing control effort" in line
            or "Failed to make progress" in line
            or "Goal failed" in line
            or "[follow_path] Aborting" in line
            or "[navigate_to_pose] Aborting" in line
            or "Setting pose" in line
        )
        if not keep:
            return
        wall = _now_wall()
        self._append(f"NAV2 {wall}\t{line}")

        if "Received a goal, begin computing control effort" in line:
            with self._lock:
                self.following = True
                self.baseline_set = False
                self.bx = 0.0
                self.by = 0.0
                self.btime = None
                self.last_periodic = 0.0
                self.last_fail_log = 0.0
            self._append(
                f"PROG {wall} reason=controller_reset baseline_set=0 "
                f"(progress_checker_->reset() at Received a goal)"
            )
        elif "Failed to make progress" in line:
            with self._lock:
                pline, _ = self._eval_locked("nav2_Failed_to_make_progress")
                self.following = False
            self._append(pline)
        elif "Goal failed" in line or "Aborting handle" in line:
            with self._lock:
                self.following = False


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--nav2-log", required=True)
    ap.add_argument("--events", required=True)
    ap.add_argument("--radius", type=float, default=0.12)
    ap.add_argument("--allowance", type=float, default=12.0)
    ap.add_argument("--pid-file", default="/tmp/r2_progress_if_log.pid")
    args = ap.parse_args()

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    pidf = Path(args.pid_file)
    pidf.write_text(f"{os.getpid()}\n")

    rclpy.init()
    node = ProgressIfLog(out, Path(args.nav2_log), Path(args.events), args.radius, args.allowance)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if pidf.exists() and pidf.read_text().strip() == str(os.getpid()):
            pidf.unlink()


if __name__ == "__main__":
    main()
