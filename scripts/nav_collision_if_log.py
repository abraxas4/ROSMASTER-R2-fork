#!/usr/bin/env python3
"""Log the values Humble 1.1.18 RegulatedPurePursuitController uses for
"detected collision ahead". Read-only: no publishers of its own (rclpy adds
/rosout and /parameter_events), no cmd_vel, no Goal, no parameter changes.

Installed 1.1.18 code this replicates (regulated_pure_pursuit_controller.cpp):

  lookahead_dist = clamp(|odom v| * lookahead_time, min_lookahead, max_lookahead)
  carrot = first plan pose with hypot >= lookahead_dist (interpolated); published /lookahead_point
  curvature = 2*carrot.y / (carrot.x^2 + carrot.y^2)            (if dist^2 > 0.001)
  linear_vel = applyConstraints(desired 0.18, curvature radius < 0.70 scaling,
               max(.., min_speed 0.08), approach scaling, clamp <= desired)
  angular_vel = linear_vel * curvature
  carrot_dist = hypot(carrot)
  isCollisionImminent(robot_pose(odom), linear_vel, angular_vel, carrot_dist):
     if inCollision(current pose): return true
     projection_time = resolution / |linear_vel|   (rotate case not used: use_rotate_to_heading false)
     i = 1; while i*projection_time < max_allowed_time_to_collision_up_to_carrot:
         i++; pose += projection_time * (v cos th, v sin th, w)
         if hypot(pose - robot) > carrot_dist: break
         if inCollision(pose): return true      (arc published on /lookahead_collision_arc)
  inCollision(x,y,th):
     if !worldToMap(x,y): return false
     cost = FootprintCollisionChecker::footprintCostAtPose(x,y,th, padded footprint)
            (perimeter only, Bresenham LineIterator; vertex off map -> LETHAL)
     if cost == NO_INFORMATION(255) and track_unknown_space: return false
     return cost >= LETHAL(254)

Costmap used here is /local_costmap/costmap_raw (exact uint8 costs, published at
publish_frequency). The controller uses its in-memory copy, so values can lag by
up to one publish period; the costmap stamp age is logged on every line.

Layers: the local costmap has only obstacle_layer + inflation_layer. In 1.1.18 the
inflation layer writes INSCRIBED(253) or lower, and 254 only on cells that are
already 254. Layers are not published separately, so per-cell layer origin is
not measured. For each offending cell this logs /scan endpoints in that cell
(newest scan and recent scans, using TF at each scan stamp), and the same cell's
cost in the previous costmap message (already costly vs newly marked).
"""

from __future__ import annotations

import argparse
import collections
import math
import os
import queue
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PolygonStamped, Twist
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.duration import Duration
from rclpy.node import Node
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

LETHAL = 254
INSCRIBED = 253
NO_INFO = 255


# 2026-12-11 (user approved 13:01 and 13:11, "your judgment on rate and method"): CPU.
# This node is a read-only diagnostic logger. Measured before this change: ~19-20 % of a core at
# idle, of which the always-on high-rate inputs were /tf (47 Hz), /odom (30 Hz) and /scan (10 Hz).
#  - HOT mode: the TransformListener, /scan and /odom subscriptions exist only while a goal is
#    active (or for COOL_S seconds after it, or while a collision event is being handled). Idle =
#    cold = none of them. Turning hot/cold logs one line ("hot_mode on/off ...").
#  - An event that needs the data while cold (goal start, Nav2 "detected collision ahead") first
#    turns hot mode on and runs its forced evaluation WARM_S later (TF/scan/odom need a moment).
#    Events are never dropped; the written lines are the same as before.
#  - the costmap-triggered replica evaluation runs at most once per EVAL_MIN_S (the 1 Hz _tick
#    covers the rest) and the Nav2-log event queue is drained every DRAIN_S (was 0.05 s).
#
# 2026-12-12 (user approved, [pt366u] bug-fix round): measured during the 2026-12-11 14:47 Goal this
# node used 29.3 % (max 43 %) of a core. The replica above models the RegulatedPurePursuit
# controller, but the stack now runs MPPI (which logs no "detected collision ahead" line and has no
# /lookahead_point), so the replica never produced a result ("no_lookahead_point_yet", 77 lines).
#  - New default --mode light: NO subscriptions, NO TF listener, NO timers except the 0.25 s
#    event drain. It only tails the Nav2 log and writes one line per Nav2 event: goal start/end,
#    "detected collision ahead", controller abort/cancel, planner Ack timeout, transform failure,
#    "Failed to make progress", behavior "Running backup". Nothing is evaluated or dropped.
#  - --mode replica keeps the previous behavior (hot mode, RPP replica) for RPP experiments.
EVAL_MIN_S = 1.0
DRAIN_S = 0.1
LIGHT_DRAIN_S = 0.25
LIGHT_TAIL_S = 0.25
# Nav2-log substrings that are written as one "nav2_event" line each in light mode.
LIGHT_EVENT_KEYS = (
    "detected collision ahead", "Received a goal, begin computing control effort",
    "Aborting handle", "Reached the goal", "Goal succeeded", "Goal failed", "Goal was canceled",
    "Failed to make progress", "Timed out while waiting for action server",
    "Unable to transform goal pose", "Running backup", "backup completed", "Failed to backup",
    "Collision Ahead", "collision ahead",
)
WARM_S = 0.6
COOL_S = 10.0


def _wall() -> str:
    t = time.time()
    return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t)) + f".{int((t % 1) * 1000):03d} KST"


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _cost_name(c: int) -> str:
    return {LETHAL: "LETHAL", INSCRIBED: "INSCRIBED", NO_INFO: "NO_INFORMATION", 0: "FREE"}.get(c, "other")


def _line_cells(x0: int, y0: int, x1: int, y1: int):
    """nav2_util::LineIterator (1.1.18), same order and cells."""
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    xinc1 = xinc2 = 1 if x1 >= x0 else -1
    yinc1 = yinc2 = 1 if y1 >= y0 else -1
    if dx >= dy:
        xinc1 = 0
        yinc2 = 0
        den, num, numadd, npix = dx, dx // 2, dy, dx
    else:
        xinc2 = 0
        yinc1 = 0
        den, num, numadd, npix = dy, dy // 2, dx, dy
    x, y = x0, y0
    for _ in range(npix + 1):
        yield x, y
        num += numadd
        if num >= den:
            num -= den
            x += xinc1
            y += yinc1
        x += xinc2
        y += yinc2


class Grid:
    def __init__(self, msg: Costmap):
        md = msg.metadata
        self.res = float(md.resolution)
        self.sx = int(md.size_x)
        self.sy = int(md.size_y)
        self.ox = float(md.origin.position.x)
        self.oy = float(md.origin.position.y)
        self.data = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(self.sy, self.sx).copy()
        self.stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.frame = msg.header.frame_id

    def world_to_map(self, wx: float, wy: float):
        if wx < self.ox or wy < self.oy:
            return None
        mx = int((wx - self.ox) / self.res)
        my = int((wy - self.oy) / self.res)
        if mx < self.sx and my < self.sy:
            return mx, my
        return None

    def cell_center(self, mx: int, my: int):
        return self.ox + (mx + 0.5) * self.res, self.oy + (my + 0.5) * self.res

    def cost(self, mx: int, my: int) -> int:
        return int(self.data[my, mx])


class CollisionIfLog(Node):
    def __init__(self, a):
        super().__init__("r2_collision_if_log")
        self.a = a
        self.out = Path(a.out)
        self.events = Path(a.events) if a.events else None
        self.lock = threading.Lock()
        self.buf = Buffer(cache_time=Duration(seconds=15.0))
        self.tfl = None
        self.hot = False
        self._hot_subs = []
        self.cool_at = 0.0
        self.pending = []   # (due_monotonic, reason, force, nav2)
        self.grid = None
        self.prev_grid = None
        self.scans = collections.deque(maxlen=12)
        self.carrot = None      # (stamp_wall, x, y, frame)
        self.arc = None         # (stamp_wall, [(x,y)], frame)
        self.cmd_nav = None     # (stamp_wall, lx, az)
        self.odom_v = None      # (stamp_wall, vx)
        self.plan = None        # (stamp_wall, [(x,y)], frame)
        self.fp_pub = None      # published footprint (stamp_wall, pts)
        self.active = False
        self.goal_t = None
        self.last_ok = 0.0
        self.ev = queue.Queue()
        fp = [(0.15, 0.10), (0.15, -0.10), (-0.13, -0.10), (-0.13, 0.10)]
        pad = a.footprint_padding
        sgn = lambda v: (v > 0) - (v < 0)
        self.footprint = [(x + sgn(x) * pad, y + sgn(y) * pad) for x, y in fp]
        # Follow the live costmap footprint (read-only GetParameters; never sets anything).
        # Hardcoded value above is only a fallback until the first successful read.
        self.fp_source = "hardcoded_fallback"
        self.fp_param_txt = None
        self._fp_cli = (self.create_client(GetParameters, "/local_costmap/local_costmap/get_parameters")
                        if a.mode != "light" else None)
        self._fp_pending = False

        if a.mode == "light":
            self.create_timer(LIGHT_DRAIN_S, self._drain)
            threading.Thread(target=self._tail_nav2, daemon=True).start()
            self._write(f"COL {_wall()} start node=r2_collision_if_log pid={os.getpid()} MODE=light "
                        f"nav2_log={a.nav2_log} read_only=yes subscriptions=none tf_listener=none "
                        f"timers=event_drain({1.0 / LIGHT_DRAIN_S:.0f}Hz) tail_poll={LIGHT_TAIL_S}s "
                        f"events={list(LIGHT_EVENT_KEYS)} (RPP replica disabled: stack runs MPPI)", ev=True)
            return
        self.create_timer(5.0, self._poll_fp_param)
        self.create_subscription(Costmap, "/local_costmap/costmap_raw", self._on_costmap, 2)
        self.create_subscription(PointStamped, "/lookahead_point", self._on_carrot, 5)
        self.create_subscription(PathMsg, "/lookahead_collision_arc", self._on_arc, 5)
        self.create_subscription(Twist, "/cmd_vel_nav", self._on_cmd_nav, 5)
        self.create_subscription(PathMsg, "/plan", self._on_plan, 2)
        self.create_subscription(PolygonStamped, "/local_costmap/published_footprint", self._on_fp, 2)
        self._last_cm_eval = 0.0
        self.create_timer(DRAIN_S, self._drain)
        self.create_timer(1.0, self._tick)
        threading.Thread(target=self._tail_nav2, daemon=True).start()
        self._write(f"COL {_wall()} start node=r2_collision_if_log pid={os.getpid()} nav2_log={a.nav2_log} "
                    f"replica=Humble 1.1.18 RPP isCollisionImminent/inCollision + FootprintCollisionChecker "
                    f"padded_footprint={self.footprint} desired_v={a.desired_v} lookahead_time={a.lookahead_time} "
                    f"lookahead_min={a.min_lookahead} lookahead_max={a.max_lookahead} "
                    f"max_allowed_time={a.max_allowed_time} min_radius={a.min_radius} min_speed={a.min_speed} "
                    f"track_unknown_space={a.track_unknown} scan_min_range={a.scan_min_range} "
                    f"scan_max_range={a.scan_max_range} read_only=yes "
                    f"rates: drain={1.0 / DRAIN_S:.0f}Hz tick=1Hz costmap_eval_min_interval={EVAL_MIN_S}s "
                    f"hot_mode(tf+scan+odom only while goal active, +{COOL_S}s cool, warm_up={WARM_S}s) "
                    f"start=cold", ev=True)

    # ---------------- footprint param (read-only) ----------------
    def _poll_fp_param(self) -> None:
        if self._fp_pending or not self._fp_cli.service_is_ready():
            return
        req = GetParameters.Request()
        req.names = ["footprint", "footprint_padding"]
        self._fp_pending = True
        self._fp_cli.call_async(req).add_done_callback(self._on_fp_param)

    def _on_fp_param(self, fut) -> None:
        self._fp_pending = False
        try:
            vals = fut.result().values
            txt = vals[0].string_value
            pad = float(vals[1].double_value)
            if (txt, pad) == self.fp_param_txt:
                return
            import ast
            raw = [(float(x), float(y)) for x, y in ast.literal_eval(txt.strip())]
            if len(raw) < 3:
                raise ValueError("footprint has <3 points")
            sgn = lambda v: (v > 0) - (v < 0)
            self.footprint = [(x + sgn(x) * pad, y + sgn(y) * pad) for x, y in raw]
            self.fp_param_txt = (txt, pad)
            self.fp_source = "param:/local_costmap/local_costmap"
            self._write(f"COL {_wall()} footprint_update source={self.fp_source} footprint={txt!r} "
                        f"padding={pad} padded_footprint={[(round(x, 3), round(y, 3)) for x, y in self.footprint]}", ev=True)
        except Exception as e:
            self._write(f"COL {_wall()} footprint_param_read_failed err={e!r} keeping source={self.fp_source}")

    # ---------------- io ----------------
    def _write(self, line: str, ev: bool = False, ros: bool = False) -> None:
        try:
            with open(self.out, "a", encoding="utf-8") as f:
                f.write(line + "\n")
            if ev and self.events is not None:
                with open(self.events, "a", encoding="utf-8") as f:
                    f.write(line + "\n")
            if ros:
                self.get_logger().warn(line)
        except Exception:
            pass

    # ---------------- callbacks ----------------
    def _on_costmap(self, msg: Costmap) -> None:
        g = Grid(msg)
        with self.lock:
            self.prev_grid = self.grid
            self.grid = g
        if self.active and not self.pending:
            nowm = time.monotonic()
            if nowm - self._last_cm_eval >= EVAL_MIN_S:
                self._last_cm_eval = nowm
                self._evaluate("costmap_update")

    def _on_scan(self, msg: LaserScan) -> None:
        st = Time.from_msg(msg.header.stamp)
        with self.lock:
            self.scans.append((st, msg))

    def _on_carrot(self, msg: PointStamped) -> None:
        with self.lock:
            self.carrot = (time.time(), msg.point.x, msg.point.y, msg.header.frame_id)

    def _on_arc(self, msg: PathMsg) -> None:
        with self.lock:
            self.arc = (time.time(), [(p.pose.position.x, p.pose.position.y) for p in msg.poses], msg.header.frame_id)

    def _on_cmd_nav(self, msg: Twist) -> None:
        with self.lock:
            self.cmd_nav = (time.time(), msg.linear.x, msg.angular.z)

    def _on_odom(self, msg: Odometry) -> None:
        with self.lock:
            self.odom_v = (time.time(), msg.twist.twist.linear.x)

    def _on_plan(self, msg: PathMsg) -> None:
        with self.lock:
            self.plan = (time.time(), [(p.pose.position.x, p.pose.position.y) for p in msg.poses], msg.header.frame_id)

    def _on_fp(self, msg: PolygonStamped) -> None:
        with self.lock:
            self.fp_pub = (time.time(), [(p.x, p.y) for p in msg.polygon.points], msg.header.frame_id)

    # ---------------- nav2 log ----------------
    def _tail_nav2(self) -> None:
        p = Path(self.a.nav2_log)
        while not p.exists():
            time.sleep(1.0)
        with open(p, "r", encoding="utf-8", errors="replace") as f:
            f.seek(0, os.SEEK_END)
            while rclpy.ok():
                line = f.readline()
                if not line:
                    time.sleep(LIGHT_TAIL_S if self.a.mode == "light" else 0.05)
                    continue
                if self.a.mode == "light":
                    if any(k in line for k in LIGHT_EVENT_KEYS):
                        self.ev.put(line.strip())
                    continue
                if ("detected collision ahead" in line or "Received a goal, begin computing control effort" in line
                        or "Aborting handle" in line or "Reached the goal" in line or "Goal succeeded" in line
                        or "Goal failed" in line or "Failed to make progress" in line):
                    self.ev.put(line.strip())

    def _set_hot(self, on: bool, reason: str) -> None:
        if on == self.hot:
            return
        if on:
            self.buf.clear()
            self.tfl = TransformListener(self.buf, self)
            self._hot_subs = [
                self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data),
                self.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data),
            ]
        else:
            try:
                self.tfl.unregister()
            except Exception as e:
                self._write(f"COL {_wall()} hot_mode tf_unregister_error={e!r}")
            self.tfl = None
            for sub in self._hot_subs:
                try:
                    self.destroy_subscription(sub)
                except Exception as e:
                    self._write(f"COL {_wall()} hot_mode destroy_sub_error={e!r}")
            self._hot_subs = []
            with self.lock:
                self.scans.clear()
                self.odom_v = None
        self.hot = on
        self._write(f"COL {_wall()} hot_mode {'on' if on else 'off'} reason={reason} "
                    f"active={self.active} pending={len(self.pending)} (tf+scan+odom "
                    f"{'subscribed' if on else 'unsubscribed'})")

    def _request_eval(self, reason: str, force: bool = False, nav2: bool = False) -> None:
        """Evaluate now when hot; when cold turn hot first and evaluate after WARM_S."""
        if self.hot:
            self._evaluate(reason, force=force, nav2=nav2)
            return
        self._set_hot(True, f"event:{reason}")
        self.pending.append((time.monotonic() + WARM_S, reason, force, nav2))

    def _run_pending(self) -> None:
        if not self.pending:
            return
        nowm = time.monotonic()
        due = [p for p in self.pending if p[0] <= nowm]
        self.pending = [p for p in self.pending if p[0] > nowm]
        for _, reason, force, nav2 in due:
            self._evaluate(reason + "+warmup", force=force, nav2=nav2)

    def _drain(self) -> None:
        self._run_pending()
        while True:
            try:
                line = self.ev.get_nowait()
            except queue.Empty:
                return
            if self.a.mode == "light":
                ns = ""
                try:
                    ns = line.split("] [")[2].split("]")[0]
                except Exception:
                    pass
                coll = "ollision ahead" in line
                self._write(f"COL {_wall()} {'NAV2_COLLISION' if coll else 'nav2_event'} nav2_ros_time={ns} "
                            f"line={line[:300]}", ev=True, ros=coll)
                continue
            if "Received a goal, begin computing control effort" in line:
                self.active = True
                self.goal_t = time.time()
                self._write(f"COL {_wall()} follow_path_active reason=nav2_Received_a_goal", ev=False)
                self.cool_at = 0.0
                self._request_eval("goal_start", force=True)
            elif "detected collision ahead" in line:
                ns = ""
                try:
                    ns = line.split("] [")[1].split("]")[0]
                except Exception:
                    pass
                self._write(f"COL {_wall()} NAV2_COLLISION nav2_ros_time={ns} line={line}", ev=True, ros=True)
                self.cool_at = time.monotonic() + COOL_S
                self._request_eval("nav2_detected_collision_ahead", force=True, nav2=True)
            else:
                if self.active and ("Aborting handle" in line or "Reached the goal" in line
                                    or "Goal succeeded" in line or "Goal failed" in line):
                    self.active = False
                    self.cool_at = time.monotonic() + COOL_S
                    self._write(f"COL {_wall()} follow_path_inactive line={line[:160]}")

    def _tick(self) -> None:
        if self.active and not self.pending:
            self._evaluate("tick_1hz")
        elif self.hot and not self.pending and time.monotonic() >= self.cool_at:
            self._set_hot(False, f"idle for {COOL_S:.0f}s (no goal active)")

    # ---------------- replica ----------------
    def _robot_pose(self, frame: str):
        tf = self.buf.lookup_transform(frame, "base_footprint", Time())
        t = tf.transform
        return (t.translation.x, t.translation.y, _yaw(t.rotation),
                Time.from_msg(tf.header.stamp).nanoseconds * 1e-9)

    def _linear_vel(self, curvature: float, plan_rem: float | None, last_dist: float | None):
        a = self.a
        v = a.desired_v
        steps = []
        curv_v = v
        if abs(curvature) > 1e-9:
            radius = abs(1.0 / curvature)
            if radius < a.min_radius:
                curv_v = v * (1.0 - (abs(radius - a.min_radius) / a.min_radius))
            steps.append(f"radius={radius:.3f}")
        else:
            steps.append("radius=inf")
        v = min(v, curv_v)
        v = max(v, a.min_speed)
        steps.append(f"after_curv_and_min_speed={v:.4f}")
        if plan_rem is not None and last_dist is not None and plan_rem < a.approach_dist:
            scale = last_dist / a.approach_dist
            unb = v * scale
            appr = a.min_approach_v if unb < a.min_approach_v else v * scale
            v = min(v, appr)
            steps.append(f"approach_scale={scale:.3f}")
        v = min(max(abs(v), 0.0), a.desired_v)
        return v, " ".join(steps)

    def _footprint_check(self, g: Grid, x: float, y: float, th: float):
        """Returns (in_collision, footprint_cost, reason, perimeter cells with cost>=253, oriented footprint)."""
        if g.world_to_map(x, y) is None:
            return False, None, "center_off_map->inCollision_false", [], []
        c, s = math.cos(th), math.sin(th)
        pts = [(x + fx * c - fy * s, y + fx * s + fy * c) for fx, fy in self.footprint]
        cells = []
        for px, py in pts:
            m = g.world_to_map(px, py)
            if m is None:
                return True, LETHAL, f"vertex_off_map({px:.3f},{py:.3f})->LETHAL", [], pts
            cells.append(m)
        cost = 0
        hot = []
        seen = set()
        n = len(cells)
        for i in range(n):
            x0, y0 = cells[i]
            x1, y1 = cells[(i + 1) % n]
            for mx, my in _line_cells(x0, y0, x1, y1):
                if (mx, my) in seen:
                    continue
                seen.add((mx, my))
                cc = g.cost(mx, my)
                cost = max(cost, cc)
                if cc >= INSCRIBED:
                    hot.append((mx, my, cc))
        if cost == NO_INFO and self.a.track_unknown:
            return False, cost, "NO_INFORMATION_and_track_unknown->false", hot, pts
        coll = cost >= LETHAL
        return coll, cost, ("footprint_cost>=254" if coll else "footprint_cost<254"), hot, pts

    def _scan_hits(self, g: Grid, cell, n_scans: int = 5):
        """Endpoints of recent /scan beams inside cell (TF at each scan stamp)."""
        mx, my = cell
        cx, cy = g.cell_center(mx, my)
        out = []
        newest_near = None
        scans = list(self.scans)[-n_scans:]
        for k, (st, msg) in enumerate(reversed(scans)):
            tf_note = "tf_at_scan_stamp"
            try:
                tf = self.buf.lookup_transform(g.frame, msg.header.frame_id, st)
            except TransformException as e:
                # TF for the scan stamp not in buffer (often: scan stamp newer than latest odom TF).
                try:
                    tf = self.buf.lookup_transform(g.frame, msg.header.frame_id, Time())
                    lag = st.nanoseconds * 1e-9 - Time.from_msg(tf.header.stamp).nanoseconds * 1e-9
                    tf_note = f"tf_latest_fallback(scan_minus_tf={lag:.2f}s,{type(e).__name__})"
                except TransformException as e2:
                    out.append(f"scan[-{k}] tf_error={type(e2).__name__}")
                    continue
            t = tf.transform
            yaw = _yaw(t.rotation)
            r = np.asarray(msg.ranges, dtype=np.float64)
            ang = msg.angle_min + np.arange(r.size) * msg.angle_increment
            ok = np.isfinite(r) & (r > 0.0)
            lx = r * np.cos(ang)
            ly = r * np.sin(ang)
            wx = t.translation.x + lx * math.cos(yaw) - ly * math.sin(yaw)
            wy = t.translation.y + lx * math.sin(yaw) + ly * math.cos(yaw)
            inx = ok & (wx >= g.ox + mx * g.res) & (wx < g.ox + (mx + 1) * g.res) \
                & (wy >= g.oy + my * g.res) & (wy < g.oy + (my + 1) * g.res)
            idx = np.nonzero(inx)[0]
            age = (Time.from_msg(msg.header.stamp).nanoseconds * 1e-9)
            beams = [f"(bearing_deg={math.degrees(ang[i]):.1f} range={r[i]:.3f} ge_min_range={r[i] >= self.a.scan_min_range} "
                     f"le_max_range={r[i] <= self.a.scan_max_range})" for i in idx[:4]]
            if k == 0:
                d = np.hypot(wx - cx, wy - cy)
                d[~ok] = np.inf
                j = int(np.argmin(d))
                newest_near = (f"nearest_endpoint_newest_scan dist={d[j]:.3f} bearing_deg={math.degrees(ang[j]):.1f} "
                               f"range={r[j]:.3f} ge_min_range={r[j] >= self.a.scan_min_range} {tf_note}")
            out.append(f"scan[-{k}] stamp={age:.3f} {tf_note} endpoints_in_cell={idx.size} {' '.join(beams)}")
        return out, newest_near

    def _evaluate(self, reason: str, force: bool = False, nav2: bool = False) -> None:
        try:
            self._evaluate_inner(reason, force, nav2)
        except Exception as e:
            self._write(f"COL {_wall()} reason={reason} replica_error={e!r}", ev=nav2)

    def _evaluate_inner(self, reason: str, force: bool, nav2: bool) -> None:
        a = self.a
        with self.lock:
            g = self.grid
            pg = self.prev_grid
            carrot = self.carrot
            arc = self.arc
            cmd = self.cmd_nav
            odv = self.odom_v
            plan = self.plan
            fpp = self.fp_pub
        now = time.time()
        if g is None:
            self._write(f"COL {_wall()} reason={reason} no_costmap_yet")
            return
        try:
            rx, ry, rth, tf_stamp = self._robot_pose(g.frame)
        except TransformException as e:
            self._write(f"COL {_wall()} reason={reason} tf_error={e!r}", ev=nav2)
            return
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        cm_age = ros_now - g.stamp
        # lookahead / carrot
        spd = odv[1] if odv else 0.0
        la_replica = min(max(abs(spd) * a.lookahead_time, a.min_lookahead), a.max_lookahead)
        if carrot is None:
            self._write(f"COL {_wall()} reason={reason} no_lookahead_point_yet robot_odom=({rx:.3f},{ry:.3f},{rth:.3f})")
            return
        cxp, cyp = carrot[1], carrot[2]
        d2 = cxp * cxp + cyp * cyp
        curvature = 2.0 * cyp / d2 if d2 > 0.001 else 0.0
        carrot_dist = math.hypot(cxp, cyp)
        # approach scaling input (approx: /plan from nearest pose to robot)
        plan_rem = last_dist = None
        if plan and plan[1]:
            try:
                tfp = self.buf.lookup_transform(g.frame, plan[2], Time())
                t = tfp.transform
                yw = _yaw(t.rotation)
                pts = [(t.translation.x + x * math.cos(yw) - y * math.sin(yw),
                        t.translation.y + x * math.sin(yw) + y * math.cos(yw)) for x, y in plan[1]]
                dists = [math.hypot(px - rx, py - ry) for px, py in pts]
                k0 = int(np.argmin(dists))
                plan_rem = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                               for i in range(k0, len(pts) - 1))
                last_dist = dists[-1]
            except Exception:
                pass
        v_rep, v_steps = self._linear_vel(curvature, plan_rem, last_dist)
        cmd_ok = cmd is not None and now - cmd[0] < 0.5
        variants = [("replica_v", v_rep, v_rep * curvature)]
        if cmd_ok:
            variants.append(("last_cmd_vel_nav", cmd[1], cmd[2]))
        results = []
        for name, lv, av in variants:
            res = self._imminent(g, rx, ry, rth, lv, av, carrot_dist)
            results.append((name, lv, av, res))
        any_coll = any(r[3]["collision"] for r in results)
        # agreement with nav2's arc (positions only)
        arc_txt = "arc=none"
        if arc is not None:
            arc_txt = (f"nav2_arc_age={now - arc[0]:.2f}s nav2_arc_n={len(arc[1])} nav2_arc="
                       + "[" + ",".join(f"({x:.3f},{y:.3f})" for x, y in arc[1][:6]) + "]")
        fp_txt = ""
        if fpp is not None:
            fp_txt = "published_footprint=[" + ",".join(f"({x:.3f},{y:.3f})" for x, y in fpp[1]) + f"] age={now - fpp[0]:.2f}s"
        head = (f"COL {_wall()} reason={reason} result={'COLLISION' if any_coll else 'ok'} "
                f"costmap_stamp_age={cm_age:.2f}s costmap_origin=({g.ox:.3f},{g.oy:.3f}) res={g.res:.3f} "
                f"robot_odom=({rx:.3f},{ry:.3f},yaw={rth:.3f}) tf_age={ros_now - tf_stamp:.2f}s "
                f"odom_v={spd:.4f} lookahead_dist_replica={la_replica:.3f} carrot_base=({cxp:.3f},{cyp:.3f}) "
                f"carrot_dist={carrot_dist:.3f} carrot_age={now - carrot[0]:.2f}s curvature={curvature:.4f} "
                f"v_replica={v_rep:.4f} [{v_steps}] plan_remaining={plan_rem if plan_rem is None else round(plan_rem, 3)} "
                f"cmd_vel_nav={(f'({cmd[1]:.4f},{cmd[2]:.4f}) age={now - cmd[0]:.2f}s') if cmd else 'none'} "
                f"max_allowed_time={a.max_allowed_time} {arc_txt}")
        must = any_coll or force or nav2
        if not must and now - self.last_ok < 1.0:
            return
        self.last_ok = now
        lines = [head]
        offending = []
        for name, lv, av, res in results:
            lines.append(f"COL {_wall()}   variant={name} linear_vel={lv:.4f} angular_vel={av:.4f} "
                         f"projection_time={res['pt']:.4f} loop_steps={res['steps']} stop={res['stop']} "
                         f"collision={res['collision']} at={res['at']}")
            for p in res["poses"]:
                lines.append(f"COL {_wall()}     pose[{p['i']}] ({p['x']:.3f},{p['y']:.3f},th={p['th']:.3f}) "
                             f"dist_from_robot={p['d']:.3f} footprint_cost={p['cost']}({_cost_name(p['cost']) if p['cost'] is not None else '-'}) "
                             f"check={p['why']} footprint=[{','.join(f'({x:.3f},{y:.3f})' for x, y in p['fp'])}] "
                             f"perimeter_cells_ge253={[(c[0], c[1], c[2]) for c in p['hot'][:8]]}")
                if res["collision"] and p["coll"]:
                    offending += [c for c in p["hot"] if c[2] >= LETHAL]
        if fp_txt and (any_coll or nav2 or force):
            lines.append(f"COL {_wall()}   {fp_txt}")
        seen = set()
        for mx, my, cc in offending:
            if (mx, my) in seen or len(seen) >= 6:
                continue
            seen.add((mx, my))
            wx, wy = g.cell_center(mx, my)
            prev_txt = "prev_costmap=none"
            if pg is not None:
                pm = pg.world_to_map(wx, wy)
                prev_txt = (f"prev_costmap_cost={pg.cost(*pm) if pm else 'off_map'} "
                            f"prev_costmap_age_vs_this={g.stamp - pg.stamp:.2f}s")
            hits, near = self._scan_hits(g, (mx, my))
            rng = math.hypot(wx - rx, wy - ry)
            lines.append(f"COL {_wall()}   offending_cell mx={mx} my={my} center_odom=({wx:.3f},{wy:.3f}) "
                         f"dist_from_robot_center={rng:.3f} cost_now={cc}({_cost_name(cc)}) {prev_txt} "
                         f"{near or ''} | " + " | ".join(hits))
        ev = any_coll or nav2
        for ln in lines:
            self._write(ln, ev=ev, ros=(ev and ln is head))

    def _imminent(self, g: Grid, rx, ry, rth, lv, av, carrot_dist):
        a = self.a
        res = {"poses": [], "collision": False, "at": "-", "stop": "-", "steps": 0, "pt": 0.0}
        coll, cost, why, hot, fp = self._footprint_check(g, rx, ry, rth)
        res["poses"].append({"i": 0, "x": rx, "y": ry, "th": rth, "d": 0.0, "cost": cost, "why": "current:" + why,
                             "fp": fp, "hot": hot, "coll": coll})
        if coll:
            res.update(collision=True, at="current_pose", stop="inCollision(current)")
            return res
        if abs(lv) < 0.01 and abs(av) > 0.01:
            res["stop"] = "rotate_case_not_replicated(use_rotate_to_heading=false)"
            return res
        if abs(lv) < 1e-9:
            res["stop"] = "linear_vel=0"
            return res
        pt = g.res / abs(lv)
        res["pt"] = pt
        x, y, th = rx, ry, rth
        i = 1
        res["stop"] = f"i*projection_time>={a.max_allowed_time}"
        while i * pt < a.max_allowed_time:
            i += 1
            x += pt * (lv * math.cos(th))
            y += pt * (lv * math.sin(th))
            th += pt * av
            d = math.hypot(x - rx, y - ry)
            res["steps"] += 1
            if d > carrot_dist:
                res["stop"] = f"past_carrot(d={d:.3f}>carrot_dist={carrot_dist:.3f})"
                break
            coll, cost, why, hot, fp = self._footprint_check(g, x, y, th)
            res["poses"].append({"i": i - 1, "x": x, "y": y, "th": th, "d": d, "cost": cost, "why": why,
                                 "fp": fp, "hot": hot, "coll": coll})
            if coll:
                res.update(collision=True, at=f"projected_pose[{i - 1}]", stop="inCollision(projected)")
                return res
        return res


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--nav2-log", required=True)
    ap.add_argument("--events", default="")
    ap.add_argument("--pid-file", default="/tmp/r2_collision_if_log.pid")
    ap.add_argument("--mode", choices=("light", "replica"), default="light",
                    help="light (default): tail Nav2 log only, no subscriptions; replica: old RPP replica (hot mode)")
    ap.add_argument("--desired-v", type=float, default=0.18)
    ap.add_argument("--lookahead-time", type=float, default=1.5)
    ap.add_argument("--min-lookahead", type=float, default=0.30)
    ap.add_argument("--max-lookahead", type=float, default=0.80)
    ap.add_argument("--max-allowed-time", type=float, default=0.3)
    ap.add_argument("--min-radius", type=float, default=0.70)
    ap.add_argument("--min-speed", type=float, default=0.08)
    ap.add_argument("--approach-dist", type=float, default=0.5)
    ap.add_argument("--min-approach-v", type=float, default=0.05)
    ap.add_argument("--footprint-padding", type=float, default=0.01)
    ap.add_argument("--track-unknown", action="store_true", default=False)
    ap.add_argument("--scan-min-range", type=float, default=0.20)
    ap.add_argument("--scan-max-range", type=float, default=3.0)
    a = ap.parse_args()
    a.desired_v = a.desired_v
    pidf = Path(a.pid_file)
    pidf.write_text(f"{os.getpid()}\n")
    rclpy.init()
    node = CollisionIfLog(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if pidf.exists() and pidf.read_text().strip() == str(os.getpid()):
                pidf.unlink()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
