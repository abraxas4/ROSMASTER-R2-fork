#!/usr/bin/env python3
"""Go forward when the corridor ahead is clear (lidar + depth camera), else turn on an arc.

Small autonomous mover for the start of an exploration run, before explore_lite has
frontiers. Rules (operator, 2026-11-24):
  - lidar AND depth camera; obstacles may come within `clearance` (0.05 m) of the body
  - forward at <= 0.10 m/s, gentle steering toward the most open direction (+-30 deg)
  - blocked: stop, then Ackermann arc forward toward the most open direction
  - reverse only to escape (<= 0.15 m) when there is no forward option
  - stop on: battery < 10.5 V, scan/depth older than 0.5 s, /slip_detected, run time up
Points are put in base_footprint with the static TF chain (from /tf_static), not raw
laser angles. Publishes geometry_msgs/Twist on /cmd_vel (controller reference input).
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, Float32
from tf2_msgs.msg import TFMessage


class StopNotice:
    """Show why the robot stopped / cannot go forward: popup on the robot screen (zenity on
    :0, one at a time, auto-closing), an RViz text marker above the robot, a std_msgs/String
    topic, and one line in stop_reasons.log (operator request 2026-11-24)."""

    def __init__(self, node, log_path, popup=True, display=':0',
                 xauth='/run/user/1000/gdm/Xauthority', popup_timeout=10):
        import os
        from std_msgs.msg import String
        from visualization_msgs.msg import Marker
        self.node, self.popup, self.timeout = node, popup, int(popup_timeout)
        self.log_path = os.path.expanduser(log_path)
        self.env = dict(os.environ, DISPLAY=display, XAUTHORITY=xauth)
        self.proc = None
        self.last = ('', 0.0)
        self.Marker = Marker
        self.String = String
        self.str_pub = node.create_publisher(String, '/stop_reason', 10)
        self.mk_pub = node.create_publisher(Marker, '/stop_reason_marker', 10)

    def __call__(self, text, popup=None, min_repeat_s=5.0):
        import subprocess, time as _t
        now = _t.time()
        if text == self.last[0] and now - self.last[1] < min_repeat_s:
            return
        self.last = (text, now)
        line = f"{_t.strftime('%Y-%m-%d %H:%M:%S')} [{self.node.get_name()}] {text}"
        try:
            with open(self.log_path, 'a', encoding='utf-8') as f:
                f.write(line + '\n')
        except OSError as e:
            self.node.get_logger().warn(f'stop_reasons.log: {e}')
        self.str_pub.publish(self.String(data=text))
        m = self.Marker()
        m.header.frame_id = 'base_footprint'
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.ns = self.node.get_name()
        m.id = 0
        m.type = self.Marker.TEXT_VIEW_FACING
        m.action = self.Marker.ADD
        m.pose.position.z = 0.6 if m.ns == 'forward_if_clear' else 0.85
        m.pose.orientation.w = 1.0
        m.scale.z = 0.15
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.1, 1.0
        m.text = text
        m.lifetime.sec = 30
        self.mk_pub.publish(m)
        if self.popup if popup is None else popup:
            try:
                if self.proc is not None and self.proc.poll() is None:
                    self.proc.terminate()
                self.proc = subprocess.Popen(
                    ['zenity', '--warning', '--no-wrap', '--title', 'R2 정지 이유',
                     f'--timeout={self.timeout}', '--text', f'<big><b>{text}</b></big>'],
                    env=self.env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError as e:
                self.node.get_logger().warn(f'popup failed: {e}')


def tf_to_mat(t):
    q = t.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
    return M


class ForwardIfClear(Node):
    def __init__(self):
        super().__init__('forward_if_clear')
        p = self.declare_parameter
        p('base_frame', 'base_footprint')
        p('front_edge', 0.19)
        p('rear_edge', -0.16)
        p('half_width', 0.10)
        p('clearance', 0.04)         # operator: obstacles may come to 5 cm; 4 cm + lidar noise
        p('lookahead', 0.50)
        p('speed', 0.09)
        p('slow_speed', 0.08)        # 0.06 m/s is in the motor deadband at full steer (reported ~0.003)
        p('max_speed', 0.10)
        p('max_steer_deg', 30.0)
        p('min_turn_radius', 0.35)   # 0.235 m wheelbase / tan(0.6 rad URDF steer limit) ~ 0.34
        p('escape_distance', 0.15)
        p('max_escapes', 3)
        p('stale_s', 0.5)
        p('stop_voltage', 10.5)
        p('run_time_s', 120.0)
        p('use_depth', True)
        p('depth_min_z', 0.05)   # drop floor
        p('depth_max_z', 0.35)   # robot height + margin
        p('depth_rate', 5.0)
        p('dry_run', False)
        p('clear_behind', 0.0)   # m already driven forward over free ground (earlier run)
        p('stop_on_slip', False)  # operator 08:39: slip does not matter, keep driving
        p('reason_log', '~/r2_logs/explore_prep_20261124_0726/stop_reasons.log')
        p('popup', True)
        g = lambda n: self.get_parameter(n).value
        self.base = g('base_frame')
        self.front, self.rear, self.hw = g('front_edge'), g('rear_edge'), g('half_width')
        self.clr, self.look = g('clearance'), g('lookahead')
        self.speed = min(g('speed'), g('max_speed'))
        self.slow = min(g('slow_speed'), g('max_speed'))
        self.vmax = g('max_speed')
        self.max_steer = math.radians(g('max_steer_deg'))
        self.kmax = 1.0 / g('min_turn_radius')
        self.esc_dist, self.max_esc = g('escape_distance'), int(g('max_escapes'))
        self.stale, self.vstop = g('stale_s'), g('stop_voltage')
        self.run_time = g('run_time_s')
        self.use_depth = g('use_depth')
        self.zmin, self.zmax = g('depth_min_z'), g('depth_max_z')
        self.depth_period = 1.0 / g('depth_rate')
        self.dry = g('dry_run')
        self.stop_on_slip = g('stop_on_slip')
        self.notice = StopNotice(self, g('reason_log'), popup=g('popup'))

        self.static = {}            # child -> (parent, 4x4)
        self.scan_pts = None
        self.scan_t = 0.0
        self.depth_pts = None
        self.depth_t = 0.0
        self.depth_last_proc = 0.0
        self.batt = None
        self.slip = False
        self.odom = None
        self.odom0 = None
        self.dist = 0.0
        self.signed_s = 0.0
        self.fwd_dist = float(self.get_parameter('clear_behind').value)
        self.last_xy = None
        self.state = 'wait'
        self.escape_left = 0.0
        self.escape_start_s = 0.0
        self.escape_t0 = 0.0
        self.escapes = 0
        self.turn_side = 1
        self.fwd_hist = []
        self.t0 = time.time()
        self.last_log = 0.0
        self.done = False

        sq = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage, '/tf_static', self.tf_static_cb, sq)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        if self.use_depth:
            self.create_subscription(PointCloud2, '/camera/depth/points', self.depth_cb,
                                     qos_profile_sensor_data)
        self.create_subscription(Float32, '/battery_voltage', self.batt_cb, 10)
        self.create_subscription(Bool, '/slip_detected', self.slip_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().info('forward_if_clear started (max %.2f m/s, run %.0f s)' % (self.vmax, self.run_time))

    # ---------- TF ----------
    def tf_static_cb(self, msg):
        for t in msg.transforms:
            self.static[t.child_frame_id] = (t.header.frame_id, tf_to_mat(t.transform))

    def to_base(self, frame):
        M = np.eye(4)
        f = frame
        for _ in range(10):
            if f == self.base:
                return M
            if f not in self.static:
                return None
            parent, T = self.static[f]
            M = T @ M
            f = parent
        return None

    # ---------- inputs ----------
    def scan_cb(self, msg):
        M = self.to_base(msg.header.frame_id)
        if M is None:
            return
        r = np.asarray(msg.ranges, dtype=np.float32)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.03)) & (r < 3.0)
        x = r[ok] * np.cos(a[ok])
        y = r[ok] * np.sin(a[ok])
        P = np.vstack([x, y, np.zeros_like(x), np.ones_like(x)])
        B = (M @ P)[:2].T
        # drop self hits inside the body rectangle
        inside = (B[:, 0] > self.rear) & (B[:, 0] < self.front) & (np.abs(B[:, 1]) < self.hw)
        # steered front wheels: lidar hits at r 0.15-0.17 m, -50 deg (x ~0.15, |y| ~0.13)
        inside |= (B[:, 0] > 0.06) & (B[:, 0] < self.front) & (np.abs(B[:, 1]) < 0.145)
        self.scan_pts = B[~inside]
        self.scan_t = time.time()

    def depth_cb(self, msg):
        now = time.time()
        if now - self.depth_last_proc < self.depth_period:
            self.depth_t = now   # stream alive
            return
        M = self.to_base(msg.header.frame_id)
        if M is None:
            return
        self.depth_last_proc = now
        offs = {f.name: f.offset for f in msg.fields}
        step = msg.point_step
        raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, step)[::3]
        xyz = np.stack([raw[:, offs[c]:offs[c] + 4].copy().view(np.float32)[:, 0] for c in 'xyz'], axis=1)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if len(xyz) == 0:
            self.depth_pts = np.zeros((0, 2))
        else:
            P = np.hstack([xyz, np.ones((len(xyz), 1))]).T
            B = (M @ P)[:3].T
            # Astra depth is not valid closer than ~0.35 m; drop anything at/inside the bumper
            keep = (B[:, 2] > self.zmin) & (B[:, 2] < self.zmax) & (B[:, 0] > self.front + 0.02) & (B[:, 0] < 2.0)
            self.depth_pts = B[keep, :2]
        self.depth_t = now

    def batt_cb(self, msg):
        self.batt = msg.data

    def slip_cb(self, msg):
        if not self.stop_on_slip:
            if msg.data:
                self.get_logger().warn('slip_detected ignored (stop_on_slip false)')
            return
        if msg.data and not self.slip:
            self.get_logger().error('slip_detected: stopping (slip_detector marks the wall)')
        self.slip = self.slip or msg.data

    def odom_cb(self, msg):
        """Encoder distance only: signed displacement of the /odom pose along the heading."""
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (p.x, p.y, msg.twist.twist.linear.x)   # vx only for the log line
        if self.odom0 is None:
            self.odom0 = (p.x, p.y)
        if self.last_xy is not None:
            dx, dy = p.x - self.last_xy[0], p.y - self.last_xy[1]
            ds = dx * math.cos(yaw) + dy * math.sin(yaw)
            self.dist += abs(ds)
            self.fwd_dist += ds
            self.signed_s += ds
        self.last_xy = (p.x, p.y)

    # ---------- geometry ----------
    def obstacles(self):
        pts = [self.scan_pts] if self.scan_pts is not None else []
        if self.use_depth and self.depth_pts is not None and len(self.depth_pts):
            pts.append(self.depth_pts)
        return np.vstack(pts) if pts else np.zeros((0, 2))

    def free_along(self, P, th, forward=True):
        """Free distance beyond the bumper along heading th for a (body+clearance) wide strip."""
        c, s = math.cos(th), math.sin(th)
        x = P[:, 0] * c + P[:, 1] * s
        y = -P[:, 0] * s + P[:, 1] * c
        w = self.hw + self.clr
        if forward:
            m = (np.abs(y) < w) & (x > self.front - 0.02)
            return float(np.min(x[m]) - self.front - self.clr) if m.any() else 2.0
        m = (np.abs(y) < w) & (x < self.rear + 0.02)
        return float(self.rear - np.max(x[m]) - self.clr) if m.any() else 2.0

    def blocker(self, th=0.0):
        """Which sensor limits the straight corridor: (lidar_free, depth_free, label)."""
        lf = self.free_along(self.scan_pts, th) if self.scan_pts is not None and len(self.scan_pts) else 2.0
        df = (self.free_along(self.depth_pts, th)
              if self.use_depth and self.depth_pts is not None and len(self.depth_pts) else 2.0)
        if lf <= df:
            return lf, df, '라이다' if df > lf + 0.05 else '라이다+카메라'
        return lf, df, '카메라 깊이' if lf > df + 0.05 else '라이다+카메라'

    def side_ok(self, P):
        w = self.hw + self.clr
        m = (P[:, 0] > self.rear) & (P[:, 0] < self.front) & (np.abs(P[:, 1]) < w)
        return not m.any()

    def _in_box(self, X, Y, pad):
        return (X > self.rear - pad) & (X < self.front + pad) & (np.abs(Y) < self.hw + pad)

    def arc_free(self, P, kappa, direction, max_len=0.40, step=0.02):
        """Free travel (m) along an arc of curvature kappa, forward (+1) or reverse (-1).
        Points already inside the clearance band at the start are only checked against the
        bare body (+1 cm) so the robot can move away from a close object."""
        if len(P) == 0:
            return max_len
        start_close = self._in_box(P[:, 0], P[:, 1], self.clr)
        x = y = th = 0.0
        s = 0.0
        while s < max_len:
            ds = step * direction
            th_new = th + kappa * ds
            if abs(kappa) > 1e-6:
                x += (math.sin(th_new) - math.sin(th)) / kappa
                y += -(math.cos(th_new) - math.cos(th)) / kappa
            else:
                x += ds * math.cos(th)
                y += ds * math.sin(th)
            th = th_new
            c, sn = math.cos(th), math.sin(th)
            dx, dy = P[:, 0] - x, P[:, 1] - y
            X = dx * c + dy * sn
            Y = -dx * sn + dy * c
            hit = self._in_box(X, Y, 0.01) | (self._in_box(X, Y, self.clr) & ~start_close)
            if hit.any():
                return s
            s += step
        return max_len

    def side_open(self, P, side):
        """Median free range of lidar points in the 40-100 deg sector on one side (+1 left)."""
        if self.scan_pts is None or len(self.scan_pts) == 0:
            return 0.0
        S = self.scan_pts
        a = np.degrees(np.arctan2(S[:, 1], S[:, 0])) * side
        m = (a > 40) & (a < 100)
        if not m.any():
            return 3.0
        return float(np.median(np.hypot(S[m, 0], S[m, 1])))

    # ---------- control ----------
    def send(self, vx, wz=0.0):
        vx = max(-self.vmax, min(self.vmax, vx))
        if self.dry:
            vx, wz = 0.0, 0.0
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        self.pub.publish(t)

    def stop_and_exit(self, why):
        if self.done:
            return
        self.get_logger().warn(f'STOP: {why}. travelled {self.dist:.2f} m')
        self.notice(f'정지: {why} (주행 {self.dist:.2f} m)')
        for _ in range(10):
            self.send(0.0)
            time.sleep(0.05)
        self.done = True

    def tick(self):
        if self.done:
            return
        now = time.time()
        if now - self.t0 > self.run_time:
            return self.stop_and_exit(f'실행 시간 {self.run_time:.0f} s 종료')
        if self.batt is not None and self.batt < self.vstop:
            return self.stop_and_exit(f'배터리 {self.batt:.2f} V < {self.vstop} V')
        if self.slip:
            return self.stop_and_exit('wheel slip')
        if now - self.scan_t > self.stale or (self.use_depth and now - self.depth_t > self.stale):
            self.send(0.0)
            if now - self.t0 > 5.0 and now - self.last_log > 1.0:
                self.get_logger().warn('scan/depth stale: holding stop')
                self.last_log = now
                age = max(now - self.scan_t, now - self.depth_t if self.use_depth else 0.0)
                which = '라이다' if now - self.scan_t > self.stale else '카메라 깊이'
                self.notice(f'대기: {which} 데이터 지연 {age:.1f} s')
            return
        P = self.obstacles()
        cands = np.radians(np.arange(-30, 31, 5))
        frees = [self.free_along(P, th) for th in cands]
        straight = frees[len(cands) // 2]
        score = [f - 0.15 * abs(th) for f, th in zip(frees, cands)]
        k = int(np.argmax(score))
        best_th, best_free = float(cands[k]), frees[k]
        vx, wz = 0.0, 0.0
        info = ''
        if self.state == 'turn_rev':
            kappa = -self.turn_side * self.kmax
            back = self.arc_free(P, kappa, -1, max_len=0.10)
            reversed_m = self.escape_start_s - self.signed_s   # encoder distance backwards
            if reversed_m >= self.escape_left or back < 0.03 or time.time() - self.escape_t0 > 6.0:
                self.state = 'turn_fwd'
            else:
                vx = -self.slow
                wz = vx * kappa
                # count real (odometry) travel, not commanded time
                info = f'reversed={reversed_m:.2f}/{self.escape_left:.2f} back_arc={back:.2f}'
        if self.state != 'turn_rev':
            if straight >= self.look and self.state != 'turn_fwd':
                vx = self.speed
                kappa = max(-self.kmax, min(self.kmax, 2.0 * math.sin(best_th) / max(self.look, 0.3)))
                wz = vx * kappa
                self.state = 'drive'
                self.escapes = 0
            else:
                if self.state != 'turn_fwd':
                    # pick the open side once per manoeuvre
                    l, r = self.side_open(P, +1), self.side_open(P, -1)
                    self.turn_side = 1 if l > r else -1
                    self.state = 'turn_fwd'
                    lf, df, src = self.blocker()
                    self.get_logger().warn(f'front blocked (straight {straight:.2f}; lidar {lf:.2f}, depth {df:.2f} -> {src}); turning '
                                           f'{"LEFT" if self.turn_side > 0 else "RIGHT"} (left {l:.2f} m, right {r:.2f} m)')
                    self.notice(f'전방 {straight + self.clr:.2f} m 막힘 ({src}) → '
                                f'{"왼쪽" if self.turn_side > 0 else "오른쪽"}으로 회전')
                # done turning once a near-straight heading is clear
                if best_free >= self.look and abs(best_th) <= math.radians(15):
                    self.state = 'drive'
                    vx = self.speed
                    wz = 0.0
                else:
                    kappa = self.turn_side * self.kmax
                    fwd = self.arc_free(P, kappa, +1)
                    info = f'fwd_arc={fwd:.2f}'
                    # a single noisy short reading must not trigger a reverse
                    self.fwd_hist = (self.fwd_hist + [fwd])[-3:]
                    blocked = len(self.fwd_hist) == 3 and max(self.fwd_hist) < 0.03
                    if not blocked:
                        vx = self.slow if fwd >= 0.03 else 0.0
                        wz = (self.slow if fwd >= 0.03 else 0.0) * kappa
                    elif self.escapes < self.max_esc:
                        back = self.arc_free(P, -kappa, -1, max_len=self.esc_dist)
                        if back >= 0.05:
                            self.escapes += 1
                            self.fwd_hist = []
                            self.state = 'turn_rev'
                            # lidar is blind behind (+-40 deg around 180 returns 0): only reverse
                            # the full 0.15 m over ground just driven forward, else 0.05 m
                            rear_cap = self.esc_dist if self.fwd_dist >= 0.30 else 0.05
                            self.escape_left = min(self.esc_dist, back, rear_cap)
                            self.escape_start_s = self.signed_s
                            self.escape_t0 = time.time()
                            self.notice(f'회전 경로 막힘 → 후진 {self.escape_left:.2f} m 탈출 ({self.escapes}/{self.max_esc})')
                            self.get_logger().warn(f'forward arc blocked ({fwd:.2f}); reverse {self.escape_left:.2f} m '
                                                   f'steering away (cycle {self.escapes}/{self.max_esc})')
                        else:
                            near = P[self._in_box(P[:, 0], P[:, 1], self.clr + 0.02)]
                            self.get_logger().warn('points near body: ' + ' '.join(
                                f'({x:+.3f},{y:+.3f})' for x, y in near[:20]) + f' n={len(near)}')
                            return self.stop_and_exit(f'갇힘: 전진 호 {fwd:.2f} m, 후진 호 {back:.2f} m')
                    else:
                        return self.stop_and_exit(f'후진 탈출 {self.max_esc}회 후에도 전진 불가')
        self.send(vx, wz)
        if now - self.last_log > 1.0:
            self.last_log = now
            o = self.odom or (float('nan'),) * 3
            self.get_logger().info(
                f'{self.state} v={vx:+.2f} wz={wz:+.2f} straight={straight:.2f} best={math.degrees(best_th):+.0f}deg/{best_free:.2f} {info} '
                f'odom=({o[0]:+.2f},{o[1]:+.2f}) vx_meas={o[2]:+.3f} dist={self.dist:.2f} '
                f'batt={self.batt} depth_pts={0 if self.depth_pts is None else len(self.depth_pts)}')


def main():
    rclpy.init()
    n = ForwardIfClear()
    try:
        while rclpy.ok() and not n.done:
            rclpy.spin_once(n, timeout_sec=0.05)
    except KeyboardInterrupt:
        n.stop_and_exit('사용자 중단')
    finally:
        try:
            for _ in range(5):
                n.send(0.0)
                time.sleep(0.05)
        except Exception:
            pass
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
