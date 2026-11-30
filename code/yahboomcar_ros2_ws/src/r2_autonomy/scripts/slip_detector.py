#!/usr/bin/env python3
"""
Wheel slip detector for R2 (travel-budget version).

Rule: while the wheels report travel but the robot does not actually move,
allow at most `slip_travel_limit` of wheel travel (default 0.08 m, so the stop
lands within ~0.10 m including braking), then
  1. stop: cancel Nav2 goals and publish zero Twist on /cmd_vel for 0.5 s,
  2. mark a virtual wall just ahead of the bumper in the direction of travel
     (PointCloud2 on /slip_obstacles, map frame, re-published at 2 Hz). Both
     costmaps take it as a marking-only observation source, so Nav2 and
     explore_lite treat the spot as an obstacle and replan away from it.
Marks persist until `~/clear_marks` (std_srvs/Trigger) or mark_lifetime_s.

Wheel travel : accumulated encoder distance = displacement of the /odom pose along the
               heading (EKF; translation comes only from the wheel encoders). No velocity
               is used for decisions (operator rule). 30 Hz instead of 100 Hz raw wheel
               odometry + 100 Hz IMU, which cost ~30% CPU in rclpy.
Actual travel: translation-only point-to-plane ICP of the current scan onto the
               window-start scan, yaw fixed from /odom (gyro-only yaw rate), every
               icp_period. A per-beam range comparison failed in cluttered scenes
               (median went negative -> false slips). If ICP cannot constrain the forward
               direction it falls back to slam_toolbox /pose displacement.
No TF listener (rclpy /tf at ~75 Hz is expensive on the Jetson).
"""
import math
import struct

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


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


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SlipDetector(Node):
    def __init__(self):
        super().__init__('slip_detector')
        p = self.declare_parameter
        p('wheel_odom_topic', '/odom')
        p('scan_topic', '/scan')
        p('pose_topic', '/pose')
        p('slip_travel_limit', 0.08)      # m of wheel travel without real motion -> stop
        p('slip_ratio', 0.30)             # actual < ratio * wheel  => slipping
        p('confirm_ratio', 0.50)          # actual >= ratio * wheel => moving, restart window
        p('confirm_min_travel', 0.04)     # m, minimum wheel travel before a window can be confirmed
        p('laser_yaw', 0.0)               # base_link -> laser yaw (4ROS: 0)
        p('laser_x', 0.0435)              # base_link -> laser x
        p('sector_half_angle_deg', 30.0)
        p('sector_max_range', 4.0)
        p('min_sector_beams', 15)
        p('front_edge', 0.19)             # footprint front x (base_footprint)
        p('rear_edge', -0.16)             # footprint rear x
        p('half_width', 0.10)
        p('mark_gap', 0.05)               # wall placed this far beyond the bumper
        p('mark_depth', 0.10)
        p('mark_lifetime_s', 0.0)         # 0 = keep until ~/clear_marks
        p('max_marks', 30)
        p('stop_cooldown_s', 2.0)
        p('icp_period', 0.3)
        p('act_on_slip', True)            # False: only report (no stop, no cancel, no wall mark)
        p('reason_log', '~/r2_logs/explore_prep_20261124_0726/stop_reasons.log')
        p('popup', True)
        p('min_info_x', 0.05)
        p('cancel_action_names', ['navigate_to_pose', 'navigate_through_poses', 'follow_path'])
        g = lambda n: self.get_parameter(n).value
        self.limit = g('slip_travel_limit')
        self.slip_ratio = g('slip_ratio')
        self.confirm_ratio = g('confirm_ratio')
        self.confirm_min = g('confirm_min_travel')
        self.laser_yaw = g('laser_yaw')
        self.laser_x = g('laser_x')
        self.half_sector = math.radians(g('sector_half_angle_deg'))
        self.sector_max = g('sector_max_range')
        self.min_beams = int(g('min_sector_beams'))
        self.front_edge, self.rear_edge = g('front_edge'), g('rear_edge')
        self.half_width = g('half_width')
        self.mark_gap, self.mark_depth = g('mark_gap'), g('mark_depth')
        self.mark_life = g('mark_lifetime_s')
        self.max_marks = int(g('max_marks'))
        self.cooldown = g('stop_cooldown_s')
        self.icp_period = g('icp_period')
        self.min_info_x = g('min_info_x')
        self.act = g('act_on_slip')
        self.notice = StopNotice(self, g('reason_log'), popup=g('popup'))

        self.wheel_s = 0.0          # signed wheel travel in window
        self.gyro_yaw = 0.0         # yaw change in window (from /odom orientation)
        self.odom_yaw = None
        self.start_yaw = None
        self.last_odom_t = None
        self.last_xy = None
        self.seg = 0.0
        self.last_move_t = None
        self.start_pts = None       # start-of-window scan points (laser frame)
        self.last_icp_t = 0.0
        self.start_pose = None      # slam pose at window start
        self.pose = None            # latest slam pose (x, y, yaw)
        self.still_since = None
        self.cooldown_until = 0.0
        self.is_slipping = False
        self.marks = []             # list of (t, [(x, y, z), ...])

        self.create_subscription(Odometry, g('wheel_odom_topic'), self.odom_cb, 20)
        self.create_subscription(LaserScan, g('scan_topic'), self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, g('pose_topic'), self.pose_cb, 10)
        self.slip_pub = self.create_publisher(Bool, 'slip_detected', 10)
        self.stop_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mark_pub = self.create_publisher(PointCloud2, '/slip_obstacles', 1)
        self.cancel_clients = [(n, self.create_client(CancelGoal, f'/{n}/_action/cancel_goal'))
                               for n in g('cancel_action_names')]
        self.create_service(Trigger, '~/clear_marks', self.clear_cb)
        self.create_timer(0.5, self.publish_marks)
        self.stop_timer = None
        self.stop_count = 0
        self.get_logger().info(
            f'Slip detector: stop after {self.limit:.2f} m wheel travel without lidar-confirmed motion')

    # ---------------- inputs ----------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_cb(self, msg):
        """Encoder DISTANCE only (operator rule): signed displacement of the wheel-odometry
        pose along the heading. No measured velocity is used for any decision."""
        t = self.now()
        p = msg.pose.pose.position
        self.odom_yaw = yaw_of(msg.pose.pose.orientation)
        if self.start_yaw is None:
            self.start_yaw = self.odom_yaw
        if self.last_xy is not None:
            dx, dy = p.x - self.last_xy[0], p.y - self.last_xy[1]
            ds = dx * math.cos(self.odom_yaw) + dy * math.sin(self.odom_yaw)
            self.seg += ds
            # a direction change (>= 5 mm the other way) starts a new window
            if abs(self.seg) >= 0.005:
                if abs(self.wheel_s) > 0.005 and self.seg * self.wheel_s < 0:
                    self.reset_window('direction change')
                self.wheel_s += self.seg
                self.seg = 0.0
                self.last_move_t = t
            elif self.last_move_t is not None and t - self.last_move_t > 0.5 and abs(self.wheel_s) > 0.0:
                self.reset_window('no encoder distance for 0.5 s')
        self.last_xy = (p.x, p.y)
        d = self.odom_yaw - self.start_yaw
        self.gyro_yaw = math.atan2(math.sin(d), math.cos(d))

    def pose_cb(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def scan_cb(self, msg):
        if self.start_pts is None:
            self.start_pts = self.scan_points(msg)
            self.start_pose = self.pose
            return
        s = abs(self.wheel_s)
        if s < 0.02 or self.now() < self.cooldown_until:
            return
        # ICP costs ~0.1-0.3 s on the Jetson: evaluate at most every icp_period
        if self.now() - self.last_icp_t < self.icp_period:
            return
        self.last_icp_t = self.now()
        actual = self.scan_displacement(msg)
        src = 'lidar'
        if actual is None:
            actual = self.pose_displacement()
            src = 'slam'
        if actual is None:
            return  # cannot judge (open space and no new scan match yet)
        if actual >= self.confirm_ratio * s and s >= self.confirm_min:
            self.reset_window('motion confirmed', msg)
            return
        if s >= self.limit and actual < self.slip_ratio * s:
            self.on_slip(s, actual, src)
            self.reset_window('slip handled', msg)

    # ---------------- motion estimate ----------------
    @staticmethod
    def scan_points(msg, rmax=4.0, n_max=300):
        r = np.asarray(msg.ranges, dtype=np.float64)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > 0.25) & (r < rmax)
        P = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
        if len(P) > n_max:
            P = P[np.linspace(0, len(P) - 1, n_max).astype(int)]
        return P

    def scan_displacement(self, msg):
        """Robot displacement along the travel direction since the window start, from a
        translation-only point-to-plane ICP of the current scan onto the start scan with
        the yaw change fixed from /odom (gyro). None if the geometry cannot constrain the
        forward direction (e.g. long featureless corridor)."""
        src = self.scan_points(msg)
        dst = self.start_pts
        if dst is None or len(src) < 30 or len(dst) < 30:
            return None
        c, sn = math.cos(self.gyro_yaw), math.sin(self.gyro_yaw)
        Rs = src @ np.array([[c, -sn], [sn, c]]).T
        t = np.zeros(2)
        n = None
        for k in range(15):
            S = Rs + t
            d2 = ((S[:, None, :] - dst[None, :, :]) ** 2).sum(-1)
            j = d2.argmin(1)
            dmin = np.sqrt(d2[np.arange(len(S)), j])
            m = dmin < max(0.15 * (0.8 ** k), 0.04)
            if m.sum() < 20:
                return None
            B, A = dst[j[m]], S[m]
            D = ((B[:, None, :] - dst[None, :, :]) ** 2).sum(-1)
            nn = np.argsort(D, 1)[:, 1:5]
            tang = dst[nn[:, -1]] - dst[nn[:, 0]]
            n = np.stack([-tang[:, 1], tang[:, 0]], 1)
            n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
            dt = np.linalg.solve(n.T @ n + 1e-6 * np.eye(2), n.T @ (((B - A) * n).sum(1)))
            t = t + dt
            if np.linalg.norm(dt) < 1e-4:
                break
        if float((n[:, 0] ** 2).mean()) < self.min_info_x:
            return None
        along = float(t[0]) if self.wheel_s > 0.0 else -float(t[0])
        return max(0.0, along)

    def pose_displacement(self):
        if self.start_pose is None or self.pose is None or self.pose is self.start_pose:
            return None
        if self.pose == self.start_pose:
            return None  # no new scan match since window start
        return math.hypot(self.pose[0] - self.start_pose[0], self.pose[1] - self.start_pose[1])

    def reset_window(self, why, scan=None):
        self.wheel_s = 0.0
        self.gyro_yaw = 0.0
        self.start_yaw = self.odom_yaw
        self.start_pts = self.scan_points(scan) if scan else None
        self.start_pose = self.pose
        if self.is_slipping and why != 'slip handled':
            self.is_slipping = False
            self.get_logger().info('Slip resolved')
            self.slip_pub.publish(Bool(data=False))

    # ---------------- reaction ----------------
    def on_slip(self, wheel, actual, src):
        forward = self.wheel_s > 0.0
        self.is_slipping = True
        self.slip_pub.publish(Bool(data=True))
        self.get_logger().error(
            f'Slip: wheels {wheel:.3f} m {"forward" if forward else "reverse"}, actual {actual:.3f} m '
            f'({src}). ' + ('Stopping and marking obstacle.' if self.act else 'Report only (act_on_slip false).'))
        self.cooldown_until = self.now() + self.cooldown
        self.notice(f'헛바퀴: 바퀴 {wheel * 100:.1f} cm / 실제 {actual * 100:.1f} cm ({"라이다" if src == "lidar" else "SLAM"})'
                    + (' → 정지, 벽 표시' if self.act else ' (무시, 계속 주행)'), popup=self.act)
        if not self.act:
            return
        self.cancel_nav()
        self.stop_count = 0
        if self.stop_timer is None:
            self.stop_timer = self.create_timer(0.05, self.stop_tick)
        self.add_mark(forward)

    def stop_tick(self):
        self.stop_pub.publish(Twist())
        self.stop_count += 1
        if self.stop_count >= 10:
            self.stop_timer.cancel()
            self.destroy_timer(self.stop_timer)
            self.stop_timer = None

    def cancel_nav(self):
        req = CancelGoal.Request()  # zero UUID + zero stamp = cancel all
        for name, client in self.cancel_clients:
            if client.service_is_ready():
                client.call_async(req)
                self.get_logger().info(f'Cancel-all sent to {name}')

    def add_mark(self, forward):
        if self.pose is None:
            self.get_logger().warn('No slam /pose yet; cannot place slip obstacle')
            return
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        if forward:
            xs = [self.front_edge + self.mark_gap + d for d in (0.0, self.mark_depth / 2, self.mark_depth)]
        else:
            xs = [self.rear_edge - self.mark_gap - d for d in (0.0, self.mark_depth / 2, self.mark_depth)]
        w = self.half_width + 0.05
        ys = [-w + i * 0.025 for i in range(int(round(2 * w / 0.025)) + 1)]
        pts = [(x + bx * c - by * s, y + bx * s + by * c, 0.10) for bx in xs for by in ys]
        self.marks.append((self.now(), pts))
        self.marks = self.marks[-self.max_marks:]
        self.get_logger().warn(f'Slip obstacle #{len(self.marks)} at map ({pts[len(pts)//2][0]:.2f}, '
                               f'{pts[len(pts)//2][1]:.2f})')
        self.publish_marks()

    def publish_marks(self):
        if self.mark_life > 0.0:
            t = self.now()
            self.marks = [m for m in self.marks if t - m[0] < self.mark_life]
        pts = [p for _, ps in self.marks for p in ps]
        msg = PointCloud2()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height = 1
        msg.width = len(pts)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(pts)
        msg.is_dense = True
        msg.data = b''.join(struct.pack('<fff', *p) for p in pts)
        self.mark_pub.publish(msg)

    def clear_cb(self, req, resp):
        n = len(self.marks)
        self.marks = []
        self.publish_marks()
        resp.success = True
        resp.message = f'cleared {n} slip obstacle marks'
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = SlipDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
