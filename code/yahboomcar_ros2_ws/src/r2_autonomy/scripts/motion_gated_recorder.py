#!/usr/bin/env python3
"""Motion-gated bag recorder + cmd_vel gate (operator request 2026-11-24).

- Teleop / autonomy publish to /cmd_vel_raw. A non-zero command while the recorder is
  paused first RESUMES recording (pre-roll flushed, latched topics re-written), and only
  then is it forwarded to /cmd_vel. Zero (stop) commands are always forwarded at once.
  /JoyState True (gamepad START) also resumes recording ahead of the first command.
- Recording pauses after `idle_pause_s` with no non-zero command and no encoder distance
  (change of the /odom position). Measured velocity is not used.
- Heavy / motion topics (scan, tf, odom, imu, joint states, slam pose, map, camera info)
  are kept in a `preroll_s` ring buffer while paused and flushed on resume.
- Camera images are subscribed only while recording, throttled per topic.
  /camera/depth/points is not recorded.
- Light topics (battery, stop reason, cmd_vel, joy, slip, diagnostics) record always.
- /tf_static, /robot_description and the latest /map are written at start and on every
  resume. The first `imu_bias_s` of /imu/data_raw is written at start (gyro bias, robot
  stationary).
Writes mcap with zstd chunk compression (storage preset zstd_fast) via rosbag2_py.
"""
import collections
import os
import time

import rclpy
import rosbag2_py
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String

LIGHT = ['/battery_voltage', '/stop_reason', '/cmd_vel', '/joy', '/JoyState',
         '/slip_detected', '/diagnostics']
GATED = ['/scan', '/tf', '/odom', '/ackermann_steering_controller/odometry', '/imu/data_raw',
         '/joint_states', '/pose', '/map', '/camera/color/camera_info',
         '/camera/depth/camera_info']
LATCHED = ['/tf_static', '/robot_description', '/map']
IMAGES = {'/camera/color/image_raw': 1.0, '/camera/depth/image_raw': 2.0}   # Hz
THROTTLE = {'/camera/color/camera_info': 1.0, '/camera/depth/camera_info': 1.0}


class GatedRecorder(Node):
    def __init__(self):
        super().__init__('motion_gated_recorder')
        p = self.declare_parameter
        p('output', '')
        p('preroll_s', 3.0)
        p('idle_pause_s', 5.0)
        p('imu_bias_s', 10.0)
        p('move_eps', 0.005)
        p('max_bagfile_size', 1024 * 1024 * 1024)
        g = lambda n: self.get_parameter(n).value
        self.preroll, self.idle = g('preroll_s'), g('idle_pause_s')
        self.imu_bias_until = time.time() + g('imu_bias_s')
        self.eps = g('move_eps')
        out = g('output') or time.strftime('/data/bags/manual_%Y%m%d_%H%M')
        self.out = out

        types = dict((n, t[0]) for n, t in self.get_topic_names_and_types())
        self.writer = rosbag2_py.SequentialWriter()
        so = rosbag2_py.StorageOptions(uri=out, storage_id='mcap',
                                       max_bagfile_size=int(g('max_bagfile_size')))
        so.storage_preset_profile = 'zstd_fast'
        self.writer.open(so, rosbag2_py.ConverterOptions('cdr', 'cdr'))
        self.created = set()
        self.types = types

        def ensure(topic, typ):
            if topic not in self.created:
                self.writer.create_topic(rosbag2_py.TopicMetadata(topic, typ, 'cdr'))
                self.created.add(topic)
        self.ensure = ensure

        be = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST)
        latched = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.buf = collections.deque()       # (t_ns, topic, data) pre-roll
        self.latched = {}                     # topic -> list of raw msgs (tf_static: all)
        self.last_kept = {}
        self.recording = False
        self.last_motion = 0.0
        self.last_xy = None
        self.n_written = 0
        self.bytes_written = 0
        self.seg_counts = {}
        self.rec_t0 = 0.0
        self.rec_b0 = 0
        self.img_subs = []
        self.resumes = []

        for t in LIGHT:
            if t in types:
                self.create_subscription(get_message(types[t]), t,
                                         lambda m, t=t: self.on_light(t, m), be, raw=True)
        for t in GATED:
            if t in types and t != '/map':
                self.create_subscription(get_message(types[t]), t,
                                         lambda m, t=t: self.on_gated(t, m), be, raw=True)
        for t in LATCHED:
            if t in types:
                self.create_subscription(get_message(types[t]), t,
                                         lambda m, t=t: self.on_latched(t, m), latched, raw=True)
        self.create_subscription(Twist, '/cmd_vel_raw', self.on_cmd, 10)
        self.create_subscription(Bool, '/JoyState', self.on_joystate, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/motion_recorder/state', 10)
        self.ensure('/cmd_vel_raw', 'geometry_msgs/msg/Twist')
        self.ensure('/motion_recorder/state', 'std_msgs/msg/String')
        self.create_timer(0.5, self.tick)
        self.get_logger().info(f'recording to {out} (paused until motion; IMU bias capture '
                               f'{g("imu_bias_s"):.0f} s)')
        self.publish_state('paused (startup, imu bias capture)')

    # ---------- writing ----------
    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def write(self, topic, data, t_ns=None):
        typ = self.types.get(topic)
        if typ is None:
            return
        self.ensure(topic, typ)
        self.writer.write(topic, data, t_ns or self.now_ns())
        self.n_written += 1
        self.bytes_written += len(data)
        self.seg_counts[topic] = self.seg_counts.get(topic, 0) + 1

    def publish_state(self, text):
        m = String(data=text)
        self.state_pub.publish(m)
        self.writer.write('/motion_recorder/state', serialize_message(m), self.now_ns())

    # ---------- callbacks ----------
    def on_light(self, topic, data):
        self.write(topic, data)

    def keep_throttled(self, topic, hz):
        t = time.time()
        if t - self.last_kept.get(topic, 0.0) < 1.0 / hz:
            return False
        self.last_kept[topic] = t
        return True

    def on_gated(self, topic, data):
        if topic in THROTTLE and not self.keep_throttled(topic, THROTTLE[topic]):
            return
        t = self.now_ns()
        if self.recording or (topic == '/imu/data_raw' and time.time() < self.imu_bias_until):
            self.write(topic, data, t)
            return
        self.buf.append((t, topic, data))
        cut = t - int(self.preroll * 1e9)
        while self.buf and self.buf[0][0] < cut:
            self.buf.popleft()

    def on_latched(self, topic, data):
        if topic == '/tf_static':
            lst = self.latched.setdefault(topic, [])
            if data not in lst:
                lst.append(data)
        else:
            self.latched[topic] = [data]
        if self.recording or self.n_written == 0 or topic == '/tf_static':
            self.write(topic, data)

    def on_image(self, topic, data):
        if self.recording and self.keep_throttled(topic, IMAGES[topic]):
            self.write(topic, data)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.last_xy is None:
            self.last_xy = (p.x, p.y)
            return
        if abs(p.x - self.last_xy[0]) + abs(p.y - self.last_xy[1]) > self.eps:
            self.last_xy = (p.x, p.y)
            self.last_motion = time.time()
            if not self.recording:
                self.resume('encoder distance')

    def on_joystate(self, msg):
        if msg.data:
            self.resume('gamepad START')

    def on_cmd(self, msg):
        moving = abs(msg.linear.x) > 1e-4 or abs(msg.angular.z) > 1e-4 or abs(msg.linear.y) > 1e-4
        if moving:
            self.last_motion = time.time()
            if not self.recording:
                self.resume('cmd_vel_raw')
        self.write('/cmd_vel_raw', serialize_message(msg))
        self.cmd_pub.publish(msg)     # forwarded only after resume() returned

    # ---------- gate ----------
    def resume(self, why):
        if self.recording:
            return
        t0 = time.perf_counter()
        n = len(self.buf)
        while self.buf:
            t, topic, data = self.buf.popleft()
            self.write(topic, data, t)
        for topic, lst in self.latched.items():
            for d in lst:
                self.write(topic, d)
        self.recording = True
        self.last_motion = time.time()
        self.rec_t0, self.rec_b0, self.seg_counts = time.time(), self.bytes_written, {}
        for topic in IMAGES:
            if topic in self.types:
                self.img_subs.append(self.create_subscription(
                    get_message(self.types[topic]), topic,
                    lambda m, t=topic: self.on_image(t, m),
                    QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT), raw=True))
        dt = (time.perf_counter() - t0) * 1000.0
        self.resumes.append(dt)
        self.publish_state(f'recording ({why})')
        self.get_logger().info(f'RESUME ({why}): pre-roll {n} msgs flushed, gate open after {dt:.1f} ms')

    def pause(self):
        self.recording = False
        for s in self.img_subs:
            self.destroy_subscription(s)
        self.img_subs = []
        self.publish_state('paused (stationary)')
        dur = max(time.time() - self.rec_t0, 1e-3)
        mb = (self.bytes_written - self.rec_b0) / 1e6
        self.get_logger().info(f'PAUSE: no command / encoder distance for {self.idle:.0f} s. Segment '
                               f'{dur:.1f} s, {mb:.1f} MB uncompressed ({mb / dur * 60:.0f} MB/min); '
                               + ', '.join(f'{k}:{v}' for k, v in sorted(self.seg_counts.items())))

    def tick(self):
        if self.recording and time.time() - self.last_motion > self.idle:
            self.pause()


def main():
    rclpy.init()
    n = GatedRecorder()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n.cmd_pub.publish(Twist())
        except Exception:
            pass
        del n.writer          # closes the bag and writes metadata.yaml
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
