#!/usr/bin/env python3
"""Read-only nvblox health monitor (CAMERA_LAYER=nvblox only). No publishers; never stops/restarts.

Logs depth input rate, camera_info timestamp sync, TF age (odom -> depth frame), and
/nvblox_node/static_map_slice publish rate & occupied cell count.
Warns (on screen, in --out, and in --events) whenever static_map_slice stops for >= --slice-stale-s
seconds, printing all measured values and the threshold.
"""

import argparse
import datetime
import math
import os
import signal
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from nvblox_msgs.msg import DistanceMapSlice
import tf2_ros


def kst_now():
    return datetime.datetime.now().astimezone().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3] + ' KST'


def stamp_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class NvbloxHealthNode(Node):
    def __init__(self, out_path, events_path, slice_stale_s, startup_grace_s):
        super().__init__('nvblox_health_log')
        self.out_path = out_path
        self.events_path = events_path
        self.slice_stale_s = slice_stale_s
        self.startup_grace_s = startup_grace_s
        self.start_mono = time.monotonic()

        self.depth_count = 0
        self.slice_count = 0
        self.last_slice_mono = None
        self.last_slice_shape = (0, 0)
        self.last_slice_occ = 0
        self.last_depth_enc = '-'
        self.last_depth_stamp = None
        self.last_info_stamp = None
        self.last_info_dt_ms = float('nan')
        self.last_tf_age_s = float('nan')
        self.stale_active = False

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(
            Image, '/camera/depth/image_raw', self._on_depth, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, '/camera/depth/camera_info', self._on_info, qos_profile_sensor_data)
        slice_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            DistanceMapSlice, '/nvblox_node/static_map_slice', self._on_slice, slice_qos)

        self.last_tick_mono = time.monotonic()
        self.create_timer(1.0, self._on_tick)

    def _on_info(self, msg):
        self.last_info_stamp = stamp_to_sec(msg.header.stamp)

    def _on_depth(self, msg):
        self.depth_count += 1
        self.last_depth_enc = msg.encoding or '-'
        d_sec = stamp_to_sec(msg.header.stamp)
        self.last_depth_stamp = d_sec
        if self.last_info_stamp is not None:
            self.last_info_dt_ms = (d_sec - self.last_info_stamp) * 1000.0
        frame = msg.header.frame_id
        if frame:
            try:
                tf = self.tf_buffer.lookup_transform('odom', frame, rclpy.time.Time())
                tf_sec = stamp_to_sec(tf.header.stamp)
                self.last_tf_age_s = d_sec - tf_sec
            except Exception:
                self.last_tf_age_s = float('nan')

    def _on_slice(self, msg):
        self.slice_count += 1
        self.last_slice_mono = time.monotonic()
        self.last_slice_shape = (int(msg.width), int(msg.height))
        unk = msg.unknown_value
        # Occupied cells in nvblox ESDF slice have distance <= 0.0 and != unknown_value
        occ = 0
        for v in msg.data:
            if v != unk and v <= 0.0:
                occ += 1
        self.last_slice_occ = occ

    def _write(self, line, to_events=False, to_screen=False):
        if self.out_path:
            with open(self.out_path, 'a', encoding='utf-8') as f:
                f.write(line + '\n')
        if to_events and self.events_path:
            with open(self.events_path, 'a', encoding='utf-8') as f:
                f.write(line + '\n')
        if to_screen:
            print(line, flush=True)

    def _on_tick(self):
        now = time.monotonic()
        dt = max(now - self.last_tick_mono, 1e-3)
        depth_hz = self.depth_count / dt
        slice_hz = self.slice_count / dt
        self.depth_count = 0
        self.slice_count = 0
        self.last_tick_mono = now

        uptime = now - self.start_mono
        if self.last_slice_mono is None:
            slice_age = uptime
        else:
            slice_age = now - self.last_slice_mono

        info_dt_str = 'nan' if math.isnan(self.last_info_dt_ms) else f'{self.last_info_dt_ms:.1f}'
        tf_age_str = 'nan' if math.isnan(self.last_tf_age_s) else f'{self.last_tf_age_s:.3f}'
        w, h = self.last_slice_shape

        is_stale = (
            (self.last_slice_mono is not None and slice_age >= self.slice_stale_s)
            or (self.last_slice_mono is None and uptime >= self.startup_grace_s)
        )

        if is_stale:
            line = (
                f'NVBLOX STALE {kst_now()}: last_slice_age={slice_age:.2f}s '
                f'(limit={self.slice_stale_s:.2f}s, received={"yes" if self.last_slice_mono is not None else "no"}), '
                f'depth={depth_hz:.1f}Hz, slice={slice_hz:.1f}Hz, enc={self.last_depth_enc}, '
                f'info_dt={info_dt_str}ms, tf_age={tf_age_str}s'
            )
            transition = not self.stale_active
            self.stale_active = True
            self._write(line, to_events=transition, to_screen=True)
        else:
            if self.stale_active:
                rec = (
                    f'NVBLOX RECOVERED {kst_now()}: slice_age={slice_age:.2f}s '
                    f'(limit={self.slice_stale_s:.2f}s), depth={depth_hz:.1f}Hz, slice={slice_hz:.1f}Hz, '
                    f'grid={w}x{h}, occ={self.last_slice_occ}'
                )
                self.stale_active = False
                self._write(rec, to_events=True, to_screen=True)
            line = (
                f'NVBLOX OK {kst_now()}: depth={depth_hz:.1f}Hz, slice={slice_hz:.1f}Hz, '
                f'slice_age={slice_age:.2f}s, grid={w}x{h}, occ={self.last_slice_occ}, '
                f'enc={self.last_depth_enc}, info_dt={info_dt_str}ms, tf_age={tf_age_str}s'
            )
            self._write(line, to_events=False, to_screen=False)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True, help='Health log output file')
    ap.add_argument('--events', default='', help='Optional events log file for STALE/RECOVERED transitions')
    ap.add_argument('--slice-stale-s', type=float, default=1.0, help='Warn when slice age >= this many seconds')
    ap.add_argument('--startup-grace-s', type=float, default=15.0, help='Grace period before first slice')
    ap.add_argument('--pid-file', default='', help='PID file path')
    a = ap.parse_args()

    if a.pid_file:
        with open(a.pid_file, 'w', encoding='utf-8') as f:
            f.write(f'{os.getpid()}\n')

    rclpy.init()
    node = NvbloxHealthNode(a.out, a.events, a.slice_stale_s, a.startup_grace_s)

    def _stop(_sig, _frame):
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if a.pid_file and os.path.exists(a.pid_file):
            try:
                os.remove(a.pid_file)
            except OSError:
                pass


if __name__ == '__main__':
    main()
