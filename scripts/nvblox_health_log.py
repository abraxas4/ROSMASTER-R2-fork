#!/usr/bin/env python3
"""Read-only nvblox health monitor (CAMERA_LAYER=nvblox only). No publishers; never stops/restarts.

2027-01-02 (Claude nvblox implementation review):
- Also checks depth input and TF age, not only static_map_slice.
  WARN when depth rate < --depth-min-hz, or no depth for > --depth-gap-s, or TF age > --tf-age-max-s,
  or TF is unavailable. Every WARN line prints the measured values and the thresholds.
- When depth stops, also logs that marks of the last camera view do not decay
  (nvblox exclude_last_view_from_decay: true, unchanged).
- Logs STARTING (not OK) until the first slice arrives. OK only when slice, depth and TF are all healthy.
- Lower CPU: depth / camera_info / slice are subscribed raw (serialized bytes); only the header
  (and encoding) is read from depth and camera_info, slice cells are counted with numpy.
  TF is looked up once per second (in the 1 s report), not per depth frame.
- camera_info time difference: depth stamp is compared with the nearest of the recent camera_info stamps.
"""

import argparse
import collections
import datetime
import math
import os
import signal
import struct
import sys
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from nvblox_msgs.msg import DistanceMapSlice
from tf2_msgs.msg import TFMessage


def kst_now():
    return datetime.datetime.now().astimezone().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3] + ' KST'


def stamp_to_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _cdr_header(buf):
    """Return (stamp_sec, frame_id, offset_after_header) from a serialized ROS 2 message with a std_msgs/Header first."""
    mv = memoryview(buf)
    endian = '<' if mv[1] == 1 else '>'
    sec, nsec = struct.unpack_from(endian + 'iI', mv, 4)
    slen = struct.unpack_from(endian + 'I', mv, 12)[0]
    frame = bytes(mv[16:16 + max(slen - 1, 0)]).decode('utf-8', 'replace') if slen > 0 else ''
    off = 16 + slen
    return float(sec) + float(nsec) * 1e-9, frame, off, endian


def parse_image_header(buf):
    """sensor_msgs/Image: Header, height, width, encoding. Pixel data is not touched."""
    stamp, frame, off, endian = _cdr_header(buf)
    mv = memoryview(buf)
    off = (off + 3) & ~3
    height, width = struct.unpack_from(endian + 'II', mv, off)
    off += 8
    elen = struct.unpack_from(endian + 'I', mv, off)[0]
    enc = bytes(mv[off + 4:off + 4 + max(elen - 1, 0)]).decode('utf-8', 'replace') if elen > 0 else ''
    return stamp, frame, enc, width, height


def parse_slice_raw(buf):
    """nvblox_msgs/DistanceMapSlice -> (width, height, unknown_value, float32 array view)."""
    _stamp, _frame, off, endian = _cdr_header(buf)
    mv = memoryview(buf)
    off = (off + 3) & ~3
    off += 4  # resolution float32
    width, height = struct.unpack_from(endian + 'II', mv, off)
    off += 8
    # 8-byte alignment is relative to the CDR body, which starts after the 4-byte encapsulation.
    off = 4 + ((off - 4 + 7) & ~7)
    off += 24  # origin Point (3 x float64)
    off = (off + 3) & ~3
    unk = struct.unpack_from(endian + 'f', mv, off)[0]
    off += 4
    n = struct.unpack_from(endian + 'I', mv, off)[0]
    off += 4
    dt = np.dtype('<f4' if endian == '<' else '>f4')
    data = np.frombuffer(mv[off:off + 4 * n], dtype=dt) if n > 0 else np.zeros(0, dtype=dt)
    return int(width), int(height), float(unk), data


class NvbloxHealthNode(Node):
    def __init__(self, a):
        super().__init__('nvblox_health_log')
        self.out_path = a.out
        self.events_path = a.events
        self.slice_stale_s = a.slice_stale_s
        self.startup_grace_s = a.startup_grace_s
        self.depth_min_hz = a.depth_min_hz
        self.depth_gap_s = a.depth_gap_s
        self.tf_age_max_s = a.tf_age_max_s
        self.start_mono = time.monotonic()

        self.depth_times = collections.deque()
        self.slice_times = collections.deque()
        self.last_depth_mono = None
        self.last_slice_mono = None
        self.first_nonempty_slice_mono = None
        self.empty_slice_count = 0
        self.last_slice_shape = (0, 0)
        self.last_slice_occ = 0
        self.last_depth_enc = '-'
        self.depth_frame = ''
        self.last_depth_stamp = None
        self.info_stamps = collections.deque(maxlen=a.info_ring)
        self.depth_stamps = collections.deque(maxlen=a.info_ring)
        self.last_info_dt_ms = float('nan')
        self.last_tf_age_s = float('nan')
        self.tf_error = 'not looked up yet'
        self.state = None  # STARTING / OK / WARN / STALE

        # TF age without tf2_ros (its Python listener deserializes every /tf message into objects,
        # ~14 % of one core measured 00:5x). /tf is taken raw and only the stamp of the dynamic
        # odom -> base_footprint edge is kept. Checked against tf2 lookup_transform('odom',
        # 'camera_depth_optical_frame'): same stamp (the rest of that chain is static).
        self.odom_tf_stamp = None
        self.odom_tf_recv_mono = None
        self.create_subscription(
            TFMessage, '/tf', self._on_tf, QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                                     durability=DurabilityPolicy.VOLATILE), raw=True)

        self.create_subscription(
            Image, '/camera/depth/image_raw', self._on_depth, qos_profile_sensor_data, raw=True)
        self.create_subscription(
            CameraInfo, '/camera/depth/camera_info', self._on_info, qos_profile_sensor_data, raw=True)
        slice_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            DistanceMapSlice, '/nvblox_node/static_map_slice', self._on_slice, slice_qos, raw=True)

        self.last_report_mono = time.monotonic()
        self.create_timer(a.check_period_s, self._on_check)
        self.create_timer(1.0, self._on_report)
        self._write(
            f'NVBLOX HEALTH START {kst_now()}: thresholds depth_min={self.depth_min_hz:.1f}Hz, '
            f'depth_gap={self.depth_gap_s * 1000:.0f}ms, tf_age_max={self.tf_age_max_s:.2f}s, '
            f'slice_stale={self.slice_stale_s:.2f}s, startup_grace={self.startup_grace_s:.1f}s, '
            f'check_period={a.check_period_s:.2f}s', to_screen=True)

    # ---- subscriptions (raw serialized bytes) ----
    def _on_info(self, buf):
        try:
            stamp, _f, _o, _e = _cdr_header(buf)
        except Exception:
            return
        self.info_stamps.append(stamp)

    def _on_depth(self, buf):
        self.last_depth_mono = time.monotonic()
        self.depth_times.append(self.last_depth_mono)
        try:
            d_sec, frame, enc, _w, _h = parse_image_header(buf)
        except Exception:
            return
        self.last_depth_enc = enc or '-'
        if frame:
            self.depth_frame = frame
        self.last_depth_stamp = d_sec
        self.depth_stamps.append(d_sec)

    def _on_tf(self, buf):
        try:
            mv = memoryview(buf)
            e = '<' if mv[1] == 1 else '>'
            off = 4
            k = struct.unpack_from(e + 'I', mv, off)[0]
            off += 4
            for _ in range(k):
                sec, nsec = struct.unpack_from(e + 'iI', mv, off)
                off += 8
                l = struct.unpack_from(e + 'I', mv, off)[0]
                parent = bytes(mv[off + 4:off + 3 + l]) if l > 0 else b''
                off += 4 + l
                off = (off + 3) & ~3
                l = struct.unpack_from(e + 'I', mv, off)[0]
                child = bytes(mv[off + 4:off + 3 + l]) if l > 0 else b''
                off += 4 + l
                off = 4 + ((off - 4 + 7) & ~7)
                off += 56  # translation xyz + rotation xyzw (float64)
                if parent == b'odom' and child == b'base_footprint':
                    self.odom_tf_stamp = float(sec) + float(nsec) * 1e-9
                    self.odom_tf_recv_mono = time.monotonic()
        except Exception as ex:
            self.tf_error = f'/tf raw parse failed: {ex}'

    def _on_slice(self, buf):
        self.last_slice_mono = time.monotonic()
        self.slice_times.append(self.last_slice_mono)
        try:
            w, h, unk, data = parse_slice_raw(buf)
        except Exception as e:
            self._write(f'NVBLOX HEALTH PARSE ERROR {kst_now()}: slice raw parse failed: {e}', to_screen=True)
            return
        self.last_slice_shape = (w, h)
        # 2027-01-02 (Claude review): an empty slice (grid 0x0) does not end STARTING.
        if w > 0 and h > 0:
            if self.first_nonempty_slice_mono is None:
                self.first_nonempty_slice_mono = self.last_slice_mono
        else:
            self.empty_slice_count += 1
        if data.size:
            self.last_slice_occ = int(np.count_nonzero((data != unk) & (data <= 0.0)))
        else:
            self.last_slice_occ = 0

    def _write(self, line, to_events=False, to_screen=False):
        if self.out_path:
            with open(self.out_path, 'a', encoding='utf-8') as f:
                f.write(line + '\n')
        if to_events and self.events_path:
            with open(self.events_path, 'a', encoding='utf-8') as f:
                f.write(line + '\n')
        if to_screen:
            print(line, flush=True)

    # ---- TF once per second ----
    def _update_tf(self):
        if self.odom_tf_stamp is None:
            self.last_tf_age_s = float('nan')
            if not self.tf_error.startswith('/tf raw parse'):
                self.tf_error = 'no odom -> base_footprint on /tf yet'
            return
        now_s = self.get_clock().now().nanoseconds * 1e-9
        self.last_tf_age_s = now_s - self.odom_tf_stamp
        self.tf_error = ''

    def _eval(self, now, depth_hz, slice_hz):
        uptime = now - self.start_mono
        slice_age = uptime if self.last_slice_mono is None else now - self.last_slice_mono
        depth_gap = uptime if self.last_depth_mono is None else now - self.last_depth_mono
        w, h = self.last_slice_shape
        info_dt_str = 'nan' if math.isnan(self.last_info_dt_ms) else f'{self.last_info_dt_ms:.1f}'
        tf_age_str = 'nan' if math.isnan(self.last_tf_age_s) else f'{self.last_tf_age_s:.3f}'
        vals = (
            f'depth={depth_hz:.1f}Hz, depth_gap={depth_gap * 1000:.0f}ms, slice={slice_hz:.1f}Hz, '
            f'slice_age={slice_age:.2f}s, grid={w}x{h}, occ={self.last_slice_occ}, '
            f'enc={self.last_depth_enc}, info_dt={info_dt_str}ms, tf_age={tf_age_str}s'
        )
        reasons = []
        depth_bad = False
        if depth_gap > self.depth_gap_s:
            depth_bad = True
            reasons.append(f'depth_gap={depth_gap * 1000:.0f}ms > {self.depth_gap_s * 1000:.0f}ms')
        if depth_hz < self.depth_min_hz:
            depth_bad = True
            reasons.append(f'depth={depth_hz:.1f}Hz < {self.depth_min_hz:.1f}Hz')
        if math.isnan(self.last_tf_age_s):
            reasons.append(f'tf unavailable ({self.tf_error})')
        elif self.last_tf_age_s > self.tf_age_max_s:
            reasons.append(f'tf_age={self.last_tf_age_s:.3f}s > {self.tf_age_max_s:.2f}s')
        if depth_bad:
            reasons.append('depth stopped/low: marks of the last camera view do not decay '
                           '(exclude_last_view_from_decay=true)')

        if self.first_nonempty_slice_mono is None:
            if uptime >= self.startup_grace_s:
                new = 'STALE'
                line = (f'NVBLOX STALE {kst_now()}: no slice with cells received, uptime={uptime:.2f}s '
                        f'(startup_grace={self.startup_grace_s:.1f}s), empty_slices={self.empty_slice_count}; {vals}')
            else:
                new = 'STARTING'
                line = (f'NVBLOX STARTING {kst_now()}: waiting for first slice with cells, uptime={uptime:.2f}s '
                        f'(startup_grace={self.startup_grace_s:.1f}s), empty_slices={self.empty_slice_count}; {vals}')
        elif slice_age >= self.slice_stale_s:
            new = 'STALE'
            line = (f'NVBLOX STALE {kst_now()}: last_slice_age={slice_age:.2f}s '
                    f'(limit={self.slice_stale_s:.2f}s); {vals}')
        elif reasons:
            new = 'WARN'
            line = f'NVBLOX WARN {kst_now()}: ' + '; '.join(reasons) + f'; {vals}'
        else:
            new = 'OK'
            line = f'NVBLOX OK {kst_now()}: {vals}'
        return new, line

    def _transition(self, new, line, periodic):
        changed = new != self.state
        prev = self.state
        self.state = new
        if changed and prev is not None:
            self._write(f'NVBLOX STATE {kst_now()}: {prev} -> {new}', to_events=True, to_screen=True)
        if new in ('WARN', 'STALE'):
            self._write(line, to_events=changed, to_screen=True)
        elif periodic:
            self._write(line, to_events=False, to_screen=False)
        elif changed:
            self._write(line, to_events=False, to_screen=True)

    def _rates(self, now):
        # Rolling 1 s window, so the 0.2 s fast check and the 1 s report use the same rate.
        for dq in (self.depth_times, self.slice_times):
            while dq and now - dq[0] > 1.0:
                dq.popleft()
        span = min(1.0, max(now - self.start_mono, 1e-3))
        return len(self.depth_times) / span, len(self.slice_times) / span

    def _on_check(self):
        # Fast check (default 0.2 s) so a depth stop is reported within ~1 s.
        now = time.monotonic()
        depth_hz, slice_hz = self._rates(now)
        new, line = self._eval(now, depth_hz, slice_hz)
        if new != self.state:
            self._transition(new, line, periodic=False)

    def _on_report(self):
        now = time.monotonic()
        self._update_tf()
        # Compare after both rings have had time to receive the matching camera_info
        # (depth often arrives before its own camera_info, so comparing in the depth callback
        # picked the previous camera_info, ~33 ms = one 30 Hz frame).
        if self.depth_stamps and self.info_stamps:
            infos = list(self.info_stamps)
            dts = []
            for ds in self.depth_stamps:
                best = min(infos, key=lambda s: abs(ds - s))
                dts.append((ds - best) * 1000.0)
            dts.sort()
            self.last_info_dt_ms = dts[len(dts) // 2]
        depth_hz, slice_hz = self._rates(now)
        new, line = self._eval(now, depth_hz, slice_hz)
        self._transition(new, line, periodic=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True, help='Health log output file')
    ap.add_argument('--events', default='', help='Optional events log file for state transitions')
    ap.add_argument('--slice-stale-s', type=float, default=1.0, help='Warn when slice age >= this many seconds')
    ap.add_argument('--startup-grace-s', type=float, default=15.0, help='Grace period before first slice')
    ap.add_argument('--depth-min-hz', type=float, default=5.0, help='WARN when depth rate over the last 1 s is below this')
    ap.add_argument('--depth-gap-s', type=float, default=0.2, help='WARN when no depth frame arrived for longer than this')
    ap.add_argument('--tf-age-max-s', type=float, default=0.5, help='WARN when TF age (odom -> depth frame) exceeds this')
    ap.add_argument('--check-period-s', type=float, default=0.2, help='Fast state check period')
    ap.add_argument('--info-ring', type=int, default=10, help='Recent camera_info stamps kept for nearest comparison')
    ap.add_argument('--pid-file', default='', help='PID file path')
    a = ap.parse_args()

    if a.pid_file:
        with open(a.pid_file, 'w', encoding='utf-8') as f:
            f.write(f'{os.getpid()}\n')

    rclpy.init()
    node = NvbloxHealthNode(a)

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
