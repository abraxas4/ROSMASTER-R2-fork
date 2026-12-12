#!/usr/bin/env python3
"""Read-only /scan monitor (2026-12-09). No publishers. Never stops or restarts anything.

Two modes:
  lidar_watch.py --measure SECONDS --min-hz HZ [--flags FILE]
      Startup check used by start_saved_map_nav.sh. Waits up to --first-timeout s for the first
      /scan message, then counts messages for SECONDS and prints
        LIDAR OK: /scan x.x Hz (...)   -> exit 0   (rate >= --min-hz)
        LIDAR FAIL: /scan x.x Hz (...) -> exit 1   (rate <  --min-hz, or no message at all)
      The measured value, window, message count and threshold are in the line either way. The line is
      also appended to --flags.
  lidar_watch.py --out FILE [--gap 2.0] [--pid-file FILE]
      Runtime watch. If no /scan message arrives for more than --gap seconds it logs
        LIDAR LOST <KST time> (last msg age x.x s)
      and when messages return
        LIDAR BACK <KST time> (gap x.x s)
"""
import argparse
import datetime
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def kst_now():
    return datetime.datetime.now().astimezone().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3] + ' KST'


class Measure(Node):
    def __init__(self):
        super().__init__('lidar_rate_check')
        self.stamps = []
        self.create_subscription(LaserScan, '/scan', lambda m: self.stamps.append(time.monotonic()),
                                 qos_profile_sensor_data)


def run_measure(a):
    rclpy.init()
    node = Measure()
    t0 = time.monotonic()
    first = None
    while time.monotonic() - t0 < a.first_timeout and not node.stamps:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.stamps:
        first = node.stamps[0]
        while time.monotonic() - first < a.measure:
            rclpy.spin_once(node, timeout_sec=0.1)
    n = len(node.stamps)
    if first is None or n < 2:
        hz, win = 0.0, 0.0
        detail = 'messages %d, first message within %.0f s: %s' % (
            n, a.first_timeout, 'yes' if first is not None else 'no')
    else:
        win = node.stamps[-1] - node.stamps[0]
        hz = (n - 1) / win if win > 0 else 0.0
        detail = 'messages %d in %.2f s window (first->last), requested %.1f s' % (n, win, a.measure)
    ok = hz >= a.min_hz
    line = 'LIDAR %s: /scan %.1f Hz (threshold %.1f Hz, %s) %s' % (
        'OK' if ok else 'FAIL', hz, a.min_hz, detail, kst_now())
    print(line, flush=True)
    if a.flags:
        with open(a.flags, 'a', encoding='utf-8') as f:
            f.write(line + '\n')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


class Watch(Node):
    def __init__(self, out, gap):
        super().__init__('lidar_watch')
        self.gap = gap
        self.fh = open(out, 'a', buffering=1, encoding='utf-8')
        self.last = time.monotonic()
        self.lost_at = None
        self.create_subscription(LaserScan, '/scan', self._on, qos_profile_sensor_data)
        self.create_timer(0.5, self._tick)
        self._line('START lidar_watch gap_threshold=%.1f s (read-only, logs only)' % gap)

    def _line(self, text):
        self.fh.write('%s %s\n' % (kst_now(), text))

    def _on(self, _msg):
        now = time.monotonic()
        if self.lost_at is not None:
            self.fh.write('LIDAR BACK %s (gap %.1f s)\n' % (kst_now(), now - self.last))
            self.lost_at = None
        self.last = now

    def _tick(self):
        age = time.monotonic() - self.last
        if self.lost_at is None and age > self.gap:
            self.lost_at = time.monotonic()
            self.fh.write('LIDAR LOST %s (last msg age %.1f s)\n' % (kst_now(), age))


def run_watch(a):
    rclpy.init()
    node = Watch(a.out, a.gap)
    if a.pid_file:
        with open(a.pid_file, 'w') as f:
            f.write(str(os.getpid()))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--measure', type=float, default=0.0)
    ap.add_argument('--min-hz', type=float, default=5.0)
    ap.add_argument('--first-timeout', type=float, default=10.0)
    ap.add_argument('--flags', default='')
    ap.add_argument('--out', default='')
    ap.add_argument('--gap', type=float, default=2.0)
    ap.add_argument('--pid-file', default='')
    a = ap.parse_args()
    if a.measure > 0:
        return run_measure(a)
    if not a.out:
        ap.error('need --measure SECONDS or --out FILE')
    return run_watch(a)


if __name__ == '__main__':
    sys.exit(main())
