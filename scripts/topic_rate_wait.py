#!/usr/bin/env python3
"""Read-only startup check (prepared 2026-12-11, not yet applied). No publishers.

  topic_rate_wait.py --topic /odom --type odom --min-hz 20 --window 3 --timeout 30 [--flags FILE]

Waits until TOPIC has published at >= --min-hz over a --window second span (first->last message),
but no longer than --timeout seconds in total. Subscribes with sensor-data QoS (best effort), so
reliable and best-effort publishers both match.
Every attempt logs one line with the measured value, message count, window and thresholds:
  RATE OK:   /odom 30.1 Hz (threshold 20.0 Hz, messages 91 in 2.99 s window, waited 3.4 s, timeout 30 s) <KST>
  RATE FAIL: /odom 0.0 Hz (...) <KST>      -> exit 1 (caller decides; see start_saved_map_nav.sh)
"""
import argparse
import datetime
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

KST = datetime.timezone(datetime.timedelta(hours=9))
TYPES = {'odom': Odometry, 'scan': LaserScan}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', required=True)
    ap.add_argument('--type', choices=sorted(TYPES), required=True)
    ap.add_argument('--min-hz', type=float, required=True)
    ap.add_argument('--window', type=float, default=3.0)
    ap.add_argument('--timeout', type=float, default=30.0)
    ap.add_argument('--flags', default='')
    a = ap.parse_args()

    rclpy.init()
    node = Node('topic_rate_wait_%d' % (time.monotonic_ns() % 100000))
    stamps = []
    node.create_subscription(TYPES[a.type], a.topic, lambda m: stamps.append(time.monotonic()),
                             qos_profile_sensor_data)
    t0 = time.monotonic()
    ok = False
    hz = 0.0
    win = 0.0
    n = 0
    while True:
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        # keep only messages of the last --window seconds (plus the one just before)
        while len(stamps) >= 2 and now - stamps[1] > a.window:
            stamps.pop(0)
        if len(stamps) >= 2:
            win = stamps[-1] - stamps[0]
            n = len(stamps)
            hz = (n - 1) / win if win > 0 else 0.0
            if win >= a.window * 0.9 and hz >= a.min_hz:
                ok = True
                break
        if now - t0 >= a.timeout:
            break
    waited = time.monotonic() - t0
    line = 'RATE %s: %s %.1f Hz (threshold %.1f Hz, messages %d in %.2f s window, waited %.1f s, timeout %.0f s) %s' % (
        'OK' if ok else 'FAIL', a.topic, hz, a.min_hz, n, win, waited, a.timeout,
        datetime.datetime.now(KST).strftime('%Y-%m-%d %H:%M:%S.%f')[:-3] + ' KST')
    print(line, flush=True)
    if a.flags:
        with open(a.flags, 'a', encoding='utf-8') as f:
            f.write(line + '\n')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
