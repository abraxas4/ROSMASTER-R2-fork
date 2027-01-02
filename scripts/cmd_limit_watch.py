#!/usr/bin/env python3
"""Read-only log of every place the STD_CMD chain changes or blocks a velocity command.

Rule (docs/R2_방향.html): every limit or rejection must leave a log line. Nav2's
velocity_smoother and twist_mux do not log when they clip or switch, so this node compares
each stage's input with its output and writes one line per change (at most 1 line/s per stage):
  LIMIT smoother   cmd_vel_nav      -> cmd_vel_smoothed   (speed/accel limits)
  LIMIT collision  cmd_vel_smoothed -> cmd_vel_nav_safe   (stop/slowdown zones)
  MUX   source     which input /cmd_vel follows (joystick / recovery / navigation / none)
  LOCK  /r2_halt   slip lock changes
No publishers. Output: --out FILE (and the ROS log).
"""
import argparse
import datetime
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool

TOL = 0.01          # m/s or rad/s difference treated as "changed"
FRESH = 0.3         # s: inputs older than this are not compared
PERIOD = 1.0        # s: at most one line per stage per second (state changes always logged)


def v(m):
    return (m.linear.x, m.angular.z, m.linear.y)


def fmt(t):
    return 'vx %.3f wz %.3f%s' % (t[0], t[1], (' vy %.3f' % t[2]) if abs(t[2]) > 1e-6 else '')


class Watch(Node):
    def __init__(self, out):
        super().__init__('cmd_limit_watch')
        self.fh = open(out, 'a', buffering=1, encoding='utf-8') if out else None
        self.last = {}       # topic -> (mono, (vx, wz, vy))
        self.last_line = {}  # stage -> mono
        self.mux_src = None
        self.lock = None
        for t in ('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel_nav_safe',
                  'cmd_vel_joy', 'cmd_vel_recovery', 'cmd_vel'):
            self.create_subscription(Twist, '/' + t, lambda m, t=t: self._on(t, m), 10)
        self.create_subscription(Bool, '/r2_halt', self._on_lock, 10)
        self.line('START cmd_limit_watch (read-only)')

    def line(self, text, warn=False):
        stamp = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
        if self.fh:
            self.fh.write('%s %s\n' % (stamp, text))
        # rclpy keys a logger context on the call site (file, function, line) and raises
        # ValueError('Logger severity cannot be changed between calls.') if the same line is
        # later used with another severity. info and warn therefore need separate lines.
        if warn:
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)

    def _fresh(self, t, now):
        x = self.last.get(t)
        return x[1] if x and now - x[0] <= FRESH else None

    def _stage(self, name, src, dst, now):
        a, b = self._fresh(src, now), self._fresh(dst, now)
        if a is None or b is None:
            return
        if all(abs(p - q) <= TOL for p, q in zip(a, b)):
            return
        if now - self.last_line.get(name, 0.0) < PERIOD:
            return
        self.last_line[name] = now
        self.line('LIMIT %-9s %s -> %s  (%s -> %s)' % (name, fmt(a), fmt(b), src, dst))

    def _on(self, topic, msg):
        now = time.monotonic()
        self.last[topic] = (now, v(msg))
        if topic == 'cmd_vel_smoothed':
            self._stage('smoother', 'cmd_vel_nav', 'cmd_vel_smoothed', now)
        elif topic == 'cmd_vel_nav_safe':
            self._stage('collision', 'cmd_vel_smoothed', 'cmd_vel_nav_safe', now)
        elif topic == 'cmd_vel':
            out = v(msg)
            src = 'none'
            for name, t in (('joystick', 'cmd_vel_joy'), ('recovery', 'cmd_vel_recovery'),
                            ('navigation', 'cmd_vel_nav_safe')):
                x = self._fresh(t, now)
                if x is not None and all(abs(p - q) <= TOL for p, q in zip(x, out)):
                    src = name
                    break
            if src != self.mux_src:
                self.line('MUX   /cmd_vel follows %s (%s)' % (src, fmt(out)))
                self.mux_src = src

    def _on_lock(self, msg):
        if msg.data != self.lock:
            self.line('LOCK  /r2_halt %s' % msg.data, warn=bool(msg.data))
            self.lock = msg.data


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='')
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = Watch(a.out)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
