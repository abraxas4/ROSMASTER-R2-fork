#!/usr/bin/env python3
"""Halt if wheels slip about one revolution versus lidar pose.

Compares commanded / MCU wheel travel to TF pose (map, else odom).
R2 wheel diameter is ~65 mm, so one revolution is ~0.20 m.

Halt output (2026-12-08):
  R2_CMD_CHAIN unset (legacy): writes /tmp/r2_halt and publishes zero Twist on /cmd_vel.
  R2_CMD_CHAIN=std           : writes /tmp/r2_halt (the Python driver still honours it) and holds
                               the twist_mux lock /r2_halt (std_msgs/Bool) True instead of
                               publishing on /cmd_vel, so twist_mux stays the only /cmd_vel
                               publisher. rm /tmp/r2_halt (or stop_robot_stack.sh) releases it.
Board speed: /vel_raw (Python driver) or /ackermann_steering_controller/odometry (ros2_control).
"""

from __future__ import annotations

import math
import os
import time
from collections import deque
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener

HALT = Path('/tmp/r2_halt')
STATUS = Path('/tmp/r2_status.txt')
# 65 mm 바퀴 둘레.
WHEEL_REV_M = math.pi * 0.065
# 2026-12-11 operator approved: 1 rev falsely halted a normal run on a slippery floor.
# Halt when wheel travel exceeds lidar pose travel by 2 revolutions (0.408 m) in WINDOW_S.
SLIP_HALT_REVS = 2.0
SLIP_HALT_M = SLIP_HALT_REVS * WHEEL_REV_M
WINDOW_S = 2.0
CMD_MIN = 0.04
# 2026-12-11 (user approved 13:01): CPU. Timer 20 Hz -> 10 Hz; when the map lookup fails,
# retry map only once per MAP_RETRY_S (odom is used meanwhile). Halt logic/thresholds unchanged.
# Window math at 10 Hz: nominal dt = 0.1 s (< MAX_DT 0.2 s, so no clamping unless a tick is
# late by 2x), ~WINDOW_S/TICK_S = 20 samples per window (was ~40); wheel_m = sum(|vx| * dt),
# pose_m = sum of pose increments, both are plain sums over the window, so the thresholds
# (SLIP_HALT_M, 0.5 * SLIP_HALT_M warn) keep their meaning.
TICK_S = 0.1
MAP_RETRY_S = 1.0
MAX_DT = 0.20


class SlipStop(Node):
    def __init__(self) -> None:
        super().__init__('slip_stop')
        self.cmd_vx = 0.0
        self.board_vx = 0.0
        self.last_pose = None
        self.last_frame = ''
        self.last_t = time.monotonic()
        self.samples: deque[tuple[float, float, float]] = deque()
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_subscription(Twist, '/vel_raw', self._on_board, 10)
        # ros2_control: MCU-reported speed integrated by ackermann_steering_controller
        self.create_subscription(
            Odometry, '/ackermann_steering_controller/odometry', self._on_ctrl_odom, 10)
        # 2026-11-30 operator: in joystick mode the operator decides. Back-and-forth U-turns
        # (+-0.35 m/s) counted commanded speed as wheel travel and halted the robot.
        self.joy_active = False
        self.create_subscription(Bool, '/JoyState', self._on_joy, 10)
        self.std = os.environ.get('R2_CMD_CHAIN', '') == 'std'
        self.pub = None if self.std else self.create_publisher(Twist, '/cmd_vel', 10)
        self.lock_pub = self.create_publisher(Bool, '/r2_halt', 10) if self.std else None
        self.locked = None
        self.last_lock_pub = 0.0
        self.get_logger().info(
            'halt output: %s' % ('/tmp/r2_halt + twist_mux lock /r2_halt (STD_CMD)' if self.std
                                 else '/tmp/r2_halt + zero /cmd_vel (legacy)'))
        self.map_retry_at = 0.0
        self.map_err = ''
        self.src_logged = ''
        self.get_logger().info(
            'rates: tick %.1f Hz (period %.3f s), map lookup retry after a failure every %.1f s, '
            'MAX_DT %.2f s, WINDOW_S %.1f s (~%d samples/window), SLIP_HALT_REVS %.1f (%.3f m)'
            % (1.0 / TICK_S, TICK_S, MAP_RETRY_S, MAX_DT, WINDOW_S, int(WINDOW_S / TICK_S),
               SLIP_HALT_REVS, SLIP_HALT_M))
        self.create_timer(TICK_S, self._tick)

    def _stop_output(self, halted: bool) -> None:
        """Legacy: zero /cmd_vel while halted. STD: keep the twist_mux lock state published."""
        if not self.std:
            if halted:
                self.pub.publish(Twist())
            return
        now = time.monotonic()
        if halted != self.locked or now - self.last_lock_pub >= 0.5:
            if halted != self.locked:
                self.get_logger().warn('twist_mux lock /r2_halt -> %s' % halted)
            self.lock_pub.publish(Bool(data=halted))
            self.locked = halted
            self.last_lock_pub = now

    def _on_joy(self, msg: Bool) -> None:
        self.joy_active = bool(msg.data)
        self.samples.clear()

    def _on_cmd(self, msg: Twist) -> None:
        self.cmd_vx = float(msg.linear.x)

    def _on_board(self, msg: Twist) -> None:
        self.board_vx = float(msg.linear.x)

    def _on_ctrl_odom(self, msg: Odometry) -> None:
        self.board_vx = float(msg.twist.twist.linear.x)

    def _lookup_pose(self) -> tuple[str, float, float] | None:
        now = time.monotonic()
        for parent in ('map', 'odom'):
            if parent == 'map' and now < self.map_retry_at:
                continue
            try:
                tf = self.buf.lookup_transform(parent, 'base_footprint', rclpy.time.Time())
            except TransformException as e:
                if parent == 'map':
                    self.map_retry_at = now + MAP_RETRY_S
                    self.map_err = str(e)[:100]
                continue
            t = tf.transform.translation
            if parent != self.src_logged:
                self.get_logger().info(
                    'pose source %s -> %s (map_err=%r, map retry every %.1f s)'
                    % (self.src_logged or 'none', parent, self.map_err if parent == 'odom' else '',
                       MAP_RETRY_S))
                self.src_logged = parent
            return parent, float(t.x), float(t.y)
        return None

    def _halt(self) -> None:
        try:
            HALT.write_text('slip\n', encoding='utf-8')
            STATUS.write_text('바퀴가 헛돌아 중지합니다.\n', encoding='utf-8')
        except OSError:
            pass
        self.get_logger().error('바퀴 슬립 1회전 — 정지')
        self._stop_output(True)

    def _tick(self) -> None:
        if HALT.exists():
            self._stop_output(True)
            return
        if self.std:
            self._stop_output(False)
        now = time.monotonic()
        dt = max(1e-3, min(MAX_DT, now - self.last_t))
        self.last_t = now
        pose = self._lookup_pose()
        if pose is None:
            return
        frame, x, y = pose
        if self.last_pose is None or frame != self.last_frame:
            self.last_pose = (x, y)
            self.last_frame = frame
            self.samples.clear()
            return
        pose_inc = math.hypot(x - self.last_pose[0], y - self.last_pose[1])
        self.last_pose = (x, y)
        # 2026-11-30: encoder (MCU /vel_raw) travel only. Commanded speed is not wheel
        # travel: during start-up acceleration it halted the robot before it moved.
        wheel_vx = abs(self.board_vx)
        if self.joy_active or wheel_vx < CMD_MIN:
            self.samples.clear()
            return
        self.samples.append((now, wheel_vx * dt, pose_inc))
        cutoff = now - WINDOW_S
        while self.samples and self.samples[0][0] < cutoff:
            self.samples.popleft()
        wheel_m = sum(s[1] for s in self.samples)
        pose_m = sum(s[2] for s in self.samples)
        if wheel_m - pose_m >= SLIP_HALT_M:
            self.get_logger().error(
                'SLIP HALT wheel_m=%.3f pose_m=%.3f diff=%.3f >= limit=%.3f (%.1f rev) '
                'window=%.1fs samples=%d board_vx=%.3f frame=%s'
                % (wheel_m, pose_m, wheel_m - pose_m, SLIP_HALT_M, SLIP_HALT_REVS,
                   WINDOW_S, len(self.samples), self.board_vx, frame))
            self._halt()
        elif wheel_m - pose_m >= 0.5 * SLIP_HALT_M and now - getattr(self, '_last_near_log', 0.0) >= 1.0:
            self._last_near_log = now
            self.get_logger().warn(
                'SLIP near wheel_m=%.3f pose_m=%.3f diff=%.3f limit=%.3f board_vx=%.3f frame=%s'
                % (wheel_m, pose_m, wheel_m - pose_m, SLIP_HALT_M, self.board_vx, frame))


def main() -> int:
    rclpy.init()
    node = SlipStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
