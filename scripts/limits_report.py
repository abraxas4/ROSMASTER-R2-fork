#!/usr/bin/env python3
"""Write every speed/steer/timeout/range limit of the run to the flags log (start of each run).

Rule (docs/R2_방향.md): limits must be logged. The runtime side is cmd_limit_watch.py; this
file records the configured values once per run, with the file each value came from.
Usage: limits_report.py --nav-params EFFECTIVE.yaml --driver python|ros2_control --std 0|1
"""
import argparse
import os
import re

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', 'code', 'yahboomcar_ros2_ws', 'src')


def get(d, *path, default='-'):
    for p in path:
        if not isinstance(d, dict) or p not in d:
            return default
        d = d[p]
    return d


def load(p):
    try:
        with open(p, encoding='utf-8') as f:
            return yaml.safe_load(f) or {}
    except OSError:
        return {}


def py_param(path, name):
    try:
        txt = open(path, encoding='utf-8').read()
    except OSError:
        return '?'
    m = re.search(r"declare_parameter\('%s',\s*([^)]+)\)" % re.escape(name), txt)
    return m.group(1).strip() if m else '?'


def xacro_param(path, name):
    try:
        txt = open(path, encoding='utf-8').read()
    except OSError:
        return '?'
    m = re.search(r'<param name="%s">([^<]+)</param>' % re.escape(name), txt)
    return m.group(1).strip() if m else '(plugin default)'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--nav-params', required=True)
    ap.add_argument('--driver', default='python')
    ap.add_argument('--std', default='0')
    a = ap.parse_args()
    nav = load(a.nav_params)
    p = lambda *k: get(nav, *k)  # noqa: E731
    rows = []
    add = lambda what, val, src: rows.append((what, str(val), src))  # noqa: E731
    np = os.path.basename(a.nav_params)
    fp = ('controller_server', 'ros__parameters', 'FollowPath')
    plugin = p(*fp, 'plugin')
    add('controller', plugin, np)
    if 'MPPI' in str(plugin):
        add('MPPI vx_max / vx_min / wz_max', '%s / %s / %s' % (p(*fp, 'vx_max'), p(*fp, 'vx_min'), p(*fp, 'wz_max')), np)
        add('MPPI min_turning_r', p(*fp, 'AckermannConstraints', 'min_turning_r'), np)
    else:
        add('RPP desired_linear_vel', p(*fp, 'desired_linear_vel'), np)
        add('RPP allow_reversing', p(*fp, 'allow_reversing'), np)
    vs = ('velocity_smoother', 'ros__parameters')
    add('smoother max_velocity', p(*vs, 'max_velocity') if p(*vs) != '-' else 'Humble default [0.5, 0, 2.5]', np)
    add('smoother min_velocity', p(*vs, 'min_velocity') if p(*vs) != '-' else 'Humble default [-0.5, 0, -2.5]', np)
    add('smoother max_accel / max_decel', '%s / %s' % (p(*vs, 'max_accel'), p(*vs, 'max_decel')) if p(*vs) != '-' else 'Humble default 2.5 / -2.5', np)
    add('AMCL laser range min / max', '%s / %s' % (p('amcl', 'ros__parameters', 'laser_min_range'), p('amcl', 'ros__parameters', 'laser_max_range')), np)
    add('local inflation_radius', p('local_costmap', 'local_costmap', 'ros__parameters', 'inflation_layer', 'inflation_radius'), np)
    add('BT BackUp', 'navigate_to_pose.xml / navigate_through_poses.xml: 0.15 m @ 0.05 m/s, 10 s', 'params/*.xml')
    if a.std == '1':
        cm = load(os.path.join(HERE, 'params', 'r2_collision_monitor.yaml'))
        c = ('collision_monitor', 'ros__parameters')
        for z in ('PolygonStop', 'PolygonSlow', 'FootprintApproach'):
            add('collision %s' % z, 'enabled=%s action=%s points=%s max_points=%s%s' % (
                get(cm, *c, z, 'enabled'), get(cm, *c, z, 'action_type'), get(cm, *c, z, 'points'),
                get(cm, *c, z, 'max_points'),
                (' ratio=%s' % get(cm, *c, z, 'slowdown_ratio')) if z == 'PolygonSlow' else ''),
                'params/r2_collision_monitor.yaml')
        mux = load(os.path.join(HERE, 'params', 'r2_twist_mux.yaml'))
        for name, t in get(mux, 'twist_mux', 'ros__parameters', 'topics', default={}).items():
            add('twist_mux %s' % name, 'topic=%s priority=%s timeout=%s' % (t['topic'], t['priority'], t['timeout']), 'params/r2_twist_mux.yaml')
    joy = os.path.join(SRC, 'yahboomcar_ctrl', 'yahboomcar_ctrl', 'yahboom_joy_R2.py')
    add('joystick xspeed_limit / yspeed_limit', '%s / %s (mapping_speed_guard sets 0.35 / 0.045)' % (
        py_param(joy, 'xspeed_limit'), py_param(joy, 'yspeed_limit')), 'yahboom_joy_R2.py')
    add('joystick r2_steer_max_rad (standard Twist)', py_param(joy, 'r2_steer_max_rad'), 'yahboom_joy_R2.py')
    if a.driver == 'ros2_control':
        xa = os.path.join(SRC, 'yahboomcar_description', 'urdf', 'yahboomcar_R2.ros2_control.xacro')
        for k in ('max_linear', 'max_angular', 'max_steer', 'command_period_ms', 'rx_timeout_ms'):
            add('hardware %s' % k, xacro_param(xa, k), 'yahboomcar_R2.ros2_control.xacro')
        ctl = load(os.path.join(SRC, 'yahboom_r2_bringup', 'config', 'controllers_humble.yaml'))
        add('ackermann reference_timeout', get(ctl, 'ackermann_steering_controller', 'ros__parameters', 'reference_timeout'), 'controllers_humble.yaml')
    else:
        drv = os.path.join(SRC, 'yahboomcar_bringup', 'yahboomcar_bringup', 'Ackman_driver_R2.py')
        add('driver gate_enable (STD_CMD sets false)', py_param(drv, 'gate_enable'), 'Ackman_driver_R2.py')
        add('driver gate near / far', '%s / %s' % (py_param(drv, 'gate_near'), py_param(drv, 'gate_far')), 'Ackman_driver_R2.py')
        add('driver steer clamp vy', '0.045 (_vy_max), slew 0.07/s', 'Ackman_driver_R2.py')
    w = max(len(r[0]) for r in rows)
    print('LIMITS (configured values for this run)')
    for what, val, src in rows:
        print('  %-*s  %s   [%s]' % (w, what, val, src))


if __name__ == '__main__':
    main()
