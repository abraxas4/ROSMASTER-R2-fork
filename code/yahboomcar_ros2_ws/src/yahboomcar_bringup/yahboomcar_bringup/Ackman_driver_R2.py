#!/usr/bin/env python
# encoding: utf-8

#public lib
import sys
import os
import math
import random
import threading
from math import pi
from time import sleep, time
from Rosmaster_Lib import Rosmaster

#ros lib
import rclpy
from rclpy.node import Node
from std_msgs.msg import String,Float32,Int32,Bool
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu,MagneticField, JointState, LaserScan
from rclpy.clock import Clock
from rclpy.qos import qos_profile_sensor_data

#from dynamic_reconfigure.server import Server
car_type_dic={
    'R2':5,
    'X3':1,
    'NONE':-1
}
# ---------------------------------------------------------------------------
# DRV diagnostic log (added 2026-12-02). LOG ONLY: nothing in this block changes
# what is sent to the board. Every helper catches its own errors so a logging
# problem cannot stop the driver. Output file: env R2_DRV_LOG, else
# /home/jetson/r2_exports/nav_logs/driver_cmd_20261202.log  (grep DRV).
# Lines that matter are also copied to the ROS log (launch log).
# ---------------------------------------------------------------------------
import datetime as _drv_dt
import time as _drv_time

_DRV_KST = _drv_dt.timezone(_drv_dt.timedelta(hours=9))
_DRV_PATH = os.environ.get('R2_DRV_LOG', '/home/jetson/r2_exports/nav_logs/driver_cmd_20261202.log')


def _drv_fmt(v):
    if isinstance(v, float):
        return '%.4f' % v
    return str(v)


def _drv_s16(lo, hi):
    v = (int(lo) & 0xff) | ((int(hi) & 0xff) << 8)
    return v - 65536 if v >= 32768 else v


class _DrvLog(object):
    def __init__(self):
        self.fh = None
        self.next_open = 0.0
        self.logger = None
        self.wrapped = False
        self.cb_n = 0
        self.cb_nonzero_n = 0
        self.last_cb_mono = None
        self.prev_sig = None
        self.last_sample = 0.0
        self.in_cb = False
        self.sampled = False
        self.force = False
        self.sig_changed = False
        self.t0 = 0.0
        self.ctx = {}
        self.stages = []
        self.motion_frames = 0
        self.mf_before = 0
        self.last_motion = 'none yet'
        self.scan_n = 0
        self.last_scan = None
        self.last_hb = 0.0
        self.last_idle_hb = 0.0
        self.last_timer_halt = 0.0
        self.last_timer_write = 0.0
        self.pending = ''

    def now(self):
        return _drv_dt.datetime.now(_DRV_KST).strftime('%Y-%m-%d %H:%M:%S.%f')[:-3] + ' KST'

    def line(self, text, ros=False):
        try:
            s = 'DRV %s %s' % (self.now(), text)
            mono = _drv_time.monotonic()
            if self.fh is None and mono >= self.next_open:
                try:
                    self.fh = open(_DRV_PATH, 'a', buffering=1, encoding='utf-8')
                except Exception:
                    self.next_open = mono + 10.0
            if self.fh is not None:
                self.fh.write(s + '\n')
            if ros and self.logger is not None:
                self.logger.info(s)
        except Exception:
            pass

    # ---- /cmd_vel callback entry / exit -------------------------------------
    def begin(self, msg):
        self.in_cb = True
        self.sampled = False
        self.force = False
        self.sig_changed = False
        self.stages = ['entry']
        self.ctx = {}
        try:
            mono = _drv_time.monotonic()
            lx = float(msg.linear.x)
            ly = float(msg.linear.y)
            az = float(msg.angular.z)
            nz = abs(lx) > 1e-6 or abs(ly) > 1e-6 or abs(az) > 1e-6
            self.cb_n += 1
            if nz:
                self.cb_nonzero_n += 1
            sig = (nz, lx > 1e-6, lx < -1e-6, abs(az) > 1e-6, abs(ly) > 1e-6)
            gap = None if self.last_cb_mono is None else mono - self.last_cb_mono
            self.sig_changed = (sig != self.prev_sig)
            self.sampled = self.sig_changed or (mono - self.last_sample >= 1.0) or (gap is not None and gap > 1.0)
            self.prev_sig = sig
            self.last_cb_mono = mono
            self.mf_before = self.motion_frames
            self.t0 = mono
            if self.sampled:
                self.last_sample = mono
                self.line('cb_enter n=%d nonzero_n=%d lx=%.4f ly=%.4f az=%.4f gap_since_prev_cb=%s '
                          'msg_stamp=n/a(Twist has no header) source=unknown(/cmd_vel has several publishers) '
                          'sig_changed=%s' % (self.cb_n, self.cb_nonzero_n, lx, ly, az,
                                              ('%.3fs' % gap) if gap is not None else 'first', self.sig_changed),
                          ros=self.sig_changed)
        except Exception as e:
            self.force = True
            self.line('cb_enter_log_error %r msg_type=%s' % (e, type(msg).__name__))

    def mark(self, stage, force=False, **kv):
        try:
            self.stages.append(stage)
            if force:
                self.force = True
            for k, v in kv.items():
                self.ctx[k] = _drv_fmt(v)
        except Exception:
            pass

    def end(self, exc=None):
        try:
            self.in_cb = False
            if exc is not None:
                self.force = True
            if self.sampled or self.force:
                took = (_drv_time.monotonic() - self.t0) * 1000.0
                parts = ' '.join('%s=%s' % (k, v) for k, v in self.ctx.items())
                self.line('cb_summary n=%d reached=%s took_ms=%.1f exc=%s %s' % (
                    self.cb_n, '>'.join(self.stages), took,
                    ('%r' % (exc,)) if exc is not None else 'none', parts),
                    ros=(self.force or self.sig_changed))
        except Exception:
            pass

    # ---- gate / write helpers (values only) ---------------------------------
    def gate_info(self, node, gate, vx):
        try:
            fh = node._front_hits
            rh = node._rear_hits
            age = None if self.last_scan is None else _drv_time.monotonic() - self.last_scan
            self.mark('gate',
                      joy_active=node._joy_active,
                      gate_in_joy_mode_param=node.get_parameter('gate_in_joy_mode').value,
                      gate=gate, gate_vx=vx, front_hits=fh, rear_hits=rh,
                      front_block_cond=(gate and vx > 0.02 and fh >= 4),
                      rear_block_cond=(gate and vx < -0.02 and rh >= 4),
                      gate_near=node.get_parameter('gate_near').value,
                      gate_far=node.get_parameter('gate_far').value,
                      scans_seen=self.scan_n,
                      last_scan_age_s=('%.2f' % age) if age is not None else 'never')
        except Exception as e:
            self.mark('gate', force=True, gate_info_error=repr(e))

    def pre_motion(self, vx, vy):
        try:
            self.mark('write_call', cmd_vx=vx, cmd_vy=vy, cmd_vz=0.0,
                      vx_int_mm=int(vx * 1000), vy_int=int(vy * 1000), vz_int_mm=0)
        except Exception as e:
            self.mark('write_call', force=True, pre_motion_error=repr(e), cmd_vx=vx, cmd_vy=vy)

    def after_write(self, car):
        try:
            sent = self.motion_frames - self.mf_before
            ser = getattr(car, 'ser', None)
            try:
                info = 'ser_open=%s out_waiting=%s' % (ser.is_open, ser.out_waiting)
            except Exception as e:
                info = 'ser_info_error=%r' % (e,)
            if not self.wrapped:
                self.mark('write_return', serial_wrap='not_installed_so_frames_not_counted', serial=info)
            elif sent == 0:
                self.mark('write_return', force=True, motion_frames_this_call=0, serial=info,
                          WARNING='set_car_motion returned but no motion frame went through ser.write '
                                  '(library catches its own exceptions and only prints ---set_car_motion error!---)')
            else:
                self.mark('write_return', motion_frames_this_call=sent, serial=info)
        except Exception:
            pass

    # ---- serial write wrapper (pass-through; re-raises everything) -----------
    def wrap_serial(self, ser):
        orig = ser.write
        drv = self

        def _drv_write(*a, **k):
            t0 = _drv_time.monotonic()
            drv.pre_write(a)
            try:
                r = orig(*a, **k)
            except BaseException as e:
                drv.post_write(a, None, e, t0)
                raise
            drv.post_write(a, r, None, t0)
            return r

        ser.write = _drv_write
        self.wrapped = True

    def _frame(self, a):
        seq = list(a[0]) if a else []
        func = seq[3] if len(seq) > 3 else None
        return seq, func

    def pre_write(self, a):
        try:
            seq, func = self._frame(a)
            if func == 0x12 and len(seq) >= 11:
                dec = 'vx_mm=%d vy_units=%d vz_mm=%d' % (_drv_s16(seq[5], seq[6]), _drv_s16(seq[7], seq[8]),
                                                          _drv_s16(seq[9], seq[10]))
                self.pending = 'frame=[%s] decoded(%s) len=%d' % (' '.join('%02x' % (int(b) & 0xff) for b in seq), dec, len(seq))
                if self.in_cb and (self.sampled or self.force):
                    self.line('ser_write_pre %s (about to call ser.write)' % self.pending)
        except Exception:
            pass

    def post_write(self, a, ret, exc, t0):
        try:
            seq, func = self._frame(a)
            took = (_drv_time.monotonic() - t0) * 1000.0
            if func == 0x12 and len(seq) >= 11:
                self.motion_frames += 1
                res = 'returned=%s exc=%s took_ms=%.2f' % (ret, ('%r' % (exc,)) if exc is not None else 'none', took)
                self.last_motion = '%s %s' % (self.now(), self.pending if hasattr(self, 'pending') else '')
                if self.in_cb:
                    self.mark('ser_write', force=(exc is not None), ser_write_result=res)
                    if exc is not None:
                        self.line('ser_write_FAILED %s %s' % (self.pending, res), ros=True)
                else:
                    mono = _drv_time.monotonic()
                    if exc is not None or mono - self.last_timer_write >= 1.0:
                        self.last_timer_write = mono
                        self.line('ser_write_timer_path %s %s (written from pub_data timer, not from /cmd_vel callback)'
                                  % (self.pending, res), ros=True)
            elif exc is not None:
                self.line('ser_write_other_FAILED func=%s len=%d exc=%r' % (func, len(seq), exc), ros=True)
        except Exception:
            pass

    # ---- other sites ----------------------------------------------------------
    def note_scan(self):
        try:
            self.scan_n += 1
            self.last_scan = _drv_time.monotonic()
        except Exception:
            pass

    def timer_halt(self):
        try:
            mono = _drv_time.monotonic()
            if mono - self.last_timer_halt >= 1.0:
                self.last_timer_halt = mono
                self.line('timer_halt /tmp/r2_halt exists: pub_data timer sends zero motion (set_car_motion(0,0,0))', ros=True)
        except Exception:
            pass

    def status_ok(self, text):
        try:
            st = os.stat('/tmp/r2_status.txt')
            self.mark('status_write', status_write='ok', status_text=repr(text), status_size_after=st.st_size,
                      status_mtime=_drv_dt.datetime.fromtimestamp(st.st_mtime, _DRV_KST).strftime('%H:%M:%S.%f')[:-3])
            if st.st_size == 0:
                self.mark('status_write', force=True, status_note='write returned ok but file size is 0 right after')
        except Exception as e:
            self.mark('status_write', force=True, status_stat_error=repr(e))

    def status_fail(self, text, exc):
        self.mark('status_write', force=True, status_write='FAILED', status_text=repr(text), status_exc=repr(exc))

    def heartbeat(self, car, vx, vy, ang, volts):
        try:
            mono = _drv_time.monotonic()
            active = ((self.last_cb_mono is not None and mono - self.last_cb_mono < 15.0)
                      or abs(vx) > 1e-6 or abs(vy) > 1e-6 or abs(ang) > 1e-6)
            if active:
                if mono - self.last_hb < 1.0:
                    return
                self.last_hb = mono
            else:
                if mono - self.last_idle_hb < 30.0:
                    return
                self.last_idle_hb = mono
            ser = getattr(car, 'ser', None)
            try:
                sinfo = 'ser_open=%s' % ser.is_open
            except Exception as e:
                sinfo = 'ser_info_error=%r' % (e,)
            age = None if self.last_cb_mono is None else mono - self.last_cb_mono
            sage = None if self.last_scan is None else mono - self.last_scan
            self.line('vel_raw_hb board_vx=%.4f board_vy=%.4f board_wz=%.4f battery_v=%.1f '
                      '(battery comes from the same board speed-report frame as vx/vy/wz; nonzero means that frame type is being parsed) '
                      'cb_total=%d cb_nonzero=%d last_cb_age=%s motion_frames_written=%d last_motion_write=[%s] '
                      'scans_seen=%d last_scan_age=%s halt_file=%s %s' % (
                          vx, vy, ang, volts, self.cb_n, self.cb_nonzero_n,
                          ('%.1fs' % age) if age is not None else 'never_received',
                          self.motion_frames, self.last_motion, self.scan_n,
                          ('%.2fs' % sage) if sage is not None else 'never',
                          os.path.exists('/tmp/r2_halt'), sinfo))
        except Exception:
            pass


_DRV = _DrvLog()

class yahboomcar_driver(Node):
	def __init__(self, name):
		super().__init__(name)
		global car_type_dic
		self.RA2DE = 180 / pi
		self.car = Rosmaster()
		self.car.set_car_type(5)
		#get parameter
		self.declare_parameter('car_type', 'R2')
		self.car_type = self.get_parameter('car_type').get_parameter_value().string_value
		print (self.car_type)
		self.declare_parameter('imu_link', 'imu_link')
		self.imu_link = self.get_parameter('imu_link').get_parameter_value().string_value
		print (self.imu_link)
		self.declare_parameter('Prefix', "")
		self.Prefix = self.get_parameter('Prefix').get_parameter_value().string_value
		print (self.Prefix)
		self.declare_parameter('xlinear_limit', 1.0)
		self.xlinear_limit = self.get_parameter('xlinear_limit').get_parameter_value().double_value
		print (self.xlinear_limit)
		self.declare_parameter('ylinear_limit', 1.0)
		self.ylinear_limit = self.get_parameter('ylinear_limit').get_parameter_value().double_value
		print (self.ylinear_limit)
		self.declare_parameter('angular_limit', 1.0)
		self.angular_limit = self.get_parameter('angular_limit').get_parameter_value().double_value
		print (self.angular_limit)
		self.declare_parameter('nav_use_rotvel', False)
		self.nav_use_rotvel = self.get_parameter('nav_use_rotvel').get_parameter_value().bool_value
		print (self.nav_use_rotvel)

		#create subcriber
		self.sub_cmd_vel = self.create_subscription(Twist,"cmd_vel",self.cmd_vel_callback,1)
		self.sub_scan = self.create_subscription(LaserScan,"scan",self._on_scan, qos_profile_sensor_data)
		# 2026-11-30 operator: in joystick mode the operator decides; do not block forward/reverse.
		# Gate only applies when JoyState is False (autonomy). Distances are lidar ranges.
		self.declare_parameter('gate_near', 0.22)   # below this: floor/mat noise, ignored
		self.declare_parameter('gate_far', 0.30)    # was 0.42 (~0.27 m bumper gap) -> ~0.15 m
		self.declare_parameter('gate_in_joy_mode', False)
		# 2026-12-08: gate_enable false when STD_CMD=1 (patrol_managed.launch.py). Nav2 commands are then
		# checked by nav2_collision_monitor (scripts/params/r2_collision_monitor.yaml) before twist_mux.
		self.declare_parameter('gate_enable', True)
		self.get_logger().info('scan gate %s (gate_enable=%s, near %.2f far %.2f m, in joy mode %s)' % (
			'ON' if self.get_parameter('gate_enable').value else 'OFF: collision_monitor owns obstacle stops',
			self.get_parameter('gate_enable').value, self.get_parameter('gate_near').value,
			self.get_parameter('gate_far').value, self.get_parameter('gate_in_joy_mode').value))
		self._joy_active = False
		self.sub_joystate = self.create_subscription(Bool, "JoyState", self._on_joystate, 10)
		self.sub_RGBLight = self.create_subscription(Int32,"RGBLight",self.RGBLightcallback,100)
		self.sub_BUzzer = self.create_subscription(Bool,"Buzzer",self.Buzzercallback,100)

		#create publisher
		self.EdiPublisher = self.create_publisher(Float32,"edition",100)
		self.volPublisher = self.create_publisher(Float32,"voltage",100)
		self.staPublisher = self.create_publisher(JointState,"joint_states",100)
		self.velPublisher = self.create_publisher(Twist,"vel_raw",50)
		self.imuPublisher = self.create_publisher(Imu,"imu/data_raw",100)
		self.magPublisher = self.create_publisher(MagneticField,"imu/mag",100)

		#create timer
		self.timer = self.create_timer(0.1, self.pub_data)

		#create and init variable
		self.edition = Float32()
		self.edition.data = 1.0
		self.car.create_receive_threading()
		self._last_vy = 0.0
		self._last_vy_t = time()
		self._wheelbase = 0.25
		self._vy_max = 0.045
		self._vy_slew = 0.07
		self._front_hits = 0
		self._rear_hits = 0
		self._halt_beeped = False
		self._drv_install()  # DRV log only

	def _drv_install(self):
		# DRV log only: remember the ROS logger and wrap ser.write so each frame is logged.
		# The wrapper calls the real write with the same arguments and re-raises its errors.
		try:
			_DRV.logger = self.get_logger()
			ser = getattr(self.car, "ser", None)
			try:
				_DRV.wrap_serial(ser)
			except Exception as e:
				_DRV.line("serial_wrap_FAILED %r (frames will not be counted)" % (e,), ros=True)
			_DRV.line("drv_install pid=%d file=%s ser_port=%s ser_open=%s serial_wrap=%s cmd_vel_sub_topic=%s log=%s" % (
				os.getpid(), __file__, getattr(ser, "port", None), getattr(ser, "is_open", None), _DRV.wrapped,
				self.sub_cmd_vel.topic_name, _DRV_PATH), ros=True)
		except Exception:
			pass

	def _on_joystate(self, msg):
		self._joy_active = bool(msg.data)
		self.get_logger().info('JoyState %s: obstacle gate %s' % (
			self._joy_active, 'off (joystick)' if self._joy_active else 'on'))

	def _write_reason(self, text):
		try:
			with open('/tmp/r2_status.txt', 'w', encoding='utf-8') as fh:
				fh.write((text or '') + '\n')
			_DRV.status_ok(text)
		except Exception as _e:
			_DRV.status_fail(text, _e)

	def _on_scan(self, msg):
		# Floor/mat noise is often <0.22m. Need several hits to count as a real obstacle.
		near = float(self.get_parameter('gate_near').value)
		far = float(self.get_parameter('gate_far').value)
		front_half = math.radians(28.0)
		rear_half = math.radians(40.0)
		front = 0
		rear = 0
		a = float(msg.angle_min)
		for r in msg.ranges:
			aa = a
			a += float(msg.angle_increment)
			if r != r or r <= 0.0:
				continue
			if not (near < r < far):
				continue
			aa = (aa + math.pi) % (2 * math.pi) - math.pi
			if abs(aa) <= front_half:
				front += 1
			if abs(abs(aa) - math.pi) <= rear_half:
				rear += 1
		self._front_hits = front
		self._rear_hits = rear
		_DRV.note_scan()

	#callback function
	def cmd_vel_callback(self, msg):
		# DRV log wrapper: runs the original handler unchanged and re-raises any exception.
		_DRV.begin(msg)
		try:
			self._cmd_vel_impl(msg)
		except BaseException as _e:
			_DRV.end(_e)
			raise
		_DRV.end(None)

	def _cmd_vel_impl(self,msg):
        # R2: set_car_motion vy is steer in hardware units [-0.045, 0.045].
        # Joystick already sends that on linear.y. Nav2 TEB sends yaw-rate on angular.z.
		if not isinstance(msg, Twist):
			_DRV.mark('type_check', force=True, msg_type=type(msg).__name__, note='returned early: not a Twist')
			return
		vx = msg.linear.x * 1.0
		vy = msg.linear.y * 1.0
		_DRV.mark('in', vx_in=vx, vy_in=vy, az_in=msg.angular.z, steer_cond=(abs(vy) < 0.001 and abs(msg.angular.z) > 0.02), vx_small=(abs(vx) < 0.04))
		if abs(vy) < 0.001 and abs(msg.angular.z) > 0.02:
			if abs(vx) < 0.04:
				vy = 0.0
			else:
				delta = math.atan(self._wheelbase * msg.angular.z / vx)
				vy = delta * 180.0 / math.pi / 1000.0
		_DRV.mark('steer', vy_after_steer=vy, wheelbase=self._wheelbase)
		if vy > self._vy_max:
			vy = self._vy_max
		elif vy < -self._vy_max:
			vy = -self._vy_max
		_DRV.mark('clamp', vy_after_clamp=vy, vy_max=self._vy_max, last_vy=self._last_vy)
		now = time()
		dt = max(0.001, now - self._last_vy_t)
		step = self._vy_slew * dt
		if vy > self._last_vy + step:
			vy = self._last_vy + step
		elif vy < self._last_vy - step:
			vy = self._last_vy - step
		self._last_vy = vy
		self._last_vy_t = now
		_DRV.mark('slew', slew_dt=dt, slew_step=step, vy_after_slew=vy)
		if os.path.exists('/tmp/r2_halt'):
			_DRV.mark('halt', force=True, halt_file_exists=True, halt_beeped=self._halt_beeped, cmd_vx_not_sent=vx, note='zero motion is sent and handler returns before gate and before the commanded write')
			self.car.set_car_motion(0.0, 0.0, 0.0)
			if not self._halt_beeped:
				self.car.set_beep(150)  # one short beep (was 1 = continuous)
				self._halt_beeped = True
			return
		_DRV.mark('halt_check', halt_file_exists=False)
		reason = ''
		gate = bool(self.get_parameter('gate_enable').value) and (
			(not self._joy_active) or bool(self.get_parameter('gate_in_joy_mode').value))
		_DRV.gate_info(self, gate, vx)
		if gate and vx > 0.02 and self._front_hits >= 4:
			_DRV.mark('front_block', force=True, vx_before=vx, front_hits=self._front_hits)
			vx = 0.0
			reason = '앞이 가까워 전진하지 않습니다.'
		if gate and vx < -0.02 and self._rear_hits >= 4:
			_DRV.mark('rear_block', force=True, vx_before=vx, rear_hits=self._rear_hits)
			vx = 0.0
			reason = '뒤가 가까워 후진하지 않습니다.'
		_DRV.mark('gate_done', vx_after_gate=vx, reason=(reason or 'none'))
		self._write_reason(reason)
		_DRV.pre_motion(vx, vy)
		self.car.set_car_motion(vx, vy, 0.0)
		_DRV.after_write(self.car)
	def RGBLightcallback(self,msg):
        # 流水灯控制，服务端回调函数 RGBLight control
		if not isinstance(msg, Int32): return
		# print ("RGBLight: ", msg.data)
		for i in range(3): self.car.set_colorful_effect(msg.data, 6, parm=1)
	def Buzzercallback(self,msg):
		if not isinstance(msg, Bool): return
		if msg.data:
			for i in range(3): self.car.set_beep(1)
		else:
			for i in range(3): self.car.set_beep(0)

	#pub data
	def pub_data(self):
		if os.path.exists('/tmp/r2_halt'):
			_DRV.timer_halt()
			self.car.set_car_motion(0.0, 0.0, 0.0)
			if not self._halt_beeped:
				self.car.set_beep(150)  # one short beep (was 1 = continuous)
				self._halt_beeped = True
		time_stamp = Clock().now()
		imu = Imu()
		twist = Twist()
		battery = Float32()
		edition = Float32()
		mag = MagneticField()
		state = JointState()
		state.header.stamp = time_stamp.to_msg()
		state.header.frame_id = "joint_states"
		if len(self.Prefix)==0:
			state.name = ["back_right_joint", "back_left_joint","front_left_steer_joint","front_left_wheel_joint",
							"front_right_steer_joint", "front_right_wheel_joint"]
		else:
			state.name = [self.Prefix+"back_right_joint",self.Prefix+ "back_left_joint",self.Prefix+"front_left_steer_joint",self.Prefix+"front_left_wheel_joint",
							self.Prefix+"front_right_steer_joint", self.Prefix+"front_right_wheel_joint"]
		
		#print ("mag: ",self.car.get_magnetometer_data())		
		edition.data = self.car.get_version()*1.0
		battery.data = self.car.get_battery_voltage()*1.0
		ax, ay, az = self.car.get_accelerometer_data()
		# self.get_logger().info("ax = {}, ay = {}, az = {} ".format(ax,ay,az))
		gx, gy, gz = self.car.get_gyroscope_data()
		# self.get_logger().info("gx = {}, gy = {}, gz = {} ".format(gx,gy,gz))
		mx, my, mz = self.car.get_magnetometer_data()
		# self.get_logger().info("mx = {}, my = {}, mz = {} ".format(mx,my,mz))
		mx = mx * 1.0
		my = my * 1.0
		mz = mz * 1.0
		vx, vy, angular = self.car.get_motion_data()
		_DRV.heartbeat(self.car, vx, vy, angular, battery.data)
		# self.get_logger().info("get_motion_data: vx = {}, vy = {}, angular = {},".format(vx, vy, angular))
		
		# 发布陀螺仪的数据
		# Publish gyroscope data
		imu.header.stamp = time_stamp.to_msg()
		imu.header.frame_id = self.imu_link
		imu.linear_acceleration.x = ax*1.0
		imu.linear_acceleration.y = ay*1.0
		imu.linear_acceleration.z = az*1.0
		imu.angular_velocity.x = gx*1.0
		imu.angular_velocity.y = gy*1.0
		# Board gz is opposite ROS (+z CCW). Left steer must be +wz.
		# Hold yaw while stopped so Madgwick/EKF do not spin in place.
		gz_out = -gz*1.0
		if abs(vx) < 0.03:
			gz_out = 0.0
		imu.angular_velocity.z = gz_out

		mag.header.stamp = time_stamp.to_msg()
		mag.header.frame_id = self.imu_link
		mag.magnetic_field.x = mx*1.0
		mag.magnetic_field.y = my*1.0
		mag.magnetic_field.z = mz*1.0
		
		# 将小车当前的线速度和角速度发布出去
		# Publish the current linear vel and angular vel of the car
		twist.linear.x = vx*1.0    #velocity in axis 
		twist.linear.y = vy*1000*1.0   #steer angle
		#twist.linear.y = vy   #steer angle
		#twist.angular.z = angular
		twist.angular.z = angular*1.0    #this is invalued
		self.velPublisher.publish(twist)
		# print("ax: %.5f, ay: %.5f, az: %.5f" % (ax, ay, az))
		# print("gx: %.5f, gy: %.5f, gz: %.5f" % (gx, gy, gz))
		# print("mx: %.5f, my: %.5f, mz: %.5f" % (mx, my, mz))
		# rospy.loginfo("battery: {}".format(battery))
		# rospy.loginfo("vx: {}, vy: {}, angular: {}".format(twist.linear.x, twist.linear.y, twist.angular.z))
		self.imuPublisher.publish(imu)
		self.magPublisher.publish(mag)
		self.volPublisher.publish(battery)
		self.EdiPublisher.publish(edition)
		
		#turn to radis
		steer_radis = vy*1000.0*3.1416/180.0
		state.position = [0.0, 0.0, steer_radis, 0.0, steer_radis, 0.0]
		if not vx == angular == 0:
			i = random.uniform(-3.14, 3.14)
			state.position = [i, i, steer_radis, i, steer_radis, i]
		self.staPublisher.publish(state)
			
def main():
	rclpy.init() 
	driver = yahboomcar_driver('driver_node')
	rclpy.spin(driver)

'''if __name__ == '__main__':
	main()'''

		
		
