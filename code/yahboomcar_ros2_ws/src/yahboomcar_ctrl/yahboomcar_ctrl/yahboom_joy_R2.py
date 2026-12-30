#!/usr/bin/env python
# encoding: utf-8

#public lib
import os
import math
import time
import getpass
import threading
from time import sleep

#ros lib
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from actionlib_msgs.msg import GoalID
from std_msgs.msg import Int32, Bool

class JoyTeleop(Node):
	def __init__(self,name):
		super().__init__(name)
		self.Joy_active = False
		# 2026-12-13: deadman-hold (teleop_twist_joy style) replaces the Joy_active toggle latch.
		# buttons[9] (R2) used to toggle Joy_active ON, and joy_node repeats the last /joy at 30 Hz
		# even with the controller off, so /cmd_vel_joy kept sending 0 at ~22 Hz and twist_mux
		# (joystick priority 100) blocked navigation. Now /cmd_vel_joy is published only while the
		# deadman button is HELD; released (or controller off, buttons read 0) -> silent.
		self.declare_parameter('r2_deadman_button', 6)   # buttons[6] = BTN_TL = L1 (js0 btnmap)
		self.deadman_button = self.get_parameter('r2_deadman_button').get_parameter_value().integer_value
		self.deadman_held = False
		self.last_pub = None   # last Twist published on the cmd topic (None = never)
		self.get_logger().info('deadman-hold mode: /cmd_vel_joy published only while buttons[%d] (L1) is held' % self.deadman_button)
		self.Buzzer_active = False
		self.RGBLight_index = 0
		self.cancel_time = time.time()
		self.user_name = getpass.getuser()
		self.linear_Gear = 1
		self.angular_Gear = 1
		
		# 2026-12-08 (STD_CMD / DRIVER=ros2_control). Defaults keep the old behaviour.
		#   r2_cmd_vel_topic : output topic. STD_CMD sets /cmd_vel_joy (twist_mux input).
		#   r2_standard_twist: False = Yahboom form (linear.y = steer, understood only by
		#                      Ackman_driver_R2.py). True = standard Twist for ros2_control:
		#                      angular.z = vx * tan(steer) / wheelbase (no steering at vx = 0).
		self.declare_parameter('r2_cmd_vel_topic', 'cmd_vel')
		self.declare_parameter('r2_standard_twist', False)
		self.declare_parameter('r2_steer_max_rad', 0.6)   # yahboom_r2_hardware max_steer
		self.declare_parameter('r2_wheelbase', 0.235)     # R2 wheelbase [m]
		cmd_topic = self.get_parameter('r2_cmd_vel_topic').get_parameter_value().string_value or 'cmd_vel'
		self.standard_twist = self.get_parameter('r2_standard_twist').get_parameter_value().bool_value
		self.steer_max = self.get_parameter('r2_steer_max_rad').get_parameter_value().double_value
		self.wheelbase = self.get_parameter('r2_wheelbase').get_parameter_value().double_value
		self.get_logger().info('cmd topic %s, twist form %s' % (
			cmd_topic, 'standard (angular.z)' if self.standard_twist else 'Yahboom (linear.y steer)'))

		#create pub
		self.pub_goal = self.create_publisher(GoalID,"move_base/cancel",10)
		self.pub_cmdVel = self.create_publisher(Twist, cmd_topic, 10)
		self.pub_Buzzer = self.create_publisher(Bool,"Buzzer",  1)
		self.pub_JoyState = self.create_publisher(Bool,"JoyState",  10)
		self.pub_RGBLight = self.create_publisher(Int32,"RGBLight" , 10)
		
		#create sub
		self.sub_Joy = self.create_subscription(Joy,'joy', self.buttonCallback, 10)
		
		#declare parameter and get the value
		# R2 set_car_motion vy is about [-0.045, 0.045]. 1.0 made any stick past
		# the deadzone become full lock-to-lock steer.
		self.declare_parameter('xspeed_limit', 0.35)
		self.declare_parameter('yspeed_limit', 0.045)
		self.declare_parameter('angular_speed_limit', 5.0)
		self.xspeed_limit = self.get_parameter('xspeed_limit').get_parameter_value().double_value
		self.yspeed_limit = self.get_parameter('yspeed_limit').get_parameter_value().double_value
		self.angular_speed_limit = self.get_parameter('angular_speed_limit').get_parameter_value().double_value
		
		
	def buttonCallback(self,joy_data):
		if not isinstance(joy_data, Joy): return
		self.xspeed_limit = self.get_parameter('xspeed_limit').get_parameter_value().double_value
		self.yspeed_limit = self.get_parameter('yspeed_limit').get_parameter_value().double_value
		self.angular_speed_limit = self.get_parameter('angular_speed_limit').get_parameter_value().double_value
		if self.user_name == "jetson": self.user_jetson(joy_data)
		else: self.user_pc(joy_data)
		
	def user_jetson(self, joy_data):
		#cancel nav
		# 2026-12-13: buttons[9] (R2) no longer toggles Joy mode; deadman-hold on buttons[6] (L1).
		b9 = joy_data.buttons[9] == 1
		if b9 and not getattr(self, '_b9_prev', False):
			self.get_logger().info('buttons[9] (R2) pressed: ignored, Joy toggle removed; hold buttons[%d] (L1) for manual/stop' % self.deadman_button)
		self._b9_prev = b9
		# 2026-12-30: L2 (buttons[8]) is the linear speed gear button (was left stick press buttons[13],
		# which got pressed by accident while steering). Cycle 1/4 -> 1/2 -> 3/4 -> 1.
		b8 = joy_data.buttons[8] == 1
		if b8 and not getattr(self, '_b8_prev', False):
			gears = [0.25, 0.5, 0.75, 1.0]
			i = min(range(len(gears)), key=lambda k: abs(gears[k] - self.linear_Gear))
			self.linear_Gear = gears[(i + 1) % len(gears)]
			self.get_logger().info('buttons[8] (L2) pressed: linear gear %.2f -> max %.3f m/s' % (self.linear_Gear, self.xspeed_limit * self.linear_Gear))
		self._b8_prev = b8
		#RGBLight
		if joy_data.buttons[7] == 1:
			RGBLight_ctrl = Int32()
			if self.RGBLight_index < 6:
				for i in range(3): 
					RGBLight_ctrl.data = self.RGBLight_index
					self.pub_RGBLight.publish(RGBLight_ctrl)
			else: self.RGBLight_index = 0
			self.RGBLight_index += 1
		#Buzzer
		if joy_data.buttons[11] == 1:
			Buzzer_ctrl = Bool() 
			self.Buzzer_active=not self.Buzzer_active
			Buzzer_ctrl.data =self.Buzzer_active
			for i in range(3): self.pub_Buzzer.publish(Buzzer_ctrl)
        #linear Gear control
		# 2026-11-30: old chain got stuck at 1/4 after one press. Cycle 1/4 -> 1/2 -> 3/4 -> 1.
		# 2026-12-30: left stick press (buttons[13]) no longer changes the gear; logged only.
		pressed = len(joy_data.buttons) > 13 and joy_data.buttons[13] == 1
		if pressed and not getattr(self, '_gear_btn_prev', False):
			self.get_logger().info('buttons[13] (left stick press) pressed: ignored, speed gear is on buttons[8] (L2); linear gear stays %.2f' % self.linear_Gear)
		self._gear_btn_prev = pressed
        # angular Gear control
		if joy_data.buttons[14] == 1:
			if self.angular_Gear == 1.0: self.angular_Gear = 1.0 / 4
			elif self.angular_Gear == 1.0 / 4: self.angular_Gear = 1.0 / 2
			elif self.angular_Gear == 1.0 / 2: self.angular_Gear = 3.0 / 4
			elif self.angular_Gear == 3.0 / 4: self.angular_Gear = 1.0
		# Left stick only: axes[1]=forward/back, axes[0]=Ackermann steer
		xlinear_speed = self.filter_data(joy_data.axes[1]) * self.xspeed_limit * self.linear_Gear
		# Steer lock is independent of speed gear — scaling vy by gear opened the turning radius.
		ylinear_speed = self.filter_data(joy_data.axes[0]) * self.yspeed_limit
		if xlinear_speed > self.xspeed_limit: xlinear_speed = self.xspeed_limit
		elif xlinear_speed < -self.xspeed_limit: xlinear_speed = -self.xspeed_limit
		if ylinear_speed > self.yspeed_limit: ylinear_speed = self.yspeed_limit
		elif ylinear_speed < -self.yspeed_limit: ylinear_speed = -self.yspeed_limit
		twist = Twist()
		twist.linear.x = xlinear_speed
		if self.standard_twist:
			# stick fraction of the steer lock -> steering angle -> yaw rate (bicycle model)
			frac = ylinear_speed / self.yspeed_limit if self.yspeed_limit > 0 else 0.0
			steer = max(-1.0, min(1.0, frac)) * self.steer_max
			twist.angular.z = xlinear_speed * math.tan(steer) / self.wheelbase
		else:
			twist.linear.y = ylinear_speed
		self.deadman_publish(joy_data, twist)
        
        
	def user_pc(self, joy_data):

        # 取消 Cancel
		if joy_data.axes[5] == -1: self.cancel_nav()
		if joy_data.buttons[5] == 1:
			if self.RGBLight_index < 6:
				self.pub_RGBLight.publish(self.RGBLight_index)
                # print ("pub RGBLight success")
			else: self.RGBLight_index = 0
			self.RGBLight_index += 1
		if joy_data.buttons[7] == 1:
			self.Buzzer_active=not self.Buzzer_active
            # print "self.Buzzer_active: ", self.Buzzer_active
			self.pub_Buzzer.publish(self.Buzzer_active)
        # 档位控制 Gear control
		if joy_data.buttons[9] == 1:
			if self.linear_Gear == 1.0: self.linear_Gear = 1.0 / 4
			elif self.linear_Gear == 1.0 / 3: self.linear_Gear = 2.0 / 4
			elif self.linear_Gear == 2.0 / 3: self.linear_Gear = 1
		if joy_data.buttons[10] == 1:
			if self.angular_Gear == 1.0: self.angular_Gear = 1.0 / 4
			elif self.angular_Gear == 1.0 / 4: self.angular_Gear = 1.0 / 2
			elif self.angular_Gear == 1.0 / 2: self.angular_Gear = 3.0 / 4
			elif self.angular_Gear == 3.0 / 4: self.angular_Gear = 1.0
		xlinear_speed = self.filter_data(joy_data.axes[1]) * self.xspeed_limit * self.linear_Gear
		ylinear_speed = self.filter_data(joy_data.axes[0]) * self.yspeed_limit * self.linear_Gear
		angular_speed = self.filter_data(joy_data.axes[3]) * self.angular_speed_limit * self.angular_Gear
		if xlinear_speed > self.xspeed_limit: xlinear_speed = self.xspeed_limit
		elif xlinear_speed < -self.xspeed_limit: xlinear_speed = -self.xspeed_limit
		if ylinear_speed > self.yspeed_limit: ylinear_speed = self.yspeed_limit
		elif ylinear_speed < -self.yspeed_limit: ylinear_speed = -self.yspeed_limit
		if angular_speed > self.angular_speed_limit: angular_speed = self.angular_speed_limit
		elif angular_speed < -self.angular_speed_limit: angular_speed = -self.angular_speed_limit
		twist = Twist()
		twist.linear.x = xlinear_speed
		twist.linear.y = ylinear_speed
		twist.angular.z = angular_speed
		for i in range(3): self.pub_cmdVel.publish(twist)
        
	def deadman_publish(self, joy_data, twist):
		idx = self.deadman_button
		if idx < 0 or idx >= len(joy_data.buttons):
			if not getattr(self, '_dm_idx_warned', False):
				self.get_logger().warn('deadman buttons[%d] missing: /joy has %d buttons -> treated as released, nothing published' % (idx, len(joy_data.buttons)))
				self._dm_idx_warned = True
			held = False
		else:
			held = joy_data.buttons[idx] == 1
		axes = tuple(round(a, 3) for a in joy_data.axes[:2])
		if held:
			if not self.deadman_held:
				self.deadman_held = True
				self.Joy_active = True
				st = Bool(); st.data = True
				self.pub_JoyState.publish(st)
				self.get_logger().info('DEADMAN buttons[%d] (L1) PRESSED: publishing /cmd_vel_joy (axes[0,1]=%s vx %.3f wz %.3f) JoyState True' % (idx, axes, twist.linear.x, twist.angular.z))
			self.pub_cmdVel.publish(twist)
			self.last_pub = twist
			return
		if self.deadman_held:
			self.deadman_held = False
			self.Joy_active = False
			st = Bool(); st.data = False
			self.pub_JoyState.publish(st)
			lp = self.last_pub
			moving = lp is not None and (lp.linear.x != 0.0 or lp.linear.y != 0.0 or lp.angular.z != 0.0)
			if moving:
				self.pub_cmdVel.publish(Twist())
				self.last_pub = Twist()
			self.get_logger().info('DEADMAN buttons[%d] (L1) RELEASED: last cmd vx %.3f wz %.3f -> %s; now silent (0 Hz), twist_mux releases joystick after 0.5 s. JoyState False' % (
				idx, lp.linear.x if lp is not None else 0.0, lp.angular.z if lp is not None else 0.0,
				'sent one stop zero' if moving else 'no stop zero needed (already zero)'))
		# released: publish nothing

	def filter_data(self, value):
		# R2 USB gamepad often rests at ~0.35-0.45 on axes[1]; 0.2 deadzone caused creep.
		if abs(value) < 0.45: value = 0
		return value
		
	def cancel_nav(self):
		now_time = time.time()
		print("Joy control now")
		if now_time - self.cancel_time > 1:
			Joy_ctrl = Bool()
			self.Joy_active = not self.Joy_active
			Joy_ctrl.data = self.Joy_active
			for i in range(3):
				self.pub_JoyState.publish(Joy_ctrl)
				#self.pub_goal.publish(GoalID())
				self.pub_cmdVel.publish(Twist())
			self.cancel_time = now_time
			
def main():
	rclpy.init()
	joy_ctrl = JoyTeleop('joy_ctrl')
	rclpy.spin(joy_ctrl)		
			
