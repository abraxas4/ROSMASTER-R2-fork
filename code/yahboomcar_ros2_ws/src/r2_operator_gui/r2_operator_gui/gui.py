# -*- coding: utf-8 -*-
"""R2 operator app (PyQt5 + rclpy), the R2 counterpart of SWIRI's swiri_test_gui.

One window beside RViz. RViz keeps 2D Pose Estimate and 2D Goal Pose; this window switches modes:
  주행 시작          start_saved_map_nav.sh --rviz on the active map
  맵핑 jog 시작      stop the stack, continue Cartographer on the active map's pbstream (joystick driving)
  맵핑 jog 완료      save + register the new map as active, stop mapping, start navigation on it
  정지               stop_robot_stack.sh
The scripts run in their own session, so closing this window does not stop the robot stack.
Mode logic: stack.py. Started from the desktop icon (scripts/r2_operator.sh).
"""
from __future__ import annotations

import fcntl
import math
import sys
import threading
import time

from PyQt5 import QtCore, QtGui, QtWidgets

from . import rviz_view, stack

try:   # ROS is only used to show the speed and to refuse mapping start while moving
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage
except ImportError:   # pragma: no cover
    rclpy = None

STILL_V, STILL_W = 0.02, 0.05      # m/s, rad/s: "standing still" for mapping start
ODOM_FRESH_S = 1.0
LOCK_PATH = '/tmp/r2_operator_gui.lock'
LAYOUT_TRIES = 5      # split-layout retries (every 1.5 s) while a new RViz window is still starting

GUIDE = {
    stack.MODE_IDLE: '스택이 꺼져 있습니다. 주행 시작 또는 맵핑 jog 시작을 누르세요.',
    'nav_start': '주행 스택을 띄우는 중입니다 (30~60초).',
    'wait_pose': 'RViz에서 2D Pose Estimate로 로봇 위치와 방향을 찍으세요.',
    'ready': 'RViz에서 2D Goal Pose로 목표를 찍으면 출발합니다.',
    stack.MODE_MAPPING: ('맵핑 중: 조이스틱으로 천천히(기어 1/4~1/2) 새 구역을 돌고, 처음 방으로 '
                         '같은 길로 돌아온 뒤 "맵핑 jog 완료"를 누르세요.'),
}


class OdomNode(Node if rclpy else object):
    """/odom for the speed; /tf only until AMCL's map->odom is seen.

    AMCL publishes map->odom only after it has an initial pose (2D Pose Estimate), and then with every scan.
    So "map->odom seen" = pose set, also for a stack this app did not start. /tf runs at ~55 Hz, so the
    subscription is dropped as soon as the transform is seen and made again only when the mode changes.
    """

    def __init__(self):
        super().__init__('r2_operator_gui')
        self.v = self.w = 0.0
        self.t = 0.0
        self.pose_set = False
        self._tf_sub = None
        self.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)

    def watch_pose(self, on: bool):
        """Qt thread only. rclpy defers destroying a handle that the spinning executor is using."""
        if on and self._tf_sub is None and not self.pose_set:
            self._tf_sub = self.create_subscription(TFMessage, '/tf', self._on_tf, 50)
        elif not on:
            self.pose_set = False
            self._drop_tf()

    def tick(self):
        """Qt thread: drop /tf once the pose is known (not from inside the /tf callback)."""
        if self.pose_set:
            self._drop_tf()

    def _drop_tf(self):
        if self._tf_sub is not None:
            self.destroy_subscription(self._tf_sub)
            self._tf_sub = None

    def _on_tf(self, msg):
        for tr in msg.transforms:
            if tr.header.frame_id.lstrip('/') == 'map' and tr.child_frame_id.lstrip('/') == 'odom':
                self.pose_set = True
                return

    def _on_odom(self, msg):
        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z
        self.t = time.monotonic()

    def fresh(self) -> bool:
        return time.monotonic() - self.t < ODOM_FRESH_S


class Signals(QtCore.QObject):
    done = QtCore.pyqtSignal(object)
    log = QtCore.pyqtSignal(str)


class MainWindow(QtWidgets.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.busy = False
        self._last_mode = None
        self._map_cache, self._map_t = {}, 0.0
        self.sig = Signals()
        self.sig.done.connect(self._on_done)
        self.sig.log.connect(self._append)
        self.runner = stack.Runner(lambda s: self.sig.log.emit(s))
        self.setWindowTitle('R2 운용')
        self._build()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._refresh)
        self.timer.timeout.connect(self._layout)
        self.timer.start(1500)
        self._refresh()
        # Split layout: app left, RViz right with its left dock hidden. Checked every 1.5 s so it is
        # re-applied when RViz is restarted (new window). LAYOUT_TRIES limits retries while RViz starts.
        self._layout_rviz = 'unset'
        self._layout_tries = 0
        self._layout_pending = False
        QtCore.QTimer.singleShot(500, self._layout)

    # ---- layout
    def _build(self):
        big = 'QPushButton{font-size:18px;padding:14px;} QPushButton:disabled{color:#999;}'
        self.lbl_mode = QtWidgets.QLabel()
        self.lbl_mode.setStyleSheet('font-size:22px;font-weight:bold;')
        self.lbl_map = QtWidgets.QLabel()
        self.lbl_bat = QtWidgets.QLabel()
        self.lbl_speed = QtWidgets.QLabel()
        self.lbl_guide = QtWidgets.QLabel()
        self.lbl_guide.setWordWrap(True)
        self.lbl_guide.setStyleSheet('font-size:16px;background:#fff8d6;padding:8px;border:1px solid #ccc;')

        self.btn_nav = QtWidgets.QPushButton('주행 시작')
        self.btn_map = QtWidgets.QPushButton('맵핑 jog 시작\n(지금 지도에 이어 그리기)')
        self.btn_done = QtWidgets.QPushButton('맵핑 jog 완료\n(저장 → 새 지도로 주행)')
        self.btn_stop = QtWidgets.QPushButton('정지')
        for b in (self.btn_nav, self.btn_map, self.btn_done, self.btn_stop):
            b.setStyleSheet(big)
        self.btn_done.setStyleSheet(big + 'QPushButton:enabled{background:#2e7d32;color:white;}')
        self.btn_stop.setStyleSheet(big + 'QPushButton:enabled{background:#c62828;color:white;}')
        self.btn_nav.clicked.connect(self._nav)
        self.btn_map.clicked.connect(self._map)
        self.btn_done.clicked.connect(self._done)
        self.btn_stop.clicked.connect(self._stop)

        # RViz map view buttons (touch screen has no wheel). An arrow shows the area in that direction:
        # up -> the view moves up, so the map content moves down on the screen (and so on).
        # 2026-12-17 10:30: a one-finger drag in RViz now turns the map, so these arrows move it.
        view = QtWidgets.QHBoxLayout()
        view.addWidget(QtWidgets.QLabel('지도 보기'))
        vbtn = 'QPushButton{font-size:20px;min-width:44px;min-height:40px;}'
        ok = rviz_view.available()
        for text, fn in (('＋', lambda: self._view(rviz_view.zoom, True)),
                         ('－', lambda: self._view(rviz_view.zoom, False)),
                         ('↑', lambda: self._view(rviz_view.pan, 0, rviz_view.PAN_PX)),
                         ('↓', lambda: self._view(rviz_view.pan, 0, -rviz_view.PAN_PX)),
                         ('←', lambda: self._view(rviz_view.pan, rviz_view.PAN_PX, 0)),
                         ('→', lambda: self._view(rviz_view.pan, -rviz_view.PAN_PX, 0))):
            b = QtWidgets.QPushButton(text)
            b.setStyleSheet(vbtn)
            b.clicked.connect(fn)
            b.setEnabled(ok)
            b.setToolTip('' if ok else 'xdotool 이 없어 쓸 수 없습니다')
            view.addWidget(b)
        view.addStretch(1)

        self.txt = QtWidgets.QPlainTextEdit()
        self.txt.setReadOnly(True)
        self.txt.setMaximumBlockCount(400)
        self.txt.setFont(QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.FixedFont))

        info = QtWidgets.QFormLayout()
        info.addRow('모드', self.lbl_mode)
        info.addRow('지도', self.lbl_map)
        info.addRow('배터리', self.lbl_bat)
        info.addRow('속도', self.lbl_speed)
        grid = QtWidgets.QGridLayout()
        grid.addWidget(self.btn_nav, 0, 0)
        grid.addWidget(self.btn_map, 0, 1)
        grid.addWidget(self.btn_done, 1, 1)
        grid.addWidget(self.btn_stop, 1, 0)
        lay = QtWidgets.QVBoxLayout(self)
        lay.addLayout(info)
        lay.addWidget(self.lbl_guide)
        lay.addLayout(grid)
        lay.addLayout(view)
        lay.addWidget(QtWidgets.QLabel('기록 (' + str(self.runner.out_path) + ')'))
        lay.addWidget(self.txt, 1)
        self.resize(560, 620)

    # ---- status
    def _append(self, s: str):
        self.txt.appendPlainText(time.strftime('%H:%M:%S ') + s)

    def _still(self) -> bool:
        if self.node is None or not self.node.fresh():
            return True       # no /odom: stack down, nothing can be driving it
        return abs(self.node.v) < STILL_V and abs(self.node.w) < STILL_W

    def _refresh(self):
        mode = stack.MODE_BUSY if self.busy else stack.detect_mode()
        if time.monotonic() - self._map_t > 10.0:     # map_registry.py is a subprocess: not every tick
            self._map_cache, self._map_t = stack.active_map(), time.monotonic()
        m = self._map_cache
        self.lbl_map.setText(stack.map_label(m))
        v = stack.battery_v()
        self.lbl_bat.setText('-' if v is None else f'{v:.1f} V')
        if self.node is not None and self.node.fresh():
            self.lbl_speed.setText(f'{self.node.v:+.2f} m/s, {math.degrees(self.node.w):+.0f} °/s')
        else:
            self.lbl_speed.setText('- (/odom 없음)')
        names = {stack.MODE_IDLE: '꺼짐', stack.MODE_NAV: '주행', stack.MODE_MAPPING: '맵핑', stack.MODE_BUSY: '처리 중...'}
        self.lbl_mode.setText(names[mode])
        if self.node is not None:
            self.node.tick()
        if self.node is not None and mode != self._last_mode and mode != stack.MODE_BUSY:
            self.node.watch_pose(False)                   # new stack: pose has to be set again
            self.node.watch_pose(mode == stack.MODE_NAV)
            self._last_mode = mode
        if mode == stack.MODE_NAV:
            if self.node is not None and self.node.pose_set:
                phase = 'ready'
            elif not stack.pids(stack.NAV2):
                phase = 'nav_start'                       # Nav2 not up yet
            else:
                phase = 'wait_pose'
            self.lbl_guide.setText(GUIDE[phase])
        elif mode in GUIDE:
            self.lbl_guide.setText(GUIDE[mode])
        idle, nav, mapping = mode == stack.MODE_IDLE, mode == stack.MODE_NAV, mode == stack.MODE_MAPPING
        self.btn_nav.setEnabled(idle)
        self.btn_map.setEnabled((idle or nav) and self._still())
        self.btn_map.setToolTip('' if self._still() else '로봇이 서 있을 때만 시작합니다')
        self.btn_done.setEnabled(mapping)
        self.btn_stop.setEnabled(nav or mapping)

    # ---- actions (in a thread; the scripts take seconds to minutes)
    def _go(self, title: str, fn):
        self.busy = True
        self._append(title)
        self._refresh()

        def work():
            try:
                res = fn(self.runner)
            except Exception as e:   # noqa: BLE001  show any failure in the window
                res = stack.Step(False, f'오류: {e!r}')
            self.sig.done.emit(res)
        threading.Thread(target=work, daemon=True).start()

    def _on_done(self, res):
        self.busy = False
        self._map_t = 0.0                             # re-read the active map after any action
        self._append(('완료: ' if res.ok else '실패: ') + res.text)
        if not res.ok:
            QtWidgets.QMessageBox.warning(self, 'R2 운용', res.text)
        self._refresh()

    def _view(self, fn, *args):
        g = self.frameGeometry()
        try:
            err = fn((g.x(), g.y(), g.width(), g.height()), *args)
        except (OSError, ValueError) as e:
            err = repr(e)
        if err:
            self._append('지도 보기: ' + err)
        # A button press on RViz (the drag of pan) makes the window manager raise RViz over this
        # window; bring this window back to the front. The wheel (zoom) does not raise it.
        QtCore.QTimer.singleShot(150, self._front)

    def _front(self):
        self.raise_()
        self.activateWindow()

    def _layout(self):
        try:
            rv = rviz_view.rviz_window_id()
            again = self._layout_pending and self._layout_tries < LAYOUT_TRIES
            if rv == self._layout_rviz and not again and not (rv is not None and rviz_view.needs_place(rv)):
                return
            if rv != self._layout_rviz:
                self._layout_tries = 0
            self._layout_tries += 1
            app_w = self.frameGeometry().width()
            done_rv, err = rviz_view.apply_layout(int(self.winId()), app_w)
            self._layout_rviz = rv
            self._layout_pending = bool(err)
            if err:
                msg = f'화면 배치: {err} (시도 {self._layout_tries}/{LAYOUT_TRIES})'
                self._append(msg)
                print(time.strftime('%H:%M:%S ') + msg, flush=True)
        except Exception as e:   # noqa: BLE001  layout must never stop the app
            self._layout_pending = False
            self._layout_rviz = None
            self._append(f'화면 배치 실패: {e!r}')
            print(time.strftime('%H:%M:%S ') + f'layout failed: {e!r}', flush=True)

    def _ask(self, text: str) -> bool:
        return QtWidgets.QMessageBox.question(self, 'R2 운용', text) == QtWidgets.QMessageBox.Yes

    def _nav(self):
        self._go('주행 시작...', stack.start_nav)

    def _map(self):
        if not self._still():
            return
        if self._ask('주행 스택을 내리고 지금 지도에 이어 그리는 맵핑을 시작합니다.\n'
                     '로봇을 그 지도를 처음 만든 자리 근처에 두세요. 시작할까요?'):
            self._go('맵핑 jog 시작...', stack.start_mapping)

    def _done(self):
        if self._ask('지도를 저장하고, 새 지도로 주행을 시작합니다. 진행할까요?'):
            self._go('맵핑 jog 완료: 저장 중 (최대 3분)...', stack.finish_mapping)

    def _stop(self):
        text = '스택을 정지합니다.'
        if stack.detect_mode() == stack.MODE_MAPPING:
            text += '\n맵핑 중이므로 지도는 저장되고 새 지도가 사용 지도가 됩니다(주행은 시작하지 않음).'
        if self._ask(text + '\n진행할까요?'):
            self._go('정지...', lambda r: stack.stop_stack(r))


def main():
    lock = open(LOCK_PATH, 'w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print('R2 운용 창이 이미 열려 있습니다.')
        return 1
    node = None
    if rclpy is not None:
        rclpy.init()
        node = OdomNode()
        threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    app = QtWidgets.QApplication(sys.argv)
    w = MainWindow(node)
    w.show()
    rc = app.exec_()
    if rclpy is not None:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:   # noqa: BLE001  already shut down
            pass
    return rc


if __name__ == '__main__':
    sys.exit(main())
