# -*- coding: utf-8 -*-
"""Zoom and move the RViz map view from the operator app (for the touch screen, which has no wheel).

RViz 2 has no ROS interface for its camera, so this sends the same mouse input a person would, with
xdotool (X11), to the RViz 3D view. The view is TopDownOrtho (scripts/rviz/nav_saved_map.rviz):
  mouse wheel up / down    zoom in / out
  middle-button drag       move the map
The pointer is put back where it was. The point used must be on a part of the RViz view that is not
covered by another window, so the app picks a point inside RViz and outside its own window.
"""
from __future__ import annotations

import re
import time

import shutil
import subprocess
from typing import Optional

ZOOM_CLICKS = 3          # wheel steps per button press
PAN_PX = 120             # pixels the map moves per button press


def available() -> bool:
    return shutil.which('xdotool') is not None


def _xdo(*args: str) -> str:
    r = subprocess.run(['xdotool', *args], capture_output=True, text=True, timeout=3)
    return r.stdout


def _rviz_window() -> Optional[tuple[int, int, int, int]]:
    """(x, y, w, h) of the visible RViz window, or None."""
    for wid in _xdo('search', '--onlyvisible', '--classname', 'rviz2').split():
        geo = {}
        for line in _xdo('getwindowgeometry', '--shell', wid).splitlines():
            k, _, v = line.partition('=')
            if v.lstrip('-').isdigit():
                geo[k] = int(v)
        if geo.get('WIDTH', 0) > 200 and geo.get('HEIGHT', 0) > 200:
            return geo['X'], geo['Y'], geo['WIDTH'], geo['HEIGHT']
    return None


def pick_point(rviz: tuple[int, int, int, int], own: tuple[int, int, int, int]) -> tuple[int, int]:
    """A point in the right-hand part of the RViz window (the 3D view; the left dock holds the
    Displays panel) that is not inside our own window. Pure function, unit tested."""
    rx, ry, rw, rh = rviz
    ox, oy, ow, oh = own
    y = ry + rh // 2
    for frac in (0.70, 0.80, 0.90, 0.60, 0.50):
        x = rx + int(rw * frac)
        if not (ox <= x <= ox + ow and oy <= y <= oy + oh):
            return x, y
    return rx + rw - 40, y


def _at(point: tuple[int, int], actions: list[list[str]]) -> None:
    loc = dict(kv.split(':') for kv in _xdo('getmouselocation').split() if ':' in kv)
    x, y = point
    _xdo('mousemove', str(x), str(y))
    for a in actions:
        _xdo(*a)
    if 'x' in loc and 'y' in loc:
        _xdo('mousemove', loc['x'], loc['y'])


def zoom(own: tuple[int, int, int, int], zoom_in: bool) -> str:
    rv = _rviz_window()
    if rv is None:
        return 'RViz 창을 찾지 못했습니다'
    btn = '4' if zoom_in else '5'
    _at(pick_point(rv, own), [['click', '--repeat', str(ZOOM_CLICKS), '--delay', '40', btn]])
    return ''


def pan(own: tuple[int, int, int, int], dx: int, dy: int) -> str:
    """Move the map content by (dx, dy) screen pixels (dx > 0: map moves right)."""
    rv = _rviz_window()
    if rv is None:
        return 'RViz 창을 찾지 못했습니다'
    x, y = pick_point(rv, own)
    _at((x, y), [['mousedown', '2'], ['mousemove', '--sync', str(x + dx), str(y + dy)], ['mouseup', '2']])
    return ''


# ---- split layout (2026-12-17, user request 10:08): operator app on the left of the screen,
# RViz on the right showing only the map (its Displays / Views docks hidden).
#
# RViz ignores "Hide Left Dock: true" in its config when the config is loaded at startup (measured
# 2026-12-17: the Displays panel stayed open), but its own hide-dock arrow button works. So the app
# clicks that arrow, the same way the map view buttons send mouse input. The arrow sits just left of
# the 3D view; the 3D view is an X child window of RViz, so its position tells where the arrow is and
# whether the left dock is open (3D view starts far from the left edge) or hidden (starts ~25 px in).
APP_MIN_W = 525          # operator app minimum width (Qt minimum size of the window)
TITLE_PX = 37            # window title bar height on this desktop (measured _NET_FRAME_EXTENTS top)
DOCK_OPEN_PX = 60        # 3D view child x offset above this: left dock is open
ARROW_LEFT_OF_VIEW = 17  # hide-left arrow centre is this many px left of the 3D view child


def _log(msg: str) -> None:
    import time as _t
    print(f'{_t.strftime("%H:%M:%S")} layout: {msg}', flush=True)


def _windows(name_re: str) -> list[int]:
    return [int(w) for w in _xdo('search', '--onlyvisible', '--name', name_re).split() if w.isdigit()]


def rviz_window_id() -> Optional[int]:
    ids = _windows(' - RViz$')
    return ids[-1] if ids else None


def split_rects(area: tuple[int, int, int, int], app_w: int = APP_MIN_W):
    """Work area (x, y, w, h) -> ((app x, y, w, h), (rviz x, y, w, h)), sizes are client sizes.
    Pure function."""
    ax, ay, aw, ah = area
    app_w = max(APP_MIN_W, min(app_w, aw // 2))
    ch = ah - TITLE_PX
    return (ax, ay, app_w, ch), (ax + app_w, ay, aw - app_w, ch)


def work_area() -> tuple[int, int, int, int]:
    from PyQt5 import QtWidgets
    g = QtWidgets.QApplication.primaryScreen().availableGeometry()
    return g.x(), g.y(), g.width(), g.height()


def _frame(wid: int) -> tuple[int, int, int, int]:
    """(frame x, frame y, client w, client h) of a window."""
    out = subprocess.run(['xwininfo', '-id', str(wid)], capture_output=True, text=True, timeout=3).stdout
    v = {}
    for line in out.splitlines():
        k, _, val = line.strip().partition(':')
        if k in ('Absolute upper-left X', 'Absolute upper-left Y', 'Width', 'Height'):
            v[k] = int(val)
    return v['Absolute upper-left X'], v['Absolute upper-left Y'], v['Width'], v['Height']


def _maximized(wid: int) -> bool:
    out = subprocess.run(['xprop', '-id', str(wid), '_NET_WM_STATE'], capture_output=True, text=True, timeout=3).stdout
    return 'MAXIMIZED' in out


def _unmaximize(wid: int) -> None:
    import gi
    gi.require_version('Gdk', '3.0')
    gi.require_version('GdkX11', '3.0')
    from gi.repository import Gdk, GdkX11
    d = Gdk.Display.get_default()
    GdkX11.X11Window.foreign_new_for_display(d, wid).unmaximize()
    d.flush()


def _place(wid: int, rect: tuple[int, int, int, int]) -> None:
    x, y, w, h = rect
    if _maximized(wid):
        _unmaximize(wid)
        time.sleep(0.3)
    fx, fy, cw, ch = _frame(wid)
    if (cw, ch) != (w, h):
        _xdo('windowsize', str(wid), str(w), str(h))
    # xdotool windowmove takes the frame position; xwininfo reports the client position, which is
    # TITLE_PX lower (measured 2026-12-17: move to y=27 -> client y=64).
    if (fx, fy) != (x, y + TITLE_PX):
        _xdo('windowmove', str(wid), str(x), str(y))


def _view_child(rviz: int) -> Optional[tuple[int, int, int, int, int]]:
    """(rel x, abs x, abs y, w, h) of the RViz 3D view child window, or None."""
    out = subprocess.run(['xwininfo', '-id', str(rviz), '-children'], capture_output=True, text=True, timeout=3).stdout
    best = None
    for line in out.splitlines():
        m = re.search(r'"rviz2".*?\s(\d+)x(\d+)\+(-?\d+)\+(-?\d+)\s+\+(-?\d+)\+(-?\d+)', line)
        if m:
            w, h, rx, ry, ax, ay = (int(g) for g in m.groups())
            if h > 100 and (best is None or w * h >= best[3] * best[4] or best[3] <= 2):
                best = (rx, ax, ay, w, h)
    return best


def hide_left_dock(rviz: int) -> str:
    """Click RViz's hide-left-dock arrow if the left dock is open. Returns a status text."""
    c = _view_child(rviz)
    if c is None:
        return 'RViz 3D view child window not found'
    rx, ax, ay, w, h = c
    if rx <= DOCK_OPEN_PX:
        return ''                      # already hidden
    fx, fy, fw, fh = _frame(rviz)
    time.sleep(0.4)
    c1 = _view_child(rviz)
    if c1 != c:
        # still moving (seen right after a restart: child 459 px wide at offset 470 while the window
        # was already 429 px wide). Do not click; the caller retries.
        return f'RViz 배치가 아직 끝나지 않음 (3D view child {c} -> {c1})'
    if ax < fx or ax + w > fx + fw + 2:
        # RViz is still arranging its widgets (seen right after a restart: 3D view child at x=1065,
        # outside the 429 px wide window at x=595). Do not click; the caller retries.
        return f'RViz 배치가 아직 끝나지 않음 (3D view child x={ax}, RViz x={fx} w={fw})'
    x, y = ax - ARROW_LEFT_OF_VIEW, ay + h // 2
    loc = dict(kv.split(':') for kv in _xdo('getmouselocation').split() if ':' in kv)
    _xdo('mousemove', str(x), str(y))
    _xdo('click', '1')
    if 'x' in loc and 'y' in loc:
        _xdo('mousemove', loc['x'], loc['y'])
    time.sleep(0.5)
    c2 = _view_child(rviz)
    if c2 is None or c2[0] > DOCK_OPEN_PX:
        return (f'left dock still open after clicking hide arrow at ({x}, {y}): '
                f'3D view child before x={rx} w={w}, after {c2}')
    _log(f'RViz left dock hidden (clicked arrow at ({x}, {y}); 3D view child x {rx} -> {c2[0]})')
    return ''


def apply_layout(app_wid: int, app_w: int) -> tuple[Optional[int], str]:
    """Put the app on the left and RViz on the right, hide the RViz left dock.
    Returns (rviz window id or None, error text)."""
    area = work_area()
    app_rect, rv_rect = split_rects(area, app_w)
    _place(app_wid, app_rect)
    rv = rviz_window_id()
    if rv is None:
        return None, ''
    _place(rv, rv_rect)
    err = hide_left_dock(rv)
    fa, fr = _frame(app_wid), _frame(rv)
    _log(f'applied: work area {area}, app {fa} target {app_rect}, rviz {hex(rv)} {fr} target {rv_rect}'
         + (f', problem: {err}' if err else ''))
    return rv, err


def needs_place(rviz: int) -> bool:
    """True if RViz got maximized again (e.g. restarted maximized or double-click on its title)."""
    return _maximized(rviz)
