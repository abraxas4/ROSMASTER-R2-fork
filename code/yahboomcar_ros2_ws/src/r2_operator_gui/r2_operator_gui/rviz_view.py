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
