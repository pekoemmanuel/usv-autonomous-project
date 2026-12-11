"""Lancer de rayons sur le VRAI monde SDF + mission anticollision en boucle fermée.

Lancer :  cd ~/ros2_ws/src/usv_control && python3 -m pytest test -q
"""

import math
import os

import pytest

from usv_control.motion import ramp_toward, wrap_pi
from usv_control.navigation import (AvoidState, NavParams, analyze_scan, avoid,
                                    goto_command)
from usv_control.raycast import INF, cast, load_world_obstacles, to_sensor_reading
from usv_control.scan_fusion import beam_samples, fuse

WORLD = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'aquatic_obstacles.sdf')
if not os.path.exists(WORLD):
    pytest.skip('monde aquatic_obstacles.sdf absent', allow_module_level=True)
OBSTACLES = load_world_obstacles(WORLD)
# montage des ultrasons (x, y, yaw) : mêmes valeurs que synthetic_sensors / modèle du bateau
MOUNTS = {'left': (0.68, 0.34, 0.35), 'center': (0.72, 0.0, 0.0), 'right': (0.68, -0.34, -0.35)}
PLANE_Z, HALF_FOV, SAMPLES = 0.27, 0.17, 9


def test_world_obstacles_are_loaded():
    names = {o.name for o in OBSTACLES}
    assert {'buoy_red_1', 'buoy_yellow_1', 'crate_1'} <= names
    crate = next(o for o in OBSTACLES if o.name == 'crate_1')
    assert crate.kind == 'box' and (crate.cx, crate.cy) == (8.0, -2.0)


def test_ray_hits_buoy_and_respects_height():
    a = math.atan2(3.0, 5.0)
    assert abs(cast(0, 0, a, OBSTACLES, 0.3) - (math.hypot(5, 3) - 0.25)) < 1e-6
    assert cast(0, 0, a, OBSTACLES, 0.9) == INF            # plan au-dessus de la bouée
    assert cast(0, 0, math.pi, OBSTACLES, 0.3) == INF      # rien derrière


def test_ray_hits_rotated_crate_face():
    d = cast(0.0, -2.0, 0.0, OBSTACLES, 0.3)               # rayon horizontal vers la caisse
    assert 7.2 < d < 7.8


def test_gazebo_reading_conventions():
    assert to_sensor_reading(0.05, 0.15, 8.0) == -INF
    assert to_sensor_reading(9.0, 0.15, 8.0) == INF
    assert to_sensor_reading(3.0, 0.15, 8.0) == 3.0


def _measure(x, y, yaw):
    inc_s = 2 * HALF_FOV / (SAMPLES - 1)
    sensors = {}
    for name, (mx, my, myaw) in MOUNTS.items():
        ox = x + mx * math.cos(yaw) - my * math.sin(yaw)
        oy = y + mx * math.sin(yaw) + my * math.cos(yaw)
        raw = [to_sensor_reading(cast(ox, oy, yaw + myaw - HALF_FOV + i * inc_s,
                                      OBSTACLES, PLANE_Z), 0.15, 8.0)
               for i in range(SAMPLES)]
        sensors[name] = (beam_samples(raw, -HALF_FOV, inc_s, myaw, 0.15, 8.0), inc_s / 2)
    a_min, inc = -math.radians(35), math.radians(1)
    ranges, _ = fuse(sensors, a_min, inc, 71)
    return ranges, a_min, inc


def _clearance(x, y, yaw):
    """Marge mini entre le contour de la coque (1.2 x 0.6 m) et les obstacles."""
    worst = INF
    pts = [(px / 10.0, sy * 0.3) for px in range(-6, 7) for sy in (-1, 1)]
    pts += [(sx * 0.6, py / 10.0) for sx in (-1, 1) for py in range(-3, 4)]
    for lx, ly in pts:
        wx = x + lx * math.cos(yaw) - ly * math.sin(yaw)
        wy = y + lx * math.sin(yaw) + ly * math.cos(yaw)
        for ob in OBSTACLES:
            if ob.kind == 'circle':
                d = math.hypot(wx - ob.cx, wy - ob.cy) - ob.radius
            else:
                c, s = math.cos(-ob.yaw), math.sin(-ob.yaw)
                bx, by = (wx - ob.cx) * c - (wy - ob.cy) * s, (wx - ob.cx) * s + (wy - ob.cy) * c
                d = math.hypot(max(abs(bx) - ob.hx, 0.0), max(abs(by) - ob.hy, 0.0))
                if abs(bx) <= ob.hx and abs(by) <= ob.hy:
                    d = -0.01
            worst = min(worst, d)
    return worst


def _mission(points, max_linear=1.5, t_max=200.0):
    p, st = NavParams(max_linear=max_linear), AvoidState()
    x = y = yaw = lin_o = ang_o = 0.0
    dt, t, idx, clear, seen = 0.05, 0.0, 0, INF, set()
    while t < t_max and idx < len(points):
        wx, wy = points[idx]
        if math.hypot(wx - x, wy - y) < 1.5:
            idx += 1
            continue
        lin, ang, err = goto_command(wx - x, wy - y, yaw, p)
        ranges, a_min, inc = _measure(x, y, yaw)
        lin, ang, status = avoid(lin, ang, err, analyze_scan(ranges, a_min, inc, p), dt, p, st)
        seen.add(status)
        lin_o = ramp_toward(lin_o, lin, 1.2, 2.0, dt)
        ang_o = ramp_toward(ang_o, ang, 1.2, 2.0, dt)
        yaw = wrap_pi(yaw + ang_o * dt)
        x += lin_o * math.cos(yaw) * dt
        y += lin_o * math.sin(yaw) * dt
        clear = min(clear, _clearance(x, y, yaw))
        t += dt
    return idx, t, clear, seen


def test_anticollision_mission_red_buoy_crate_yellow_buoy():
    """(10,6) sur buoy_red_1 ; (8,-6) à ~0.7 m de crate_1 ; (-10,10) sur buoy_yellow_1."""
    idx, t, clear, seen = _mission([(10.0, 6.0), (8.0, -6.0), (-10.0, 10.0)])
    assert idx == 3, f'mission incomplète ({idx}/3) après {t:.0f} s'
    assert clear > 0.1, f'contact (marge {clear:.2f} m)'
    assert 'avoiding' in seen


def test_without_avoidance_the_same_mission_collides():
    global avoid
    real, avoid = avoid, (lambda lin, ang, err, scan, dt, p, st: (lin, ang, 'clear'))
    try:
        _, _, clear, _ = _mission([(10.0, 6.0)])
    finally:
        avoid = real
    assert clear < 0.0
