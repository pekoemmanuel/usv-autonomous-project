"""Tests de la logique pure + simulation en boucle fermée (bateau, ultrasons, évitement).

Lancer :  cd ~/ros2_ws/src/usv_control && python3 -m pytest test/test_navigation.py -q
"""

import math

from usv_control.motion import ramp_toward, wrap_pi
from usv_control.navigation import (AvoidState, NavParams, analyze_scan, avoid,
                                    goto_command, latlon_to_xy, xy_to_latlon)
from usv_control.scan_fusion import INF, beam_samples, clean_range, fuse

# ---------------------------------------------------------------- unitaires


def test_ramp_limits_step_and_reaches_target():
    v = 0.0
    for _ in range(10):
        v = ramp_toward(v, 1.0, 0.5, 1.0, 0.1)
    assert abs(v - 0.5) < 1e-9                       # 0.5 m/s² pendant 1 s
    assert ramp_toward(0.05, 1.0, 0.5, 1.0, 0.1) == 0.1
    assert ramp_toward(0.5, 0.0, 0.5, 1.0, 0.1) == 0.4   # décélération plus rapide


def test_clean_range_conventions_gazebo():
    assert clean_range(INF, 0.15, 8.0) is None        # rien devant
    assert clean_range(float('nan'), 0.15, 8.0) is None
    assert clean_range(-INF, 0.15, 8.0) == 0.15       # trop près = obstacle collé
    assert clean_range(0.05, 0.15, 8.0) == 0.15
    assert clean_range(3.2, 0.15, 8.0) == 3.2
    assert clean_range(8.0, 0.15, 8.0) is None


def test_geo_roundtrip():
    x, y = latlon_to_xy(*xy_to_latlon(12.0, -7.5, 4.0511, 9.7679), 4.0511, 9.7679)
    assert abs(x - 12.0) < 1e-6 and abs(y + 7.5) < 1e-6


def _scan_from(sensors_ranges):
    """Fusionne des mesures {nom: liste} comme le fait le nœud ultrasonic_to_laserscan."""
    mount = {'left': 0.35, 'center': 0.0, 'right': -0.35}
    inc_s = 0.34 / 8
    sensors = {
        n: (beam_samples(r, -0.17, inc_s, mount[n], 0.15, 8.0), inc_s / 2)
        for n, r in sensors_ranges.items()
    }
    a_min, inc = -math.radians(35), math.radians(1)
    ranges, per = fuse(sensors, a_min, inc, 71)
    return ranges, a_min, inc, per


def test_left_sensor_lands_on_the_left_of_the_scan():
    """Régression : l'ancienne version plaçait le capteur gauche à -30 deg (à droite)."""
    free = [INF] * 9
    ranges, a_min, inc, per = _scan_from({'left': [2.0] * 9, 'center': free, 'right': free})
    res = analyze_scan(ranges, a_min, inc, NavParams())
    assert res['left'] == 2.0 and res['right'] == INF and res['center'] == INF
    assert res['bearing'] > 0.0                       # obstacle à gauche -> angle positif
    assert per['left'] == 2.0 and per['right'] == INF


def test_close_obstacle_is_not_dropped():
    ranges, a_min, inc, _ = _scan_from(
        {'left': [INF] * 9, 'center': [-INF] * 9, 'right': [INF] * 9})
    res = analyze_scan(ranges, a_min, inc, NavParams())
    assert res['center'] == 0.15


def test_avoid_slows_stops_and_turns_away():
    p, st = NavParams(), AvoidState()
    lin, ang, status = avoid(0.8, 0.0, 0.0, {'front': 1.65, 'bearing': 0.2}, 0.05, p, st)
    assert 0.0 < lin < 0.8 and status == 'avoiding'
    assert ang < 0.0                                  # obstacle à gauche -> on vire à droite
    lin, ang, status = avoid(0.8, 0.0, 0.0, {'front': 0.6, 'bearing': 0.2}, 0.05, p, st)
    assert lin == 0.0 and status == 'blocked' and ang == -p.max_angular


def test_avoid_never_steers_toward_obstacle():
    p, st = NavParams(), AvoidState()
    # obstacle à gauche (bearing > 0) alors que le but demande de virer à gauche
    lin, ang, _ = avoid(0.8, 0.8, 0.5, {'front': 1.5, 'bearing': 0.3}, 0.05, p, st)
    assert ang <= 0.0


# ------------------------------------------------- boucle fermée (sans ROS)

OBSTACLES = [(5.0, 3.0, 0.25), (-4.0, 5.0, 0.25), (8.0, -2.0, 0.42), (-8.0, 2.0, 0.25)]
SENSORS = [('left', 0.67, 0.15, 0.35), ('center', 0.67, 0.0, 0.0), ('right', 0.67, -0.15, -0.35)]


def _ray(ox, oy, ang):
    """Distance au premier obstacle (cercle) le long d'un rayon, inf si rien."""
    best = INF
    dx, dy = math.cos(ang), math.sin(ang)
    for cx, cy, r in OBSTACLES:
        fx, fy = ox - cx, oy - cy
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - r * r
        disc = b * b - c
        if disc < 0.0:
            continue
        t = -b - math.sqrt(disc)
        if 0.0 < t < best:
            best = t
    return best if best < 8.0 else INF


def _measure(x, y, yaw):
    sensors, inc_s = {}, 0.34 / 8
    for name, sx, sy, syaw in SENSORS:
        ox = x + sx * math.cos(yaw) - sy * math.sin(yaw)
        oy = y + sx * math.sin(yaw) + sy * math.cos(yaw)
        raw = [_ray(ox, oy, yaw + syaw - 0.17 + i * inc_s) for i in range(9)]
        sensors[name] = (beam_samples(raw, -0.17, inc_s, syaw, 0.15, 8.0), inc_s / 2)
    a_min, inc = -math.radians(35), math.radians(1)
    ranges, _ = fuse(sensors, a_min, inc, 71)
    return ranges, a_min, inc


def _hull_clearance(x, y, yaw):
    """Distance mini entre la coque (1.2 x 0.6 m) et les obstacles (négatif = contact)."""
    worst = INF
    for cx, cy, r in OBSTACLES:
        lx = (cx - x) * math.cos(yaw) + (cy - y) * math.sin(yaw)
        ly = -(cx - x) * math.sin(yaw) + (cy - y) * math.cos(yaw)
        ex, ey = max(abs(lx) - 0.6, 0.0), max(abs(ly) - 0.3, 0.0)
        worst = min(worst, math.hypot(ex, ey) - r)
    return worst


def _run_mission(waypoints, t_max=240.0):
    p, st = NavParams(), AvoidState()
    x = y = yaw = 0.0
    lin_o = ang_o = 0.0
    dt, t, idx = 0.05, 0.0, 0
    min_clear, statuses = INF, set()
    while t < t_max and idx < len(waypoints):
        wx, wy = waypoints[idx]
        if math.hypot(wx - x, wy - y) < 1.5:
            idx += 1
            continue
        lin, ang, err = goto_command(wx - x, wy - y, yaw, p)
        ranges, a_min, inc = _measure(x, y, yaw)
        lin, ang, status = avoid(lin, ang, err, analyze_scan(ranges, a_min, inc, p),
                                 dt, p, st)
        statuses.add(status)
        lin_o = ramp_toward(lin_o, lin, 0.8, 1.5, dt)
        ang_o = ramp_toward(ang_o, ang, 1.2, 2.0, dt)
        yaw = wrap_pi(yaw + ang_o * dt)
        x += lin_o * math.cos(yaw) * dt
        y += lin_o * math.sin(yaw) * dt
        min_clear = min(min_clear, _hull_clearance(x, y, yaw))
        t += dt
    return idx, t, min_clear, statuses


def test_mission_goes_around_buoy_on_the_direct_line():
    """Le waypoint (10, 6) est aligné avec la bouée rouge en (5, 3)."""
    idx, t, clear, statuses = _run_mission([(10.0, 6.0)])
    assert idx == 1, 'waypoint non atteint'
    assert clear > 0.1, f'contact avec un obstacle (marge {clear:.2f} m)'
    assert 'avoiding' in statuses            # l'évitement s'est bien déclenché


def test_multi_waypoint_mission_passes_crate_and_buoys():
    idx, t, clear, _ = _run_mission([(10.0, 6.0), (9.0, -6.0), (-6.0, -4.0), (-8.0, 5.0)])
    assert idx == 4, f'mission incomplète ({idx}/4) après {t:.0f} s'
    assert clear > 0.1, f'contact avec un obstacle (marge {clear:.2f} m)'


def test_goto_without_obstacle_is_direct():
    idx, t, clear, statuses = _run_mission([(0.0, -10.0)])
    assert idx == 1 and statuses == {'clear'}
