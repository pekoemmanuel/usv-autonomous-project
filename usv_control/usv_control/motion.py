"""Fonctions mathématiques pures (sans ROS) : bornes, angles, rampe."""

import math


def clamp(value, low, high):
    """Borne `value` dans l'intervalle [low, high]."""
    return max(low, min(high, value))


def wrap_pi(angle):
    """Ramène un angle (rad) dans ]-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def ramp_toward(current, target, accel_limit, decel_limit, dt):
    """Rapproche `current` de `target` en limitant la variation par pas.

    accel_limit : variation max (unité/s) quand on s'éloigne de zéro
    decel_limit : variation max (unité/s) quand on se rapproche de zéro
                  ou quand on inverse le sens
    """
    delta = target - current
    if delta == 0.0:
        return current
    going_away = ((current == 0.0 or current * target > 0.0)
                  and abs(target) > abs(current))
    limit = accel_limit if going_away else decel_limit
    max_step = max(limit, 0.0) * dt
    if abs(delta) <= max_step:
        return target
    return current + math.copysign(max_step, delta)
