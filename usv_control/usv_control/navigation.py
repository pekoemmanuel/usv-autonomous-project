"""Navigation réactive de l'USV (logique pure, sans ROS, testable hors simulation).

- latlon_to_xy / xy_to_latlon : conversion GPS <-> repère local (est, nord)
- goto_command   : consigne de suivi de waypoint
- analyze_scan   : distances gauche/centre/droite, distance frontale, cap de l'obstacle
- avoid          : évitement d'obstacle (ralentit, vire du bon côté, puis dépasse)
"""

import math
from dataclasses import dataclass

from usv_control.motion import clamp, wrap_pi

INF = float('inf')
METERS_PER_DEG = 111320.0


def latlon_to_xy(lat, lon, origin_lat, origin_lon):
    """GPS -> (x est, y nord) en mètres par rapport à l'origine."""
    x = (lon - origin_lon) * METERS_PER_DEG * math.cos(math.radians(origin_lat))
    y = (lat - origin_lat) * METERS_PER_DEG
    return x, y


def xy_to_latlon(x, y, origin_lat, origin_lon):
    """(x est, y nord) en mètres -> GPS."""
    lat = origin_lat + y / METERS_PER_DEG
    lon = origin_lon + x / (METERS_PER_DEG * math.cos(math.radians(origin_lat)))
    return lat, lon


@dataclass
class NavParams:
    """Paramètres de navigation (distances mesurées depuis les capteurs, à l'étrave)."""

    max_linear: float = 1.5        # m/s en mission AUTO
    max_angular: float = 1.2       # rad/s
    kp_heading: float = 1.5        # gain sur l'erreur de cap
    k_distance: float = 0.4        # vitesse = k * distance au waypoint (plafonnée)
    stop_dist: float = 0.55         # m : en dessous, on s'arrête et on pivote
    slow_dist: float = 1.8         # m : au-dessus, aucune réaction
    release_margin: float = 0.3    # m : hystérésis de sortie d'évitement
    side_weight: float = 1.25      # les faisceaux à +/-20 deg comptent un peu moins
    clear_hold_dist: float = 2.0   # m parcourus tout droit après l'évitement
    hold_speed: float = 0.5        # m/s pendant ce dépassement
    center_half_angle: float = math.radians(8.0)   # = demi-largeur de la coque vue à ~2 m


def goto_command(dx, dy, yaw, p):
    """Consigne (lin, ang, erreur_de_cap) pour rallier un point à (dx, dy) du bateau."""
    dist = math.hypot(dx, dy)
    err = wrap_pi(math.atan2(dy, dx) - yaw)
    ang = clamp(p.kp_heading * err, -p.max_angular, p.max_angular)
    speed = min(p.max_linear, p.k_distance * dist)
    lin = speed * max(0.0, math.cos(err))   # pivote d'abord si le cap est trop faux
    return lin, ang, err


def analyze_scan(ranges, angle_min, increment, p):
    """Résume un balayage /scan pour l'évitement.

    Retourne un dict : left, center, right (distance mini par secteur, inf si libre),
    front (distance frontale pondérée), bearing (angle de l'obstacle le plus
    menaçant, positif = gauche, None si rien).
    """
    c_half = p.center_half_angle
    left = center = right = INF
    front = INF
    bearing = None
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= 0.0:
            continue
        a = angle_min + i * increment
        if a > c_half:
            left = min(left, r)
            eff = r * p.side_weight
        elif a < -c_half:
            right = min(right, r)
            eff = r * p.side_weight
        else:
            center = min(center, r)
            eff = r
        if eff < front:
            front = eff
            bearing = a
    return {'left': left, 'center': center, 'right': right,
            'front': front, 'bearing': bearing}


class AvoidState:
    """Mémoire de l'évitement (sens de virage verrouillé, distance de dépassement)."""

    def __init__(self):
        self.direction = 0          # +1 = vire à gauche, -1 = à droite, 0 = inactif
        self.hold_remaining = 0.0   # m restant à parcourir tout droit

    def reset(self):
        """Remet l'évitement à zéro."""
        self.direction = 0
        self.hold_remaining = 0.0


def _choose_direction(bearing, goal_err):
    """Sens de virage : s'écarter de l'obstacle ; s'il est dans l'axe, côté du but."""
    if bearing is not None and abs(bearing) > math.radians(2.0):
        return -1 if bearing > 0.0 else 1
    if abs(goal_err) > 0.05:
        return 1 if goal_err > 0.0 else -1
    return -1   # par défaut : on passe à tribord


def avoid(lin, ang, goal_err, scan, dt, p, st):
    """Applique l'évitement à la consigne de suivi (lin, ang).

    scan : résultat de analyze_scan. Retourne (lin, ang, statut) avec statut dans
    'clear' | 'avoiding' | 'blocked' | 'passing'.
    """
    front = scan['front']
    active = front < p.slow_dist or (
        st.direction != 0 and front < p.slow_dist + p.release_margin)

    if active:
        if st.direction == 0:
            st.direction = _choose_direction(scan['bearing'], goal_err)
        st.hold_remaining = p.clear_hold_dist
        factor = clamp((front - p.stop_dist) / (p.slow_dist - p.stop_dist), 0.0, 1.0)
        # ne jamais braquer vers l'obstacle, même si le but est de ce côté
        goal_ang = ang if ang * st.direction >= 0.0 else 0.0
        avoid_turn = st.direction * max(0.55, (1.0 - factor) * p.max_angular)
        out_ang = factor * goal_ang + avoid_turn
        out_ang = clamp(out_ang, -p.max_angular, p.max_angular)
        status = 'blocked' if factor == 0.0 else 'avoiding'
        out_lin = max(lin, 0.35) * factor if factor > 0.0 else 0.0
        return out_lin, out_ang, status

    st.direction = 0
    if st.hold_remaining > 0.0:
        st.hold_remaining = max(0.0, st.hold_remaining - p.hold_speed * dt)
        return p.hold_speed, 0.0, 'passing'
    return lin, ang, 'clear'
