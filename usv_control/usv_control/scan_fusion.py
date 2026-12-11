"""Fusion des 3 capteurs ultrasons en un seul balayage (logique pure, sans ROS).

Convention des angles : repère base_link, 0 = avant, positif = bâbord (gauche),
comme tout LaserScan ROS (sens anti-horaire).
"""

import math

INF = float('inf')


def clean_range(value, range_min, range_max):
    """Normalise une mesure brute de capteur.

    Retourne None (pas d'obstacle ou mesure invalide) ou une distance en mètres.
    Convention Gazebo : -inf = obstacle plus proche que range_min (donc TRÈS
    proche, à traiter comme un obstacle), +inf = rien dans la portée.
    """
    if value is None or math.isnan(value):
        return None
    if value == -INF:
        return range_min
    if value == INF or value >= range_max:
        return None
    return max(value, range_min)


def beam_samples(ranges, angle_min, increment, mount_yaw, range_min, range_max):
    """Transforme un LaserScan capteur en liste (angle_base_link, distance|None)."""
    return [
        (mount_yaw + angle_min + i * increment,
         clean_range(r, range_min, range_max))
        for i, r in enumerate(ranges)
    ]


def fuse(sensors, angle_min, increment, count):
    """Fusionne les capteurs dans un tableau de `count` faisceaux.

    sensors : {nom: (liste de (angle, distance|None), demi_largeur_rad)}
              Un capteur périmé est passé avec une liste vide.
    Retourne (ranges, mini_par_capteur) ; ranges vaut inf là où rien n'est vu.
    Chaque mesure est étalée sur +/- demi_largeur pour couvrir le cône du capteur
    (sans cela, 3 faisceaux fins laissent des angles morts entre eux).
    """
    ranges = [INF] * count
    per_sensor = {}
    for name, (samples, half_width) in sensors.items():
        best = INF
        for angle, dist in samples:
            if dist is None:
                continue
            best = min(best, dist)
            lo = int(math.floor((angle - half_width - angle_min) / increment + 0.5))
            hi = int(math.floor((angle + half_width - angle_min) / increment + 0.5))
            for idx in range(max(lo, 0), min(hi, count - 1) + 1):
                if dist < ranges[idx]:
                    ranges[idx] = dist
        per_sensor[name] = best
    return ranges, per_sensor
