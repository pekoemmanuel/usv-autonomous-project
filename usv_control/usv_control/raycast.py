"""Lancer de rayons 2D contre les obstacles du monde SDF (logique pure, sans ROS ni GPU).

Sert à simuler LiDAR et ultrasons sur un PC sans GPU exploitable par Gazebo (gpu_lidar
exige un moteur de rendu ogre2 fonctionnel). Les obstacles sont lus dans le fichier .sdf.
"""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

INF = float('inf')
SKIP_MODELS = ('water_plane', 'ground_plane', 'sun', 'usv_boat')


@dataclass
class Obstacle:
    """Obstacle vu en coupe horizontale : cercle (cylindre) ou rectangle orienté (boîte)."""

    name: str
    kind: str                  # 'circle' | 'box' | 'sphere'
    cx: float
    cy: float
    radius: float = 0.0        # cercle
    hx: float = 0.0            # demi-dimensions de la boîte
    hy: float = 0.0
    yaw: float = 0.0
    z_lo: float = -INF
    z_hi: float = INF
    cz: float = 0.0            # hauteur du centre (sphère : rayon de la coupe variable)


def _floats(text, count):
    values = [float(v) for v in (text or '').split()]
    return (values + [0.0] * count)[:count]


def load_world_obstacles(sdf_path, skip=SKIP_MODELS):
    """Extrait les obstacles (cylindres, boîtes, sphères) définis dans le monde SDF."""
    obstacles = []
    root = ET.parse(sdf_path).getroot()
    for model in root.iter('model'):
        name = model.get('name', '')
        if name in skip or name.startswith('usv'):
            continue
        mx, my, mz, _, _, myaw = _floats(model.findtext('pose'), 6)
        link = model.find('link')
        if link is None:
            continue
        lx, ly, lz, _, _, _ = _floats(link.findtext('pose'), 6)
        geom = link.find('collision/geometry')
        if geom is None:
            geom = link.find('visual/geometry')
        if geom is None:
            continue
        cx = mx + lx * math.cos(myaw) - ly * math.sin(myaw)
        cy = my + lx * math.sin(myaw) + ly * math.cos(myaw)
        cz = mz + lz
        cyl, box, sph = geom.find('cylinder'), geom.find('box'), geom.find('sphere')
        if cyl is not None:
            r, length = float(cyl.findtext('radius')), float(cyl.findtext('length'))
            obstacles.append(Obstacle(name, 'circle', cx, cy, radius=r,
                                      z_lo=cz - length / 2, z_hi=cz + length / 2))
        elif sph is not None:
            r = float(sph.findtext('radius'))
            obstacles.append(Obstacle(name, 'sphere', cx, cy, radius=r,
                                      z_lo=cz - r, z_hi=cz + r, cz=cz))
        elif box is not None:
            sx, sy, sz = _floats(box.findtext('size'), 3)
            if max(sx, sy) > 50.0:          # sol / plan d'eau : pas un obstacle
                continue
            obstacles.append(Obstacle(name, 'box', cx, cy, hx=sx / 2, hy=sy / 2, yaw=myaw,
                                      z_lo=cz - sz / 2, z_hi=cz + sz / 2))
    return obstacles


def _ray_circle(ox, oy, dx, dy, cx, cy, radius):
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    disc = b * b - (fx * fx + fy * fy - radius * radius)
    if disc < 0.0:
        return INF
    t = -b - math.sqrt(disc)
    return t if t > 0.0 else INF


def _ray_box(ox, oy, dx, dy, ob):
    c, s = math.cos(-ob.yaw), math.sin(-ob.yaw)
    px, py = ox - ob.cx, oy - ob.cy
    local = ((px * c - py * s, dx * c - dy * s, ob.hx), (px * s + py * c, dx * s + dy * c, ob.hy))
    t_near, t_far = -INF, INF
    for p, d, h in local:
        if abs(d) < 1e-12:
            if abs(p) > h:
                return INF
            continue
        t1, t2 = (-h - p) / d, (h - p) / d
        if t1 > t2:
            t1, t2 = t2, t1
        t_near, t_far = max(t_near, t1), min(t_far, t2)
        if t_near > t_far:
            return INF
    return t_near if t_near > 0.0 else INF


def cast(ox, oy, angle, obstacles, plane_z):
    """Distance (m) du premier obstacle touché par un rayon à la hauteur `plane_z`."""
    dx, dy = math.cos(angle), math.sin(angle)
    best = INF
    for ob in obstacles:
        if not ob.z_lo <= plane_z <= ob.z_hi:
            continue
        if ob.kind == 'box':
            t = _ray_box(ox, oy, dx, dy, ob)
        elif ob.kind == 'sphere':           # rayon de la coupe horizontale à la hauteur du plan
            chord_sq = ob.radius ** 2 - (plane_z - ob.cz) ** 2
            if chord_sq <= 0.0:
                continue
            t = _ray_circle(ox, oy, dx, dy, ob.cx, ob.cy, math.sqrt(chord_sq))
        else:
            t = _ray_circle(ox, oy, dx, dy, ob.cx, ob.cy, ob.radius)
        best = min(best, t)
    return best


def to_sensor_reading(distance, range_min, range_max):
    """Convention Gazebo : -inf sous la portée minimale, +inf au-delà de la portée max."""
    if distance < range_min:
        return -INF
    if distance >= range_max:
        return INF
    return distance
