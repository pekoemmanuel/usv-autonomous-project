"""Conversion d'une scène Gazebo (gz.msgs.Scene) en obstacles 2D (logique pure, sans ROS).

La scène est un dict aux noms de champs protobuf (ce que renvoient MessageToDict avec
preserving_proto_field_name=True, ou notre parseur du format texte de `gz service`).
Une scène contient, pour chaque modèle : nom, pose, liens, visuels et GÉOMÉTRIE réelle
(dimensions) : c'est ce que les poses seules (pose/info) ne fournissent pas.
Géométries gérées : box, cylinder, sphere, capsule, ellipsoid, cone. Ignorées (et
signalées) : mesh, heightmap, plane, etc.
"""

import math
import re

from usv_control.raycast import Obstacle

SKIP_NAMES = ('usv_boat', 'water_plane', 'ground_plane', 'sun')
IDENTITY = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
SOLID_TYPES = ('box', 'cylinder', 'sphere', 'capsule', 'ellipsoid', 'cone')

# ------------------------------------------------------------------ format texte protobuf
_TOKEN = re.compile(r'#[^\n]*|"(?:\\.|[^"\\])*"|[{}<>:]|[^\s{}<>:"#]+')


def _scalar(token):
    if token.startswith('"'):
        return bytes(token[1:-1], 'utf-8').decode('unicode_escape')
    if token in ('true', 'false'):
        return token == 'true'
    try:
        return float(token)
    except ValueError:
        return token                      # énumération (BOX, CYLINDER...)


def _add(block, key, value):
    if key not in block:
        block[key] = value
    elif isinstance(block[key], list):
        block[key].append(value)
    else:
        block[key] = [block[key], value]


def parse_text_format(text):
    """Parse le format texte protobuf (sortie de `gz service`) en dict imbriqué.

    Un champ répété devient une liste dès sa 2e occurrence : utiliser as_list().
    """
    tokens = [t for t in _TOKEN.findall(text) if not t.startswith('#')]
    pos = 0

    def block():
        nonlocal pos
        out = {}
        while pos < len(tokens):
            key = tokens[pos]
            pos += 1
            if key in ('}', '>'):
                return out
            if pos < len(tokens) and tokens[pos] == ':':
                pos += 1
            if pos < len(tokens) and tokens[pos] in ('{', '<'):
                pos += 1
                _add(out, key, block())
            elif pos < len(tokens):
                _add(out, key, _scalar(tokens[pos]))
                pos += 1
        return out

    return block()


def as_list(value):
    """Liste d'un champ éventuellement absent, unique ou répété."""
    if value is None:
        return []
    return value if isinstance(value, list) else [value]


# ----------------------------------------------------------------------------- géométrie 3D
def _num(d, key, default=0.0):
    value = d.get(key, default) if isinstance(d, dict) else default
    return float(value) if isinstance(value, (int, float)) else default


def _pose(d):
    p = d.get('pose') if isinstance(d, dict) else None
    if not isinstance(p, dict):
        return IDENTITY
    pos, ori = p.get('position') or {}, p.get('orientation')
    position = (_num(pos, 'x'), _num(pos, 'y'), _num(pos, 'z'))
    if not isinstance(ori, dict):
        return position, IDENTITY[1]
    q = (_num(ori, 'x'), _num(ori, 'y'), _num(ori, 'z'), _num(ori, 'w'))
    norm = math.sqrt(sum(c * c for c in q))
    return position, (tuple(c / norm for c in q) if norm > 1e-9 else IDENTITY[1])


def _matrix(q):
    x, y, z, w = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def compose(parent, child):
    """Pose du enfant exprimée dans le repère du parent (parent ∘ child)."""
    (p, q), (cp, cq) = parent, child
    r = _matrix(q)
    pos = tuple(p[i] + sum(r[i][j] * cp[j] for j in range(3)) for i in range(3))
    return pos, _quat_mul(q, cq)


def _aabb_half(rot, half):
    """Demi-étendues horizontales/verticales d'une boîte orientée (enveloppe)."""
    return tuple(sum(abs(rot[i][j]) * half[j] for j in range(3)) for i in range(3))


def _axis_extents(rot, half_len, radius):
    """Enveloppe d'un cylindre/capsule d'axe z local : demi-étendues (x, y, z) du monde."""
    ax = (rot[0][2], rot[1][2], rot[2][2])
    return tuple(abs(a) * half_len + radius * math.sqrt(max(1.0 - a * a, 0.0)) for a in ax)


def geometry_to_obstacle(name, world_pose, geom):
    """Obstacle 2D (coupe horizontale) d'une géométrie placée en `world_pose`, ou None."""
    (cx, cy, cz), q = world_pose
    rot = _matrix(q)
    upright = rot[2][2] > 0.98
    yaw = math.atan2(rot[1][0], rot[0][0])

    def aabb_box(ex, ey, ez):
        return Obstacle(name, 'box', cx, cy, hx=ex, hy=ey, yaw=0.0, z_lo=cz - ez, z_hi=cz + ez)

    box = geom.get('box')
    if isinstance(box, dict):
        size = box.get('size') or {}
        half = (_num(size, 'x') / 2, _num(size, 'y') / 2, _num(size, 'z') / 2)
        if min(half) <= 0 or max(half[0], half[1]) > 25:        # sol / plan d'eau géants
            return None
        if upright:
            return Obstacle(name, 'box', cx, cy, hx=half[0], hy=half[1], yaw=yaw,
                            z_lo=cz - half[2], z_hi=cz + half[2])
        return aabb_box(*_aabb_half(rot, half))

    for kind in ('cylinder', 'cone', 'capsule'):
        g = geom.get(kind)
        if not isinstance(g, dict):
            continue
        r, length = _num(g, 'radius'), _num(g, 'length')
        if r <= 0 or length < 0:
            return None
        half_len = length / 2 + (r if kind == 'capsule' else 0.0)
        if upright:
            return Obstacle(name, 'circle', cx, cy, radius=r, z_lo=cz - half_len,
                            z_hi=cz + half_len)
        if kind == 'capsule':       # demi-sphères : +r dans toutes les directions
            return aabb_box(*(abs(rot[i][2]) * length / 2 + r for i in range(3)))
        return aabb_box(*_axis_extents(rot, length / 2, r))

    g = geom.get('sphere')
    if isinstance(g, dict):
        r = _num(g, 'radius')
        return Obstacle(name, 'sphere', cx, cy, radius=r, z_lo=cz - r, z_hi=cz + r,
                        cz=cz) if r > 0 else None

    g = geom.get('ellipsoid')
    if isinstance(g, dict):
        radii = g.get('radii') or {}
        rx, ry, rz = _num(radii, 'x'), _num(radii, 'y'), _num(radii, 'z')
        if min(rx, ry, rz) <= 0:
            return None
        return Obstacle(name, 'circle', cx, cy, radius=max(rx, ry), z_lo=cz - rz, z_hi=cz + rz)
    return None


# --------------------------------------------------------------------------- scène complète
def _walk(model, parent_pose, prefix, overrides, skip, out, ignored):
    name = str(model.get('name', ''))
    if model.get('deleted') or name in skip or name.startswith('usv'):
        return
    pose = overrides.get(name) if (not prefix and name in overrides) else _pose(model)
    world = compose(parent_pose, pose)
    full = prefix + name
    for link in as_list(model.get('link')):
        link_pose = compose(world, _pose(link))
        items = as_list(link.get('visual')) or as_list(link.get('collision'))
        for item in items:
            geom = item.get('geometry') if isinstance(item, dict) else None
            if not isinstance(geom, dict):
                continue
            ob = geometry_to_obstacle(full, compose(link_pose, _pose(item)), geom)
            if ob is not None:
                out.append(ob)
            elif not any(k in geom for k in ('plane',)):
                kinds = [k for k in geom if k not in ('header', 'type')]
                ignored.append(f'{full} ({", ".join(kinds) or "géométrie vide"})')
    for child in as_list(model.get('model')):
        _walk(child, world, full + '/', overrides, skip, out, ignored)


def obstacles_from_scene(scene, overrides=None, skip=SKIP_NAMES):
    """Obstacles 2D de toute la scène. Retourne (obstacles, géométries_ignorées).

    overrides : {nom_modèle: (position, quaternion)} poses plus récentes que celles de la
    scène (une scène Gazebo fige la pose de création ; les déplacements passent par pose/info).
    """
    out, ignored = [], []
    for model in as_list(scene.get('model')):
        _walk(model, IDENTITY, '', overrides or {}, skip, out, ignored)
    return out, ignored
