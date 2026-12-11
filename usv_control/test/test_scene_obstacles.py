"""Scène Gazebo -> obstacles : parseur texte, conversion, surveillance, moteur CLI.

La scène de test (scene_fixture.txt) est la sortie texte d'un VRAI message gz.msgs.Scene
(protobuf officiel gz-msgs10) contenant : bouée, caisse, objets « insérés à la souris »
(boîte, cylindre, sphère, capsule), un lien/visuel décalé, une boîte couchée, un modèle
imbriqué, un maillage, le sol, le plan d'eau et le bateau.

Lancer :  cd ~/ros2_ws/src/usv_control && python3 -m pytest test/test_scene_obstacles.py -q
"""

import math
import os
import stat
import time

from usv_control.raycast import cast
from usv_control.scene_obstacles import (as_list, obstacles_from_scene, parse_text_format)
from usv_control.scene_watcher import CliBackend, SceneWatcher

HERE = os.path.dirname(__file__)
FIXTURE = open(os.path.join(HERE, 'scene_fixture.txt'), encoding='utf-8').read()
SCENE = parse_text_format(FIXTURE)
OBS, IGNORED = obstacles_from_scene(SCENE)
BY = {o.name: o for o in OBS}


def test_text_parser_handles_comments_strings_and_repeats():
    d = parse_text_format('a { b: 1 # commentaire\n c: "x { y }" }\n m { n: "1" } m { n: "2" }\n'
                          'e: BOX f: -inf g: true')
    assert d['a']['b'] == 1.0 and d['a']['c'] == 'x { y }'
    assert [m['n'] for m in as_list(d['m'])] == ['1', '2']
    assert d['e'] == 'BOX' and d['f'] == -math.inf and d['g'] is True


def test_ground_water_boat_and_mesh_are_not_obstacles():
    assert not ({'ground_plane', 'water_plane', 'usv_boat', 'rock'} & set(BY))
    assert any('rock' in item for item in IGNORED)         # le maillage est signalé


def test_mouse_inserted_objects_get_their_real_dimensions():
    box = BY['box']
    assert box.kind == 'box' and box.hx == 0.5 and (box.cx, box.cy) == (3, -4)
    assert BY['cylinder'].radius == 0.5 and (BY['cylinder'].cx, BY['cylinder'].cy) == (-3, -3)
    assert BY['sphere'].kind == 'sphere' and BY['sphere'].radius == 0.5
    assert abs(BY['capsule'].z_hi - 1.2) < 1e-9
    assert BY['crate_1'].kind == 'box' and abs(BY['crate_1'].yaw - 0.5) < 1e-9


def test_composed_poses_tilt_and_nesting():
    assert abs(BY['offset'].cx - 12) < 1e-9 and abs(BY['offset'].cy - 11) < 1e-9
    t = BY['tilted']
    assert abs(t.hx - 0.3) < 1e-9 and abs(t.hy - 1.0) < 1e-9
    assert (BY['group/inner'].cx, BY['group/inner'].cy) == (21, 1)


def test_new_object_is_seen_by_the_lidar_plane_and_sphere_chord_is_exact():
    # la boîte 1x1x1 en (3,-4) est touchée par un rayon venant de l'ouest à y=-4
    assert abs(cast(0.0, -4.0, 0.0, OBS, 0.3) - 2.5) < 1e-9
    # sphère r=0.5 centrée à z=0.5 : plan à z=0.5 -> coupe complète, à z=0.95 -> rayon 0.218
    assert cast(-5.0, 6.0, 0.0, [BY['sphere']], 0.5) == 4.5
    chord = math.sqrt(0.25 - 0.45 ** 2)
    assert abs(cast(-5.0, 6.0, 0.0, [BY['sphere']], 0.95) - (5.0 - chord)) < 1e-9
    assert cast(-5.0, 6.0, 0.0, [BY['sphere']], 1.2) == math.inf


def test_removed_object_disappears_and_moved_object_follows_override():
    scene = dict(SCENE)
    scene['model'] = [m for m in as_list(SCENE['model']) if m['name'] != 'box']
    names = {o.name for o in obstacles_from_scene(scene)[0]}
    assert 'box' not in names and 'cylinder' in names
    pose = ((10.0, -5.0, 0.5), (0.0, 0.0, 0.0, 1.0))
    moved, _ = obstacles_from_scene(SCENE, overrides={'cylinder': pose})
    cyl = next(o for o in moved if o.name == 'cylinder')
    assert (cyl.cx, cyl.cy) == (10.0, -5.0)


class FakeBackend:
    name = 'faux'

    def __init__(self):
        self.scene = {'name': 'w', 'model': []}
        self.calls = 0

    def fetch(self, service, timeout_ms):
        self.calls += 1
        return self.scene


def _wait_for(predicate, timeout=2.0):
    start = time.monotonic()
    while time.monotonic() - start < timeout:
        if predicate():
            return time.monotonic() - start
        time.sleep(0.005)
    raise AssertionError('délai dépassé')


def test_watcher_picks_up_a_new_object_in_under_a_second():
    backend = FakeBackend()
    watcher = SceneWatcher('w', period=0.25, backend=backend)
    watcher.start()
    try:
        _wait_for(lambda: watcher.snapshot()[0] is not None)
        _, v0, _ = watcher.snapshot()
        time.sleep(0.6)
        assert watcher.snapshot()[1] == v0                 # scène identique : version stable
        backend.scene = SCENE                              # l'utilisateur insère des objets
        latency = _wait_for(lambda: watcher.snapshot()[1] != v0)
        assert latency < 0.6, f'détection en {latency:.2f} s'
        assert 'box' in {o.name for o in obstacles_from_scene(watcher.snapshot()[0])[0]}
    finally:
        watcher.stop()


def test_watcher_survives_failures_and_reports_stale_age():
    class Flaky(FakeBackend):
        def fetch(self, service, timeout_ms):
            raise RuntimeError('service injoignable')

    logs = []
    watcher = SceneWatcher('w', period=0.05, backend=Flaky(),
                           log=lambda level, msg: logs.append((level, msg)))
    watcher.start()
    time.sleep(0.4)
    watcher.stop()
    scene, version, age = watcher.snapshot()
    assert scene is None and version == 0 and age == math.inf
    assert any(level == 'warn' for level, _ in logs)


def test_cli_backend_calls_gz_service_and_parses_text(tmp_path, monkeypatch):
    log = tmp_path / 'argv.txt'
    script = tmp_path / 'gz'
    script.write_text('#!/bin/sh\necho "$@" > "%s"\ncat "%s"\n'
                      % (log, os.path.join(HERE, 'scene_fixture.txt')))
    script.chmod(script.stat().st_mode | stat.S_IEXEC)
    monkeypatch.setenv('PATH', f'{tmp_path}:{os.environ["PATH"]}')
    scene = CliBackend().fetch('/world/aquatic_obstacles/scene/info', 1000)
    argv = log.read_text()
    for part in ('service', '-s /world/aquatic_obstacles/scene/info', 'gz.msgs.Empty',
                 'gz.msgs.Scene', '--timeout 1000'):
        assert part in argv, part
    assert {o.name for o in obstacles_from_scene(scene)[0]} == set(BY)
