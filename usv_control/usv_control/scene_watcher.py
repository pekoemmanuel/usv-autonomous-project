"""Interroge périodiquement la scène Gazebo pour connaître TOUS les objets, même ceux
ajoutés à la souris en cours de simulation (sans ROS : utilisable et testable seul).

Pourquoi pas pose/info : ce topic ne donne que des poses (aucune dimension, noms de liens
ambigus). Le service Gazebo  /world/<monde>/scene/info  renvoie la scène complète avec la
géométrie réelle de chaque modèle.

Deux moteurs, choisis automatiquement :
  1. liaisons Python gz-transport (persistantes, ~ms par requête) :
       sudo apt install python3-gz-transport13 python3-gz-msgs10
  2. repli : la commande `gz service` (≈0.5 à 1.5 s par requête, plus lourd en CPU).
"""

import importlib
import shutil
import subprocess
import threading
import time

from usv_control.scene_obstacles import parse_text_format

BINDING_VERSIONS = ((13, 10), (14, 11), (12, 9))    # (gz-transport, gz-msgs) : Harmonic = 13/10


class BindingsBackend:
    """Requête via les liaisons Python gz-transport (nœud persistant)."""

    name = 'gz-transport (Python)'

    def __init__(self):
        for transport_v, msgs_v in BINDING_VERSIONS:
            try:
                transport = importlib.import_module(f'gz.transport{transport_v}')
                scene_mod = importlib.import_module(f'gz.msgs{msgs_v}.scene_pb2')
                empty_mod = importlib.import_module(f'gz.msgs{msgs_v}.empty_pb2')
            except ImportError:
                continue
            self.node = transport.Node()
            self.scene_cls, self.empty_cls = scene_mod.Scene, empty_mod.Empty
            return
        raise ImportError('liaisons Python gz-transport/gz-msgs introuvables')

    def fetch(self, service, timeout_ms):
        """Retourne la scène (dict) ou None."""
        from google.protobuf.json_format import MessageToDict
        request = self.empty_cls()
        try:
            ok, response = self.node.request(service, request, self.empty_cls,
                                             self.scene_cls, timeout_ms)
        except TypeError:                       # variante de signature selon la version
            response = self.scene_cls()
            ok = self.node.request(service, request, timeout_ms, response)
        if not ok:
            return None
        return MessageToDict(response, preserving_proto_field_name=True)


class CliBackend:
    """Repli : appelle `gz service` et lit le format texte protobuf."""

    name = 'commande gz service'

    def __init__(self, gz_cmd='gz'):
        self.gz = shutil.which(gz_cmd)
        if self.gz is None:
            raise FileNotFoundError(f'commande {gz_cmd!r} introuvable dans le PATH')

    def fetch(self, service, timeout_ms):
        """Retourne la scène (dict) ou None."""
        cmd = [self.gz, 'service', '-s', service, '--reqtype', 'gz.msgs.Empty',
               '--reptype', 'gz.msgs.Scene', '--timeout', str(timeout_ms), '--req', '']
        proc = subprocess.run(cmd, capture_output=True, text=True,
                              timeout=timeout_ms / 1000.0 + 3.0, check=False)
        if proc.returncode != 0 or not proc.stdout.strip():
            return None
        scene = parse_text_format(proc.stdout)
        return scene if ('model' in scene or 'name' in scene) else None


class SceneWatcher:
    """Fil d'arrière-plan qui tient à jour la dernière scène Gazebo connue."""

    def __init__(self, world, period=0.25, timeout_ms=1500, log=None, backend=None):
        self.service = f'/world/{world}/scene/info'
        self.period = period
        self.timeout_ms = timeout_ms
        self._log = log or (lambda level, msg: None)
        self._backend = backend
        self._lock = threading.Lock()
        self._scene = None
        self._version = 0
        self._stamp = 0.0
        self._failures = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name='scene_watcher', daemon=True)
        self.backend_name = None

    def start(self):
        """Démarre l'interrogation."""
        self._thread.start()

    def stop(self):
        """Arrête le fil."""
        self._stop.set()

    def snapshot(self):
        """Retourne (scène | None, version, âge en s). La version change si la scène change."""
        with self._lock:
            age = time.monotonic() - self._stamp if self._scene is not None else float('inf')
            return self._scene, self._version, age

    def _make_backend(self):
        if self._backend is not None:
            return self._backend
        try:
            return BindingsBackend()
        except ImportError:
            self._log('warn', 'liaisons Python gz-transport absentes : repli sur `gz service` '
                              '(plus lent). Pour <0.3 s :  sudo apt install '
                              'python3-gz-transport13 python3-gz-msgs10')
        try:
            return CliBackend()
        except FileNotFoundError as exc:
            self._log('error', f'{exc} : les objets ajoutés à la souris ne seront PAS détectés')
            return None

    def _run(self):
        backend = self._make_backend()
        if backend is None:
            return
        self.backend_name = backend.name
        if isinstance(backend, CliBackend) and self.period < 1.0:
            # chaque appel lance un processus `gz` : on ne l'enchaîne pas en boucle serrée
            self.period = 1.0
            self._log('warn', 'moteur CLI : scène lue toutes les ~1 s (détection en 1 à 2 s). '
                              'Pour <0.3 s : sudo apt install python3-gz-transport13 '
                              'python3-gz-msgs10')
        self._log('info', f'Surveillance de la scène Gazebo ({self.service}) via {backend.name}')
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                scene = backend.fetch(self.service, self.timeout_ms)
            except Exception as exc:                          # noqa: BLE001 - jamais de crash
                scene = None
                if self._failures == 0:
                    self._log('warn', f'requête de scène échouée : {exc}')
            if scene is None:
                self._failures += 1
                if self._failures == 3:
                    self._log('warn', f'{self.service} injoignable (Gazebo démarré ? nom du '
                                      'monde correct ?) : obstacles du fichier .sdf conservés')
            else:
                self._failures = 0
                with self._lock:
                    if scene != self._scene:
                        self._scene = scene
                        self._version += 1
                    self._stamp = time.monotonic()
            self._stop.wait(max(0.0, self.period - (time.monotonic() - started)))
