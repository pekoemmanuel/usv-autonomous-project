#!/usr/bin/env python3
"""LiDAR 360 deg et 3 ultrasons simulés par lancer de rayons (sans GPU, sans Gazebo sensors).

Pourquoi : les capteurs `lidar`/`gpu_lidar` de Gazebo Harmonic exigent un rendu ogre2
fonctionnel ; sur un GPU Intel ancien ils restent muets. Ce nœud produit les MÊMES topics
(/lidar/scan, /ultrasonic/{left,center,right}/scan) à partir de /odom et des obstacles lus
dans le monde SDF, avec les conventions Gazebo (-inf = trop près, +inf = rien).

À utiliser avec  sensors:=synthetic  (défaut du launch). Avec sensors:=gazebo, ce nœud
n'est pas lancé et ce sont les capteurs Gazebo qui publient.

Obstacles : lus au démarrage dans le .sdf, puis SYNCHRONISÉS en continu avec la scène réelle
de Gazebo (service /world/<monde>/scene/info, ~4 Hz) : tout objet inséré, supprimé ou déplacé
à la souris est pris en compte en moins d'une seconde, sans toucher au fichier .sdf.
Les déplacements passent par un topic de poses optionnel (pose_topic, ex. /world_poses).
"""

import math
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster

from usv_control.raycast import cast, load_world_obstacles, to_sensor_reading
from usv_control.scene_obstacles import as_list, obstacles_from_scene
from usv_control.scene_watcher import SceneWatcher

SIDES = ('left', 'center', 'right')


class SyntheticSensors(Node):
    """Simule le LiDAR et les ultrasons à partir de la position du bateau."""

    def __init__(self):
        super().__init__('synthetic_sensors')

        self.declare_parameter('world_file', '')
        self.declare_parameter('gz_world', '')             # vide : lu dans le .sdf (<world name>)
        self.declare_parameter('scene_source', 'auto')     # auto | off (off = .sdf seul)
        self.declare_parameter('scene_poll_period', 0.25)  # s entre deux lectures de la scène
        self.declare_parameter('scene_stale_timeout', 5.0)
        self.declare_parameter('pose_topic', '/world_poses')   # poses Gazebo (déplacements)
        self.declare_parameter('rate', 10.0)
        # --- LiDAR 360 deg (position de lidar_link dans base_link)
        self.declare_parameter('lidar_topic', '/lidar/scan')
        self.declare_parameter('lidar_frame', 'lidar_link')
        self.declare_parameter('lidar_x', 0.2)
        self.declare_parameter('lidar_y', 0.0)
        self.declare_parameter('lidar_plane_z', 0.30)     # hauteur absolue du plan de scan
        self.declare_parameter('lidar_samples', 360)
        self.declare_parameter('lidar_range_min', 0.15)
        self.declare_parameter('lidar_range_max', 12.0)
        # --- Ultrasons (mêmes réglages que les capteurs du SDF : 9 faisceaux sur +/-0.17 rad)
        self.declare_parameter('ultrasonic_plane_z', 0.27)
        self.declare_parameter('ultrasonic_samples', 9)
        self.declare_parameter('ultrasonic_half_fov', 0.17)
        self.declare_parameter('ultrasonic_range_min', 0.15)
        self.declare_parameter('ultrasonic_range_max', 8.0)
        for side, (x, y, yaw) in {'left': (0.68, 0.34, 0.35), 'center': (0.72, 0.0, 0.0),
                                  'right': (0.68, -0.34, -0.35)}.items():
            self.declare_parameter(f'ultrasonic_{side}_x', x)
            self.declare_parameter(f'ultrasonic_{side}_y', y)
            self.declare_parameter(f'ultrasonic_{side}_yaw', yaw)

        g = self.get_parameter
        world = g('world_file').value
        self.static_obstacles = load_world_obstacles(world) if world else []
        if self.static_obstacles:
            names = ', '.join(o.name for o in self.static_obstacles)
            self.get_logger().info(
                f'{len(self.static_obstacles)} obstacles lus dans le .sdf : {names}')
        else:
            self.get_logger().warn(f'Aucun obstacle trouvé dans {world!r}')

        self.scene_stale = float(g('scene_stale_timeout').value)
        self.watcher = None
        self._overrides = {}        # {nom: (position, quaternion)} poses plus récentes
        self._override_rev = 0
        self._cache_key = None
        self._cache = list(self.static_obstacles)
        self._names = {o.name for o in self._cache}
        self._top_names = set()
        gz_world = g('gz_world').value or self._world_name(world)
        if g('scene_source').value != 'off' and gz_world:
            self.watcher = SceneWatcher(
                gz_world, period=float(g('scene_poll_period').value),
                log=lambda level, msg: getattr(self.get_logger(), level)(msg))
            self.watcher.start()
        else:
            self.get_logger().warn('Synchronisation avec la scène Gazebo DÉSACTIVÉE')
        pose_topic = g('pose_topic').value
        if pose_topic:
            self.create_subscription(TFMessage, pose_topic, self.poses_cb, qos_profile_sensor_data)

        self.pose = None   # (x, y, yaw)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.lidar_pub = self.create_publisher(LaserScan, g('lidar_topic').value, 10)
        self.us_pub = {s: self.create_publisher(LaserScan, f'/ultrasonic/{s}/scan', 10)
                       for s in SIDES}

        self.static_tf = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = g('lidar_frame').value
        tf.transform.translation.x = float(g('lidar_x').value)
        tf.transform.translation.y = float(g('lidar_y').value)
        tf.transform.rotation.w = 1.0
        self.static_tf.sendTransform(tf)

        self.create_timer(1.0 / float(g('rate').value), self.tick)

    @staticmethod
    def _world_name(world_file):
        try:
            return ET.parse(world_file).getroot().find('world').get('name', '')
        except (OSError, ET.ParseError, AttributeError):
            return ''

    def poses_cb(self, msg):
        """Poses Gazebo (pose/info) : mémorise celles des modèles pour suivre les déplacements."""
        for tf in msg.transforms:
            t, r = tf.transform.translation, tf.transform.rotation
            new = ((t.x, t.y, t.z), (r.x, r.y, r.z, r.w))
            old = self._overrides.get(tf.child_frame_id)
            moved = old is None or max(
                abs(a - b) for a, b in zip(old[0] + old[1], new[0] + new[1])) > 1e-3
            if moved:
                self._overrides[tf.child_frame_id] = new
                self._override_rev += 1

    def current_obstacles(self):
        """Obstacles à jour : scène Gazebo si disponible, sinon ceux du .sdf."""
        if self.watcher is None:
            return self.static_obstacles
        scene, version, age = self.watcher.snapshot()
        if scene is None or age > self.scene_stale:
            return self.static_obstacles
        key = (version, self._override_rev)
        if key != self._cache_key:
            self._cache, ignored = obstacles_from_scene(scene, self._overrides)
            self._cache_key = key
            # une pose de pose/info n'est valable que pour un modèle déjà connu : un objet qui
            # apparaît ou disparaît repart de la pose de la scène (noms réutilisés : box, box_0..)
            top = {str(m.get('name', '')) for m in as_list(scene.get('model'))}
            for name in top ^ self._top_names:
                self._overrides.pop(name, None)
            if top != self._top_names:
                self._top_names = top
                self._cache, ignored = obstacles_from_scene(scene, self._overrides)
            names = {o.name for o in self._cache}
            for name in sorted(names - self._names):
                self.get_logger().info(f'Obstacle détecté : {name}')
            for name in sorted(self._names - names):
                self.get_logger().info(f'Obstacle retiré : {name}')
            if ignored and version != getattr(self, '_ignored_logged', None):
                self._ignored_logged = version
                self.get_logger().warn(f'Géométries non gérées (ignorées) : {ignored}')
            self._names = names
        return self._cache

    def odom_cb(self, msg):
        """Position et cap du bateau (repère odom, origine = point d'apparition)."""
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _scan(self, frame, mount, angle_min, angle_max, samples, rng, plane_z):
        """Balayage depuis un capteur monté en (mx, my, myaw) sur le bateau."""
        x, y, yaw = self.pose
        obstacles = self._tick_obstacles
        mx, my, myaw = mount
        ox = x + mx * math.cos(yaw) - my * math.sin(yaw)
        oy = y + mx * math.sin(yaw) + my * math.cos(yaw)
        inc = (angle_max - angle_min) / max(samples - 1, 1)
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = frame
        scan.angle_min, scan.angle_max, scan.angle_increment = angle_min, angle_max, inc
        scan.range_min, scan.range_max = rng
        scan.scan_time = 1.0 / float(self.get_parameter('rate').value)
        scan.ranges = [
            float(to_sensor_reading(
                cast(ox, oy, yaw + myaw + angle_min + i * inc, obstacles, plane_z),
                rng[0], rng[1]))
            for i in range(samples)]
        return scan

    def tick(self):
        """Publie un balayage LiDAR et un balayage par ultrason."""
        if self.pose is None:
            return
        self._tick_obstacles = self.current_obstacles()    # une seule lecture par cycle
        g = self.get_parameter
        lidar_rng = (float(g('lidar_range_min').value), float(g('lidar_range_max').value))
        n = int(g('lidar_samples').value)
        # 360 faisceaux couvrant [-pi, pi[ (le dernier ne répète pas le premier)
        angle_max = -math.pi + 2.0 * math.pi * (n - 1) / n
        # origine des rayons = lidar_link (même position que la TF statique base_link->lidar_link)
        lidar_mount = (float(g('lidar_x').value), float(g('lidar_y').value), 0.0)
        self.lidar_pub.publish(self._scan(
            g('lidar_frame').value, lidar_mount, -math.pi, angle_max, n, lidar_rng,
            float(g('lidar_plane_z').value)))

        half = float(g('ultrasonic_half_fov').value)
        us_rng = (float(g('ultrasonic_range_min').value), float(g('ultrasonic_range_max').value))
        for side in SIDES:
            mount = tuple(float(g(f'ultrasonic_{side}_{k}').value) for k in ('x', 'y', 'yaw'))
            scan = self._scan(f'ultrasonic_{side}_link', mount, -half, half,
                              int(g('ultrasonic_samples').value), us_rng,
                              float(g('ultrasonic_plane_z').value))
            self.us_pub[side].publish(scan)


def main(args=None):
    """Point d'entrée."""
    rclpy.init(args=args)
    node = SyntheticSensors()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.watcher is not None:
            node.watcher.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
