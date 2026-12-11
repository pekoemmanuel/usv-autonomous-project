#!/usr/bin/env python3
"""Fusionne les 3 capteurs ultrasons (LaserScan Gazebo) en un /scan unique.

Entrées  : /ultrasonic/{left,center,right}/scan  (sensor_msgs/LaserScan)
Sorties  : /scan             (sensor_msgs/LaserScan, repère base_link, 0 = avant)
           /obstacle/status  (std_msgs/String, JSON lisible par l'interface web)

Points clés :
  - l'angle de chaque mesure = angle de montage du capteur + angle du faisceau
    (gauche = angle POSITIF, convention ROS) ;
  - toutes les mesures du capteur sont utilisées (pas seulement la première) ;
  - -inf (obstacle sous la portée minimale) est traité comme un obstacle collé ;
  - un capteur silencieux depuis plus de `stale_timeout` secondes est signalé
    et ignoré (plus de dernière valeur figée).
Les distances sont mesurées depuis les capteurs, à l'étrave (~0.67 m devant base_link).
"""

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from usv_control.scan_fusion import beam_samples, fuse

SIDES = ('left', 'center', 'right')


class UltrasonicToLaserScan(Node):
    """Nœud de fusion des ultrasons."""

    def __init__(self):
        super().__init__('ultrasonic_to_laserscan')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('status_topic', '/obstacle/status')
        self.declare_parameter('scan_frame', 'base_link')
        self.declare_parameter('angle_min', -math.radians(35.0))
        self.declare_parameter('angle_max', math.radians(35.0))
        self.declare_parameter('angle_increment', math.radians(1.0))
        self.declare_parameter('range_min', 0.15)   # = <range><min> du SDF
        self.declare_parameter('range_max', 8.0)    # = <range><max> du SDF
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('stale_timeout', 0.5)
        # Angle de montage de chaque capteur par rapport à l'axe du bateau (rad).
        # Doit correspondre aux <pose> yaw du SDF : gauche +0.35, droite -0.35.
        self.declare_parameter('mount_yaw_left', 0.35)
        self.declare_parameter('mount_yaw_center', 0.0)
        self.declare_parameter('mount_yaw_right', -0.35)

        g = self.get_parameter
        self.frame = g('scan_frame').value
        self.angle_min = float(g('angle_min').value)
        self.angle_max = float(g('angle_max').value)
        self.increment = float(g('angle_increment').value)
        self.range_min = float(g('range_min').value)
        self.range_max = float(g('range_max').value)
        self.stale_timeout = float(g('stale_timeout').value)
        self.mount_yaw = {s: float(g(f'mount_yaw_{s}').value) for s in SIDES}
        self.count = int(round((self.angle_max - self.angle_min) / self.increment)) + 1

        # dernière mesure de chaque capteur : (liste (angle, distance), demi-largeur, heure)
        self.latest = {s: None for s in SIDES}

        for side in SIDES:
            self.create_subscription(
                LaserScan, f'/ultrasonic/{side}/scan',
                lambda msg, s=side: self.scan_cb(msg, s), qos_profile_sensor_data)

        self.pub_scan = self.create_publisher(LaserScan, g('scan_topic').value, 10)
        self.pub_status = self.create_publisher(String, g('status_topic').value, 10)
        self.create_timer(1.0 / float(g('publish_rate').value), self.publish)
        self.get_logger().info(
            f'Fusion ultrasons -> {g("scan_topic").value} '
            f'({math.degrees(self.angle_min):.0f} à {math.degrees(self.angle_max):.0f} deg)')

    def scan_cb(self, msg, side):
        """Mémorise le dernier balayage d'un capteur."""
        samples = beam_samples(
            msg.ranges, msg.angle_min, msg.angle_increment, self.mount_yaw[side],
            self.range_min, self.range_max)
        half_width = max(abs(msg.angle_increment), math.radians(1.0)) / 2.0
        self.latest[side] = (samples, half_width, self.get_clock().now())

    def publish(self):
        """Construit et publie /scan et /obstacle/status."""
        now = self.get_clock().now()
        sensors, stale = {}, []
        for side in SIDES:
            entry = self.latest[side]
            fresh = (entry is not None and
                     (now - entry[2]).nanoseconds * 1e-9 <= self.stale_timeout)
            if fresh:
                sensors[side] = (entry[0], entry[1])
            else:
                sensors[side] = ([], math.radians(1.0))
                stale.append(side)

        ranges, per_sensor = fuse(sensors, self.angle_min, self.increment, self.count)

        scan = LaserScan()
        scan.header.stamp = now.to_msg()
        scan.header.frame_id = self.frame
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_min + (self.count - 1) * self.increment
        scan.angle_increment = self.increment
        scan.scan_time = 0.1
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = [float(r) for r in ranges]   # inf = libre (REP-117)
        scan.intensities = [1.0 if math.isfinite(r) else 0.0 for r in ranges]
        self.pub_scan.publish(scan)

        # Statut JSON : null (pas inf) car JSON ne sait pas écrire l'infini.
        def finite(v):
            return round(v, 2) if math.isfinite(v) else None

        status = String()
        status.data = json.dumps({
            'min': finite(min(per_sensor.values())),
            'left': finite(per_sensor['left']),
            'center': finite(per_sensor['center']),
            'right': finite(per_sensor['right']),
            'range_max': self.range_max,
            'sensors_ok': not stale,
            'stale': stale,
        })
        self.pub_status.publish(status)


def main(args=None):
    """Point d'entrée."""
    rclpy.init(args=args)
    node = UltrasonicToLaserScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
