#!/usr/bin/env python3
"""Simulation d'un sonar bathymétrique (équivalent Blue Robotics Ping2)
pour les tests SITL avant l'achat du capteur physique.

S'abonne à /odometry/filtered pour connaître la position (x, y) du bateau
et publie à 5 Hz la profondeur de l'eau sur /sonar/depth.

Le relief sous-marin est simulé par une combinaison de fonctions sinusoïdales
qui crée un fond continu et réaliste, variant entre 2.0 m et 12.0 m de
profondeur selon les coordonnées (x, y) du bateau.
"""

import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range


class BathymetricSonarSim(Node):
    def __init__(self):
        super().__init__('bathymetric_sonar_sim')

        # Position actuelle du bateau (en mètres, repère odom)
        self.x = 0.0
        self.y = 0.0

        # Abonnement à l'odométrie filtrée (position du bateau)
        self.sub_odom = self.create_subscription(
            Odometry, '/odometry/filtered', self.odom_cb, 10)

        # Publication de la profondeur sonar
        self.pub_depth = self.create_publisher(Range, '/sonar/depth', 10)

        # Timer de publication à 5 Hz
        self.timer = self.create_timer(0.2, self.publish_depth)

        self.get_logger().info(
            'bathymetric_sonar_sim démarré : publication de /sonar/depth '
            'à 5 Hz (frame sonar_link, range 0.2-50.0 m).'
        )

    def odom_cb(self, msg: Odometry):
        """Met à jour la position (x, y) du bateau depuis /odometry/filtered."""
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

    def compute_depth(self, x: float, y: float) -> float:
        """Calcule une profondeur réaliste (2.0 - 12.0 m) selon (x, y).

        Le relief est composé de plusieurs ondes sinusoïdales superposées
        pour créer un fond sous-marin continu et crédible.
        """
        # Onde principale (longueur d'onde ~20 m)
        wave1 = 3.0 * math.sin(x * 0.3) * math.cos(y * 0.3)
        # Onde secondaire plus courte (longueur d'onde ~8 m)
        wave2 = 1.5 * math.sin(x * 0.8 + y * 0.4)
        # Onde tertiaire pour le relief local
        wave3 = 0.8 * math.sin(x * 1.5 - y * 0.7)
        # Fond marin de base à 6.0 m
        base = 6.0
        depth = base + wave1 + wave2 + wave3
        # Clamp entre 2.0 m et 12.0 m
        return max(2.0, min(12.0, depth))

    def publish_depth(self):
        """Publie la profondeur simulée sur /sonar/depth."""
        depth = self.compute_depth(self.x, self.y)

        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'sonar_link'
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = 0.3  # cône d'environ 17°
        msg.min_range = 0.2
        msg.max_range = 50.0
        msg.range = float(depth)

        self.pub_depth.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BathymetricSonarSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()