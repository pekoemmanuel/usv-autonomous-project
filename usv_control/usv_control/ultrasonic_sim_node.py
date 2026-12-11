#!/usr/bin/env python3
"""Simule des obstacles flottants devant l'USV en SITL pour tester
l'évitement d'obstacles avec Nav2.

Publie sur 3 topics sensor_msgs/Range :
  /ultrasonic/left   (frame ultrasonic_left_link)
  /ultrasonic/center (frame ultrasonic_center_link)
  /ultrasonic/right  (frame ultrasonic_right_link)

Un obstacle virtuel se déplace lentement devant le bateau ; les mesures
Range descendent à ~1.0 m quand l'obstacle est dans le cône du capteur,
puis remontent à range_max (5.0 m) quand il s'éloigne.
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range


class UltrasonicSimNode(Node):
    def __init__(self):
        super().__init__('ultrasonic_sim_node')

        # Paramètres
        self.declare_parameter('range_max', 5.0)
        self.declare_parameter('field_of_view', 0.5)      # rad
        self.declare_parameter('min_range', 0.2)          # m
        self.declare_parameter('obstacle_distance', 1.0)  # m quand obstacle détecté
        self.declare_parameter('obstacle_speed', 0.1)     # m/s (déplacement de l'obstacle)
        self.declare_parameter('publish_rate', 10.0)      # Hz

        self.range_max = self.get_parameter('range_max').value
        self.field_of_view = self.get_parameter('field_of_view').value
        self.min_range = self.get_parameter('min_range').value
        self.obstacle_distance = self.get_parameter('obstacle_distance').value
        self.obstacle_speed = self.get_parameter('obstacle_speed').value
        self.publish_rate = self.get_parameter('publish_rate').value

        # Position de l'obstacle virtuel (m, par rapport à l'avant du bateau)
        # L'obstacle commence à droite et traverse le champ vers la gauche
        self.obstacle_x = 3.0   # m devant le bateau
        self.obstacle_y = 0.4   # m latéral (départ côté tribord)

        # Publishers Range
        self.pubs = {}
        for side, topic, frame in [
            ('left',   '/ultrasonic/left',   'ultrasonic_left_link'),
            ('center', '/ultrasonic/center', 'ultrasonic_center_link'),
            ('right',  '/ultrasonic/right',  'ultrasonic_right_link'),
        ]:
            self.pubs[side] = self.create_publisher(Range, topic, 10)

        # Timer de publication
        self.timer = self.create_timer(1.0 / self.publish_rate, self.publish_ranges)

        self.get_logger().info(
            'ultrasonic_sim_node démarré : obstacle virtuel à (x=%.1f, y=%.1f) m, '
            'vitesse %.2f m/s' % (self.obstacle_x, self.obstacle_y, self.obstacle_speed)
        )

    def compute_range(self, side: str) -> float:
        """Calcule la distance mesurée par un capteur ultrason donné."""
        # Angles des capteurs par rapport à l'avant du bateau (rad)
        beam_angles = {
            'left':   -math.radians(30.0),
            'center':  0.0,
            'right':  +math.radians(30.0),
        }
        # Positions latérales des capteurs (m)
        beam_y = {
            'left':   +0.25,
            'center':  0.0,
            'right':  -0.25,
        }

        angle = beam_angles[side]
        sensor_y = beam_y[side]

        # Angle auquel l'obstacle est vu depuis ce capteur
        dx = self.obstacle_x
        dy = self.obstacle_y - sensor_y
        if dx <= 0.0:
            return self.range_max  # Obstacle derrière le capteur

        obstacle_angle = math.atan2(dy, dx)
        angle_diff = abs(obstacle_angle - angle)

        # Si l'obstacle est dans le cône du capteur
        if angle_diff <= self.field_of_view / 2.0:
            distance = math.hypot(dx, dy)
            if distance < self.min_range:
                distance = self.min_range
            return distance
        return self.range_max  # Aucun obstacle dans ce faisceau

    def publish_ranges(self):
        """Publie les 3 messages Range avec simulation d'obstacle."""
        now = self.get_clock().now()

        for side in ['left', 'center', 'right']:
            msg = Range()
            msg.header.stamp = now.to_msg()
            msg.header.frame_id = {
                'left':   'ultrasonic_left_link',
                'center': 'ultrasonic_center_link',
                'right':  'ultrasonic_right_link',
            }[side]
            msg.radiation_type = Range.ULTRASOUND
            msg.field_of_view = self.field_of_view
            msg.min_range = self.min_range
            msg.max_range = self.range_max
            msg.range = self.compute_range(side)
            self.pubs[side].publish(msg)

        # Déplacer l'obstacle (traversée de droite à gauche devant le bateau)
        self.obstacle_y -= self.obstacle_speed * (1.0 / self.publish_rate)
        if self.obstacle_y < -0.6:
            self.obstacle_y = 0.6  # Reboucler de l'autre côté


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()