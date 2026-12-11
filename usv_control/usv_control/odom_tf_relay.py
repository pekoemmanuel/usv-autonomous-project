#!/usr/bin/env python3
"""Relais /odom -> TF odom->base_link + marqueur RViz (/usv_marker) + tracé (/usv_path)."""

import json
import math
import os

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker


class OdomTfRelay(Node):
    """Publie la TF odom->base_link, le cube du bateau (/usv_marker) et le tracé (/usv_path)."""

    def __init__(self):
        super().__init__('odom_tf_relay')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_marker', True)
        self.declare_parameter('missions_dir', '~/missions_usv')   # trajectoire parcourue
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.missions_dir = os.path.expanduser(str(self.get_parameter('missions_dir').value))
        self._save_failed = False
        self.broadcaster = TransformBroadcaster(self)
        self.marker_pub = self.create_publisher(Marker, '/usv_marker', 10)
        self.path_pub = self.create_publisher(Path, '/usv_path', 10)
        self.path = Path()
        self.path.header.frame_id = 'odom'
        self.last_xy = None
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        if self.get_parameter('publish_marker').value:
            self.create_timer(0.2, self.marker_cb)

    def odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = msg.header.stamp
            tf.header.frame_id = msg.header.frame_id or 'odom'
            tf.child_frame_id = msg.child_frame_id or 'base_link'
            tf.transform.translation.x, tf.transform.translation.y = p.x, p.y
            tf.transform.translation.z = p.z
            tf.transform.rotation.x, tf.transform.rotation.y = q.x, q.y
            tf.transform.rotation.z, tf.transform.rotation.w = q.z, q.w
            self.broadcaster.sendTransform(tf)

        if self.last_xy is None or math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1]) > 0.25:
            self.last_xy = (p.x, p.y)
            ps = PoseStamped()
            ps.header.stamp = msg.header.stamp
            ps.header.frame_id = 'odom'
            ps.pose = msg.pose.pose
            self.path.header.stamp = msg.header.stamp
            self.path.poses.append(ps)
            self.path_pub.publish(self.path)
            self._save_track()

    def _save_track(self):
        """Écrit <missions_dir>/trajectoire_parcourue.json ; une erreur disque ne coupe jamais la TF."""
        if self._save_failed:
            return
        try:
            os.makedirs(self.missions_dir, exist_ok=True)
            with open(os.path.join(self.missions_dir, "trajectoire_parcourue.json"), "w") as f:
                json.dump([{"x": round(pt.pose.position.x, 2), "y": round(pt.pose.position.y, 2)} for pt in self.path.poses], f)
        except OSError as exc:
            self._save_failed = True        # on ne réessaie pas à chaque point
            self.get_logger().warn(f"Trajectoire non sauvegardée ({self.missions_dir}) : {exc}")

    def marker_cb(self):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = Time().to_msg()
        m.ns, m.id, m.type, m.action = 'usv', 0, Marker.CUBE, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = 1.2, 0.6, 0.25
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.7, 1.0, 0.9
        self.marker_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTfRelay()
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
