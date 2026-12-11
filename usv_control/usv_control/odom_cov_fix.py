#!/usr/bin/env python3
"""Nœud léger qui corrige les covariances nulles (0.0) publiées par MAVROS
sur /mavros/local_position/odom et /mavros/imu/data.

robot_localization (ekf_filter_node) rejette les messages dont la matrice
de covariance est singulière (tous zéros). Ce nœud remplace les zéros par
0.05 sur la diagonale et republie sur des topics dédiés.

Les abonnements utilisent le QoS sensor data (BEST_EFFORT), identique à
MAVROS. Un abonnement RELIABLE ne reçoit aucun message.

  /mavros/local_position/odom      -> /mavros/local_position/odom_cov_fixed
  /mavros/imu/data                 -> /mavros/imu/data_cov_fixed
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from mavros_msgs.msg import State
from mavros_msgs.srv import StreamRate


COVARIANCE_DEFAULT = 0.05  # Variance par défaut sur la diagonale (m², rad², etc.)


def fix_6x6_covariance(covariance):
    """Remplace une matrice 6x6 toute nulle par 0.05 sur la diagonale."""
    if all(v == 0.0 for v in covariance):
        fixed = [0.0] * 36
        for i in range(6):
            fixed[i * 6 + i] = COVARIANCE_DEFAULT
        return fixed
    return list(covariance)


def fix_3x3_covariance(covariance):
    """Remplace une matrice 3x3 toute nulle par 0.05 sur la diagonale."""
    if all(v == 0.0 for v in covariance):
        fixed = [0.0] * 9
        for i in range(3):
            fixed[i * 3 + i] = COVARIANCE_DEFAULT
        return fixed
    return list(covariance)


class OdomCovFix(Node):
    def __init__(self):
        super().__init__('odom_cov_fix')

        # MAVROS publie l'odom et l'IMU en BEST_EFFORT (sensor data).
        # Un abonnement RELIABLE est incompatible : aucun message n'est livré,
        # et ekf_filter_node ne peut pas publier /odometry/filtered.
        self.sub_odom = self.create_subscription(
            Odometry, '/mavros/local_position/odom', self.odom_cb,
            qos_profile_sensor_data)
        self.sub_imu = self.create_subscription(
            Imu, '/mavros/imu/data', self.imu_cb,
            qos_profile_sensor_data)
        self.sub_state = self.create_subscription(
            State, '/mavros/state', self.state_cb, 10)

        # --- Publications vers les topics corrigés ---
        self.pub_odom = self.create_publisher(
            Odometry, '/mavros/local_position/odom_cov_fixed', 10)
        self.pub_imu = self.create_publisher(
            Imu, '/mavros/imu/data_cov_fixed', 10)

        # --- Client de service pour forcer le stream rate MAVROS ---
        self.stream_rate_client = self.create_client(
            StreamRate, '/mavros/set_stream_rate')
        self._stream_rate_sent = False

        self.get_logger().info(
            'odom_cov_fix démarré : /mavros/local_position/odom et '
            '/mavros/imu/data sont relayés avec covariances corrigées '
            f'(diagonale = {COVARIANCE_DEFAULT}).'
        )

    def odom_cb(self, msg: Odometry):
        """Relaye l'odométrie avec covariances corrigées et frame_id fixé à 'odom'."""
        fixed = Odometry()
        fixed.header = msg.header
        fixed.header.frame_id = 'odom'           # Forçage du repère pour ekf_filter_node
        fixed.child_frame_id = msg.child_frame_id
        fixed.pose.pose = msg.pose.pose
        fixed.pose.covariance = fix_6x6_covariance(msg.pose.covariance)
        fixed.twist.twist = msg.twist.twist
        fixed.twist.covariance = fix_6x6_covariance(msg.twist.covariance)
        self.pub_odom.publish(fixed)

    def imu_cb(self, msg: Imu):
        """Relaye l'IMU avec covariances corrigées et frame_id fixé à 'imu_link'."""
        fixed = Imu()
        fixed.header = msg.header
        fixed.header.frame_id = 'imu_link'       # Forçage du repère pour ekf_filter_node
        fixed.orientation = msg.orientation
        fixed.orientation_covariance = fix_3x3_covariance(
            list(msg.orientation_covariance))
        fixed.angular_velocity = msg.angular_velocity
        fixed.angular_velocity_covariance = fix_3x3_covariance(
            list(msg.angular_velocity_covariance))
        fixed.linear_acceleration = msg.linear_acceleration
        fixed.linear_acceleration_covariance = fix_3x3_covariance(
            list(msg.linear_acceleration_covariance))
        self.pub_imu.publish(fixed)

    def state_cb(self, msg: State):
        """Quand MAVROS se connecte, force le stream rate à 30 Hz sur tous les flux."""
        if msg.connected and not self._stream_rate_sent:
            self._stream_rate_sent = True
            self.get_logger().info('MAVROS connecté — appel de /mavros/set_stream_rate (30 Hz)…')
            self._request_stream_rate()

    def _request_stream_rate(self):
        """Appelle /mavros/set_stream_rate pour activer le flux continu à 30 Hz."""
        if not self.stream_rate_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn(
                '/mavros/set_stream_rate non disponible — le flux MAVLink '
                'risque d\'être intermittent.')
            return
        req = StreamRate.Request()
        req.stream_id = 0          # Tous les flux MAVLink
        req.message_rate = 30      # 30 Hz
        req.on_off = True          # Activer
        future = self.stream_rate_client.call_async(req)
        future.add_done_callback(self._stream_rate_response_cb)

    def _stream_rate_response_cb(self, future):
        try:
            resp = future.result()
            if resp.success:
                self.get_logger().info(
                    '/mavros/set_stream_rate : OK — flux MAVLink à 30 Hz activé.')
            else:
                self.get_logger().warn(
                    '/mavros/set_stream_rate : refusé par MAVROS.')
        except Exception as e:
            self.get_logger().error(f'/mavros/set_stream_rate : erreur {e}')


def main(args=None):
    rclpy.init(args=args)
    node = OdomCovFix()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()