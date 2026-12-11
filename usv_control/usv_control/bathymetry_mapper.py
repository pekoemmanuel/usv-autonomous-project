#!/usr/bin/env python3
"""Cartographe bathymétrique autonome pour l'USV.

Synchronise trois sources de données :
  - /odometry/filtered        : position (x, y) du bateau en repère odom
  - /mavros/global_position/global : coordonnées GPS (latitude, longitude)
  - /sonar/depth              : profondeur de l'eau mesurée par le sonar

Pour chaque triplet (position + GPS + profondeur) disponible, enregistre une
ligne dans un fichier CSV horodaté situé dans
<data_dir>/bathymetrie_YYYYMMDD_HHMMSS.csv   (data_dir = ~/usv_data par défaut)

Publie également un résumé JSON (std_msgs/String) sur /bathymetry/latest
contenant la profondeur actuelle, les coordonnées GPS et le nombre total de
points enregistrés, pour affichage temps réel sur l'interface web USV GCS.
"""

import csv
import json
import os
from datetime import datetime
from threading import Lock

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, Range
from std_msgs.msg import String

DEFAULT_DATA_DIR = '~/usv_data'      # surchargeable : --ros-args -p data_dir:=/mon/dossier


class BathymetryMapper(Node):
    def __init__(self):
        super().__init__('bathymetry_mapper')
        self.declare_parameter('data_dir', DEFAULT_DATA_DIR)
        self._data_dir = os.path.expanduser(str(self.get_parameter('data_dir').value))

        # Dernières valeurs reçues de chaque source
        self._lock = Lock()
        self._x = None
        self._y = None
        self._lat = None
        self._lon = None
        self._depth = None
        self._depth_stamp = None

        # Fichier CSV de sortie
        self._csv_path = None
        self._csv_file = None
        self._csv_writer = None
        self._point_count = 0
        self._init_csv()

        # Abonnements
        self.sub_odom = self.create_subscription(
            Odometry, '/odometry/filtered', self.odom_cb, 10)
        self.sub_gps = self.create_subscription(
            NavSatFix, '/mavros/global_position/global', self.gps_cb, 10)
        self.sub_gps_raw = self.create_subscription(
            NavSatFix, '/mavros/global_position/raw/fix', self.gps_raw_cb, 10)
        self.sub_depth = self.create_subscription(
            Range, '/sonar/depth', self.depth_cb, 10)

        # Publication du résumé JSON temps réel
        self.pub_latest = self.create_publisher(String, '/bathymetry/latest', 10)

        # Timer de publication du résumé (2 Hz)
        self.timer = self.create_timer(0.5, self.publish_latest)

        self.get_logger().info(
            f'bathymetry_mapper démarré : données enregistrées dans {self._csv_path}'
        )

    def _init_csv(self):
        """Crée le dossier data et initialise le fichier CSV horodaté."""
        os.makedirs(self._data_dir, exist_ok=True)
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        filename = f'bathymetrie_{timestamp}.csv'
        self._csv_path = os.path.join(self._data_dir, filename)
        self._csv_file = open(self._csv_path, mode='w', newline='')
        self._csv_writer = csv.writer(self._csv_file)
        # En-tête du CSV
        self._csv_writer.writerow([
            'timestamp', 'latitude', 'longitude', 'x_odom', 'y_odom', 'profondeur_m'
        ])
        self._csv_file.flush()
        self.get_logger().info(f'Fichier CSV créé : {self._csv_path}')

    def odom_cb(self, msg: Odometry):
        with self._lock:
            self._x = msg.pose.pose.position.x
            self._y = msg.pose.pose.position.y
        self._try_record()

    def gps_cb(self, msg: NavSatFix):
        with self._lock:
            self._lat = msg.latitude
            self._lon = msg.longitude
        self._try_record()

    def gps_raw_cb(self, msg: NavSatFix):
        """Secours GPS : /mavros/global_position/raw/fix."""
        with self._lock:
            if self._lat is None or self._lon is None:
                self._lat = msg.latitude
                self._lon = msg.longitude
        self._try_record()

    def depth_cb(self, msg: Range):
        """Dès qu'un message /sonar/depth arrive, enregistre immédiatement
        une ligne CSV avec la dernière position connue (odom + GPS),
        sans attendre une synchronisation stricte des timestamps."""
        with self._lock:
            self._depth = msg.range
            self._depth_stamp = msg.header.stamp
        self._try_record()

    def _try_record(self):
        """Enregistre un point dès que /sonar/depth a été reçu, même si le GPS
        est encore indisponible (lat/lon mis à 0.0 en attendant)."""
        with self._lock:
            if self._x is None or self._y is None:
                return
            if self._depth is None:
                return

            x = self._x
            y = self._y
            lat = self._lat if self._lat is not None else 0.0
            lon = self._lon if self._lon is not None else 0.0
            depth = self._depth

            # Timestamp ISO depuis l'en-tête du dernier message sonar,
            # sinon l'heure système
            if self._depth_stamp is not None:
                ts_sec = self._depth_stamp.sec
                ts_nanosec = self._depth_stamp.nanosec
                iso_ts = datetime.utcfromtimestamp(
                    ts_sec + ts_nanosec / 1e9).isoformat() + 'Z'
            else:
                iso_ts = datetime.utcnow().isoformat() + 'Z'

        # Écriture immédiate + flush après chaque ligne
        self._csv_writer.writerow([
            iso_ts, f'{lat:.8f}', f'{lon:.8f}',
            f'{x:.4f}', f'{y:.4f}', f'{depth:.3f}'
        ])
        self._csv_file.flush()
        self._point_count += 1
        self.get_logger().debug(
            f'Point bathymétrique enregistré : lat={lat:.6f}, lon={lon:.6f}, '
            f'profondeur={depth:.2f} m (total={self._point_count})'
        )

    def publish_latest(self):
        """Publie le résumé JSON sur /bathymetry/latest."""
        with self._lock:
            depth = self._depth
            lat = self._lat
            lon = self._lon
            count = self._point_count

        msg = String()
        msg.data = json.dumps({
            'timestamp': datetime.utcnow().isoformat() + 'Z',
            'profondeur_m': round(depth, 3) if depth is not None else None,
            'latitude': round(lat, 8) if lat is not None else None,
            'longitude': round(lon, 8) if lon is not None else None,
            'points_enregistres': count,
        })
        self.pub_latest.publish(msg)

    def destroy_node(self):
        if self._csv_file is not None:
            self._csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BathymetryMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()