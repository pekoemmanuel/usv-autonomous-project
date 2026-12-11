#!/usr/bin/env python3
"""Pilote automatique simulé (remplace le Pixhawk/MAVROS en simulation Gazebo).

Rôle : imiter ce que fait ArduRover, avec UN SEUL propriétaire de la commande
envoyée à Gazebo (/usv/cmd_vel) :

  mode HOLD (ou désarmé) -> arrêt immédiat, /cmd_vel et mission ignorés
  mode GUIDED            -> suit /cmd_vel (manettes de l'interface), avec rampe
  mode AUTO              -> suit les waypoints poussés par /mavros/mission/push,
                            contourne les obstacles vus dans /scan

Topics publiés  : /mavros/state, /mavros/battery, /mavros/global_position/{global,local,
                  compass_hdg}, /bathymetry/latest, /mission/status, /usv/cmd_vel
Topics écoutés  : /odom, /scan, /cmd_vel
Services        : /mavros/set_mode, /mavros/cmd/arming, /mavros/mission/{push,clear,
                  set_current}, /mavros/param/set
"""

import json
import math
import os
from datetime import datetime, timezone

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from mavros_msgs.msg import Waypoint
from nav_msgs.msg import Path
from rclpy.time import Time
from visualization_msgs.msg import Marker
from mavros_msgs.msg import State
from mavros_msgs.srv import (CommandBool, ParamSet, SetMode, WaypointClear,
                             WaypointPush, WaypointSetCurrent)
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, LaserScan, NavSatFix
from std_msgs.msg import Float64, String

from usv_control.motion import clamp, ramp_toward
from usv_control.navigation import (AvoidState, NavParams, analyze_scan, avoid,
                                    goto_command, latlon_to_xy, xy_to_latlon)

VALID_MODES = ('HOLD', 'GUIDED', 'AUTO')


class GazeboFcuBridge(Node):
    """Autopilote simulé : état MAVLink, arbitrage des commandes, mission AUTO."""

    def __init__(self):
        super().__init__('gazebo_fcu_bridge')

        # ------------------------------------------------------------ paramètres
        self.declare_parameter('missions_dir', '~/missions_usv')   # sauvegarde des missions
        self.declare_parameter('origin_lat', 2.94157)        # large de Kribi
        self.declare_parameter('origin_lon', 9.90574)
        self.declare_parameter('manual_max_linear', 3.0)    # m/s en GUIDED
        self.declare_parameter('manual_max_angular', 0.8)   # rad/s
        self.declare_parameter('auto_max_linear', 1.5)      # m/s en AUTO
        self.declare_parameter('auto_max_angular', 0.8)
        self.declare_parameter('linear_accel', 1.2)         # m/s² (anti à-coups)
        self.declare_parameter('linear_decel', 2.0)
        self.declare_parameter('angular_accel', 1.2)        # rad/s²
        self.declare_parameter('angular_decel', 2.0)
        self.declare_parameter('cmd_timeout', 0.5)          # s sans /cmd_vel -> arrêt
        self.declare_parameter('wp_radius', 1.5)            # m : waypoint atteint
        self.declare_parameter('stop_dist', 0.8)            # m : arrêt devant obstacle
        self.declare_parameter('slow_dist', 2.5)            # m : début de l'évitement
        self.declare_parameter('require_scan_in_auto', True)
        self.declare_parameter('scan_timeout', 1.0)         # s
        self.declare_parameter('initial_armed', False)      # True : tests sans interface web
        self.declare_parameter('initial_mode', 'HOLD')

        g = self.get_parameter
        self.missions_dir = os.path.expanduser(str(g('missions_dir').value))
        self.origin_lat = float(g('origin_lat').value)
        self.origin_lon = float(g('origin_lon').value)
        self.man_lin = float(g('manual_max_linear').value)
        self.man_ang = float(g('manual_max_angular').value)
        self.lin_acc = float(g('linear_accel').value)
        self.lin_dec = float(g('linear_decel').value)
        self.ang_acc = float(g('angular_accel').value)
        self.ang_dec = float(g('angular_decel').value)
        self.cmd_timeout = float(g('cmd_timeout').value)
        self.wp_radius = float(g('wp_radius').value)
        self.require_scan = bool(g('require_scan_in_auto').value)
        self.scan_timeout = float(g('scan_timeout').value)
        self.nav = NavParams(
            max_linear=float(g('auto_max_linear').value),
            max_angular=float(g('auto_max_angular').value),
            stop_dist=float(g('stop_dist').value),
            slow_dist=float(g('slow_dist').value))

        # ----------------------------------------------------------------- état
        # Par défaut comme un vrai Pixhawk : désarmé et en HOLD au démarrage
        self.armed = bool(g('initial_armed').value)
        mode0 = str(g('initial_mode').value).upper()
        self.mode = mode0 if mode0 in ('HOLD', 'GUIDED') else 'HOLD'
        self.x = self.y = self.yaw = self.speed = 0.0
        self.waypoints = []         # index 0 = Home (convention de l'interface)
        self.wp_idx = 0
        self.out_lin = self.out_ang = 0.0     # sortie lissée envoyée à Gazebo
        self.manual = (0.0, 0.0)
        self.manual_time = None
        self.scan = None
        self.scan_time = None
        self.avoid_state = AvoidState()
        self.avoid_status = 'clear'
        self.note = ''
        self.points_count = 0
        self.last_tick = self.get_clock().now()

        # ------------------------------------------------------- simulation virtuelle
        self.declare_parameter('sim_speed_factor', 1.0)
        self.declare_parameter('virtual_mode', False)
        self.sim_speed_factor = float(g('sim_speed_factor').value)
        self.virtual_mode = bool(g('virtual_mode').value)
        self.virtual_x = self.x
        self.virtual_y = self.y
        self.create_subscription(String, '/simulation/control', self.sim_control_cb, 10)

        # --------------------------------------------------------------- liaisons
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.state_pub = self.create_publisher(State, '/mavros/state', qos)
        self.batt_pub = self.create_publisher(BatteryState, '/mavros/battery', qos)
        self.hdg_pub = self.create_publisher(Float64, '/mavros/global_position/compass_hdg', qos)
        self.gps_pub = self.create_publisher(NavSatFix, '/mavros/global_position/global', qos)
        self.local_pub = self.create_publisher(Odometry, '/mavros/global_position/local', qos)
        self.bathy_pub = self.create_publisher(String, '/bathymetry/latest', qos)
        self.mission_pub = self.create_publisher(String, '/mission/status', qos)
        self.cmd_pub = self.create_publisher(Twist, '/usv/cmd_vel', 10)   # -> Gazebo

        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self.manual_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_pose_cb, 10)
        self.create_subscription(PointStamped, '/clicked_point', self.clicked_point_cb, 10)
        self.plan_pub = self.create_publisher(Path, '/usv_mission_plan', 10)
        self.target_pub = self.create_publisher(Marker, '/usv_next_target', 10)

        self.create_service(SetMode, '/mavros/set_mode', self.set_mode_cb)
        self.create_service(CommandBool, '/mavros/cmd/arming', self.arming_cb)
        self.create_service(WaypointPush, '/mavros/mission/push', self.wp_push_cb)
        self.create_service(WaypointClear, '/mavros/mission/clear', self.wp_clear_cb)
        self.create_service(WaypointSetCurrent, '/mavros/mission/set_current',
                            self.wp_set_current_cb)
        self.create_service(ParamSet, '/mavros/param/set', self.param_set_cb)

        self.create_timer(0.05, self.control_cb)     # 20 Hz : commande
        self.create_timer(0.1, self.telemetry_cb)    # 10 Hz : télémétrie
        self.create_timer(0.2, self.publish_mission_viz)
        self.get_logger().info(
            'Autopilote simulé prêt (HOLD, désarmé) : /cmd_vel -> GUIDED, waypoints -> AUTO')

    def _save_mission_file(self):
        """Sauvegarde la mission dans <missions_dir>/derniere_mission.json (jamais bloquant)."""
        pts = []
        for i, wp in enumerate(self.waypoints):
            x, y = latlon_to_xy(wp.x_lat, wp.y_long, self.origin_lat, self.origin_lon)
            pts.append({"seq": i, "lat": round(wp.x_lat, 7), "lon": round(wp.y_long, 7), "x": round(x, 2), "y": round(y, 2)})
        path = os.path.join(self.missions_dir, "derniere_mission.json")
        try:
            os.makedirs(self.missions_dir, exist_ok=True)
            with open(path, "w") as f:
                json.dump({"origin": [self.origin_lat, self.origin_lon], "waypoints": pts}, f, indent=2)
        except OSError as exc:      # dossier non inscriptible : la mission continue quand même
            self.get_logger().warn(f"Mission non sauvegardée ({path}) : {exc}")
            return
        self.get_logger().info(f"💾 Mission sauvegardée ({len(pts)} points) -> {path}")

    def goal_pose_cb(self, msg):
        lat, lon = xy_to_latlon(msg.pose.position.x, msg.pose.position.y, self.origin_lat, self.origin_lon)
        h_lat, h_lon = xy_to_latlon(self.x, self.y, self.origin_lat, self.origin_lon)
        self.waypoints = [Waypoint(x_lat=h_lat, y_long=h_lon), Waypoint(x_lat=lat, y_long=lon)]
        self.wp_idx = 1
        self.armed = True
        self.mode = 'AUTO'
        self.avoid_state.reset()
        self._save_mission_file()
        self.get_logger().info(f'RViz Goal Pose -> Mission AUTO vers ({msg.pose.position.x:.1f}, {msg.pose.position.y:.1f})')

    def clicked_point_cb(self, msg):
        lat, lon = xy_to_latlon(msg.point.x, msg.point.y, self.origin_lat, self.origin_lon)
        if not self.waypoints or (self.mode == 'AUTO' and self.wp_idx >= len(self.waypoints)):
            h_lat, h_lon = xy_to_latlon(self.x, self.y, self.origin_lat, self.origin_lon)
            self.waypoints = [Waypoint(x_lat=h_lat, y_long=h_lon)]
            self.wp_idx = 1
        self.waypoints.append(Waypoint(x_lat=lat, y_long=lon))
        self.armed = True
        self.mode = 'HOLD'
        self._save_mission_file()
        self._save_mission_file()
        self.get_logger().info(f'RViz Waypoint ajouté ({msg.point.x:.1f}, {msg.point.y:.1f}) -> Total: {len(self.waypoints)-1}')

    def publish_mission_viz(self):
        now = Time().to_msg()
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = now
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = now
        m.ns, m.id, m.type = 'target', 0, Marker.SPHERE
        if self.mode in ('AUTO', 'HOLD') and 0 <= self.wp_idx < len(self.waypoints):
            p0 = PoseStamped()
            p0.header = path.header
            p0.pose.position.x, p0.pose.position.y = self.x, self.y
            path.poses.append(p0)
            for i in range(self.wp_idx, len(self.waypoints)):
                wx, wy = latlon_to_xy(self.waypoints[i].x_lat, self.waypoints[i].y_long, self.origin_lat, self.origin_lon)
                ps = PoseStamped()
                ps.header = path.header
                ps.pose.position.x, ps.pose.position.y = wx, wy
                path.poses.append(ps)
            tx, ty = self._current_waypoint_xy()
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = tx, ty, 0.3
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.75
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.25, 0.1, 0.95
        else:
            m.action = Marker.DELETE
        self.plan_pub.publish(path)
        self.target_pub.publish(m)

    # ------------------------------------------------------------------ services
    def set_mode_cb(self, request, response):
        """Changement de mode ; HOLD coupe immédiatement les moteurs."""
        mode = request.custom_mode.upper()
        if mode not in VALID_MODES:
            self.get_logger().warn(f'Mode refusé : {mode!r} (acceptés : {VALID_MODES})')
            response.mode_sent = False
            return response
        if mode == 'AUTO' and len(self.waypoints) == 0:
            self.get_logger().warn('Mode AUTO refusé : aucune mission chargée')
            response.mode_sent = False
            return response
        self.mode = mode
        self.avoid_state.reset()
        self.avoid_status = 'clear'
        self.note = ''
        if mode == 'HOLD':
            self.stop_now()
        self.get_logger().info(f'Mode : {mode}')
        response.mode_sent = True
        return response

    def arming_cb(self, request, response):
        """Armement/désarmement ; le désarmement coupe immédiatement les moteurs."""
        self.armed = bool(request.value)
        if not self.armed:
            self.stop_now()
        self.get_logger().info(f'Armement : {self.armed}')
        response.success = True
        response.result = 0
        return response

    def wp_push_cb(self, request, response):
        """Charge une mission ; l'élément 0 est le Home, on démarre au suivant."""
        self.waypoints = list(request.waypoints)
        self.wp_idx = 1 if len(self.waypoints) > 1 else 0
        response.success = True
        response.wp_transfered = len(self.waypoints)
        self._save_mission_file()
        self.get_logger().info(f'{len(self.waypoints)} éléments de mission reçus')
        return response

    def wp_clear_cb(self, request, response):
        """Efface la mission."""
        self.waypoints = []
        self.wp_idx = 0
        response.success = True
        return response

    def wp_set_current_cb(self, request, response):
        """Choisit le waypoint courant."""
        seq = int(request.wp_seq)
        response.success = 0 <= seq < len(self.waypoints)
        if response.success:
            self.wp_idx = seq
        return response

    def param_set_cb(self, request, response):
        """Paramètres SITL factices (bouton « recharge batterie » de l'interface)."""
        response.success = True
        response.value = request.value
        return response

    # ------------------------------------------------------------- simulation virtuelle
    CITIES = {
        'douala': (4.0511, 9.7679),
        'yaounde': (3.8667, 11.5167),
        'garoua': (9.3013, 13.3967),
        'maroua': (10.6000, 14.3167),
        'bamenda': (5.9556, 10.1532),
        'buéa': (4.1536, 9.2489),
    }

    def sim_control_cb(self, msg):
        """Commande de simulation virtuelle depuis l'interface web."""
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if 'virtual_mode' in data:
            self.virtual_mode = bool(data['virtual_mode'])
            if self.virtual_mode:
                self.virtual_x = self.x
                self.virtual_y = self.y
        if 'speed_factor' in data:
            self.sim_speed_factor = float(data['speed_factor'])
        if 'goto_city' in data:
            self.set_city_waypoint(data['goto_city'])
        self.get_logger().info(f'Contrôle simulation : {data}')

    def set_city_waypoint(self, city):
        """Définit une mission vers une ville prédéfinie."""
        city = city.lower()
        if city not in self.CITIES:
            self.get_logger().warn(f'Ville inconnue : {city}')
            return
        lat, lon = self.CITIES[city]
        self.waypoints = [
            Waypoint(x_lat=self.origin_lat, y_long=self.origin_lon),
            Waypoint(x_lat=lat, y_long=lon),
        ]
        self.wp_idx = 1
        self.armed = True
        self.mode = 'AUTO'
        self.avoid_state.reset()
        self._save_mission_file()
        self.get_logger().info(f'Mission vers {city} ({lat}, {lon})')

    # ----------------------------------------------------------------- capteurs
    def odom_cb(self, msg):
        """Position, cap et vitesse issus de Gazebo (ignorés en mode virtuel)."""
        if self.virtual_mode:
            return
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def scan_cb(self, msg):
        """Analyse le /scan fusionné (distances par secteur)."""
        self.scan = analyze_scan(msg.ranges, msg.angle_min, msg.angle_increment, self.nav)
        self.scan_time = self.get_clock().now()

    def manual_cb(self, msg):
        """Consigne manuelle de l'interface (utilisée seulement en GUIDED)."""
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.manual = (msg.linear.x, msg.angular.z)
            self.manual_time = self.get_clock().now()

    # ----------------------------------------------------------------- commande
    def stop_now(self):
        """Arrêt franc : sortie à zéro, sans rampe, publié tout de suite."""
        self.out_lin = self.out_ang = 0.0
        self.avoid_state.reset()
        self.avoid_status = 'clear'
        self.cmd_pub.publish(Twist())

    def _age(self, stamp, now):
        return float('inf') if stamp is None else (now - stamp).nanoseconds * 1e-9

    def _scan_fresh(self, now):
        return self.scan is not None and self._age(self.scan_time, now) <= self.scan_timeout

    def _guided_target(self, now):
        """Consigne manuelle bornée ; nulle si /cmd_vel est périmé."""
        if self._age(self.manual_time, now) > self.cmd_timeout:
            return 0.0, 0.0
        lin, ang = self.manual
        return (clamp(lin, -self.man_lin, self.man_lin),
                clamp(ang, -self.man_ang, self.man_ang))

    def _current_waypoint_xy(self):
        wp = self.waypoints[self.wp_idx]
        return latlon_to_xy(wp.x_lat, wp.y_long, self.origin_lat, self.origin_lon)

    def _auto_target(self, now, dt):
        """Consigne de mission : suivi du waypoint courant + évitement."""
        if self.wp_idx >= len(self.waypoints):
            self.note = 'Mission terminée'
            self.get_logger().info('Mission terminée -> HOLD')
            self.mode = 'HOLD'
            self.stop_now()
            return None
        if self.require_scan and not self._scan_fresh(now):
            self.note = 'Capteurs ultrasons indisponibles : bateau arrêté'
            self.get_logger().warn(self.note, throttle_duration_sec=5.0)
            self.avoid_status = 'clear'
            return 0.0, 0.0
        self.note = ''

        tx, ty = self._current_waypoint_xy()
        dx, dy = tx - self.x, ty - self.y
        if math.hypot(dx, dy) < self.wp_radius:
            self.get_logger().info(f'Waypoint {self.wp_idx} atteint')
            self.wp_idx += 1
            self.avoid_state.reset()
            return 0.0, 0.0
        lin, ang, err = goto_command(dx, dy, self.yaw, self.nav)
        if self._scan_fresh(now):
            lin, ang, self.avoid_status = avoid(
                lin, ang, err, self.scan, dt, self.nav, self.avoid_state)
        return lin, ang

    def control_cb(self):
        """Boucle 20 Hz : choisit la consigne selon le mode, lisse, publie."""
        now = self.get_clock().now()
        dt = clamp((now - self.last_tick).nanoseconds * 1e-9, 0.0, 0.2)
        self.last_tick = now

        # --- MODE VIRTUEL ACCÉLÉRÉ ---
        if self.virtual_mode and self.mode == 'AUTO':
            if self.wp_idx >= len(self.waypoints):
                self.mode = 'HOLD'
                self.stop_now()
                return
            tx, ty = self._current_waypoint_xy()
            dx, dy = tx - self.virtual_x, ty - self.virtual_y
            dist = math.hypot(dx, dy)
            if dist < self.wp_radius:
                self.get_logger().info(f'Waypoint {self.wp_idx} atteint (virtuel)')
                self.wp_idx += 1
                if self.wp_idx >= len(self.waypoints):
                    self.mode = 'HOLD'
                    self.stop_now()
                    return
                tx, ty = self._current_waypoint_xy()
                dx, dy = tx - self.virtual_x, ty - self.virtual_y
                dist = math.hypot(dx, dy)
            if dist > 0:
                step = self.nav.max_linear * self.sim_speed_factor * dt
                ratio = min(step / dist, 1.0)
                self.virtual_x += dx * ratio
                self.virtual_y += dy * ratio
            # Appliquer la position virtuelle aux variables publiées (télémétrie, carte)
            self.x = self.virtual_x
            self.y = self.virtual_y
            return

        # --- MODE RÉEL (Gazebo) ---
        if not self.armed or self.mode not in ('GUIDED', 'AUTO'):
            self.stop_now()                       # HOLD / désarmé : aucune commande ne passe
            return
        if self.mode == 'GUIDED':
            self.avoid_status = 'clear'
            target = self._guided_target(now)
        else:
            target = self._auto_target(now, dt)
        if target is None:                        # fin de mission
            return
        self.out_lin = ramp_toward(self.out_lin, target[0], self.lin_acc, self.lin_dec, dt)
        self.out_ang = ramp_toward(self.out_ang, target[1], self.ang_acc, self.ang_dec, dt)
        cmd = Twist()
        cmd.linear.x = float(self.out_lin)
        cmd.angular.z = float(self.out_ang)
        self.cmd_pub.publish(cmd)

    # ---------------------------------------------------------------- télémétrie
    def telemetry_cb(self):
        """Publie état, batterie, cap, GPS, bathymétrie et statut de mission."""
        now = self.get_clock().now()
        stamp = now.to_msg()

        st = State()
        st.header.stamp = stamp
        st.connected = True
        st.armed = self.armed
        st.mode = self.mode
        self.state_pub.publish(st)

        bat = BatteryState()
        bat.header.stamp = stamp
        bat.voltage = 16.8
        bat.percentage = 1.0
        bat.present = True
        self.batt_pub.publish(bat)

        hdg = Float64()
        hdg.data = float((90.0 - math.degrees(self.yaw)) % 360.0)
        self.hdg_pub.publish(hdg)

        lat, lon = xy_to_latlon(self.x, self.y, self.origin_lat, self.origin_lon)
        gps = NavSatFix()
        gps.header.stamp = stamp
        gps.header.frame_id = 'gps_link'
        gps.latitude = lat
        gps.longitude = lon
        self.gps_pub.publish(gps)

        loc = Odometry()
        loc.header.stamp = stamp
        loc.header.frame_id = 'odom'
        loc.pose.pose.position.x = self.x
        loc.pose.pose.position.y = self.y
        loc.twist.twist.linear.x = self.speed
        self.local_pub.publish(loc)

        depth = round(5.5 + 2.5 * math.sin(self.x * 0.25) * math.cos(self.y * 0.25), 2)
        self.points_count += 1
        bathy = String()
        bathy.data = json.dumps({
            'timestamp': datetime.now(timezone.utc).isoformat(),
            'profondeur_m': depth,
            'latitude': round(lat, 7),
            'longitude': round(lon, 7),
            'points_enregistres': self.points_count,
        })
        self.bathy_pub.publish(bathy)

        first = 1 if len(self.waypoints) > 1 else 0
        distance = None
        if self.mode == 'AUTO' and self.wp_idx < len(self.waypoints):
            tx, ty = self._current_waypoint_xy()
            distance = round(math.hypot(tx - self.x, ty - self.y), 1)
        mission = String()
        mission.data = json.dumps({
            'mode': self.mode,
            'wp_index': min(self.wp_idx - first + 1, max(len(self.waypoints) - first, 0)),
            'wp_total': max(len(self.waypoints) - first, 0),
            'distance_m': distance,
            'avoidance': self.avoid_status,
            'scan_ok': self._scan_fresh(now),
            'note': self.note,
        })
        self.mission_pub.publish(mission)


def main(args=None):
    """Point d'entrée."""
    rclpy.init(args=args)
    node = GazeboFcuBridge()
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
