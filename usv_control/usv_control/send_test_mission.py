#!/usr/bin/env python3
"""Charge une mission de test dans l'autopilote simulé, arme et passe en AUTO.

Usage : ros2 run usv_control send_test_mission [x,y x,y ...]   (mètres, repère du monde)
Sans argument : parcours « anticollision » qui traverse buoy_red_1, crate_1 puis buoy_yellow_1.
"""

import argparse
import sys

import rclpy
from mavros_msgs.msg import Waypoint
from mavros_msgs.srv import CommandBool, SetMode, WaypointPush, WaypointSetCurrent

from usv_control.navigation import xy_to_latlon

# chaque segment passe pile sur un obstacle : (10,6) sur buoy_red_1 (5,3),
# (8,-6) à ~0.7 m de crate_1 (8,-2), (-10,10) sur buoy_yellow_1 (-4,5)
DEFAULT_POINTS = ['10,6', '8,-6', '-10,10']


def _call(node, client, request, label):
    if not client.wait_for_service(timeout_sec=10.0):
        node.get_logger().error(f'Service {label} introuvable : gazebo_fcu_bridge est-il lancé ?')
        sys.exit(1)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    return future.result()


def main(argv=None):
    """Point d'entrée."""
    parser = argparse.ArgumentParser()
    parser.add_argument('points', nargs='*', default=DEFAULT_POINTS, help='x,y en mètres')
    parser.add_argument('--origin-lat', type=float, default=2.94157)
    parser.add_argument('--origin-lon', type=float, default=9.90574)
    parser.add_argument('--no-auto', action='store_true', help='charger sans passer en AUTO')
    args, ros_args = parser.parse_known_args(argv)

    rclpy.init(args=ros_args)
    node = rclpy.create_node('send_test_mission')
    items = [(0.0, 0.0)] + [tuple(float(v) for v in p.split(',')) for p in args.points]
    waypoints = []
    for x, y in items:                      # élément 0 = Home, comme l'interface web
        lat, lon = xy_to_latlon(x, y, args.origin_lat, args.origin_lon)
        waypoints.append(Waypoint(frame=3, command=16, is_current=False, autocontinue=True,
                                  x_lat=lat, y_long=lon, z_alt=0.0))

    req = WaypointPush.Request()
    req.start_index = 0
    req.waypoints = waypoints
    res = _call(node, node.create_client(WaypointPush, '/mavros/mission/push'), req, 'push')
    node.get_logger().info(f'Mission chargée : {res.wp_transfered} éléments {items[1:]}')

    cur = WaypointSetCurrent.Request()
    cur.wp_seq = 1
    set_cur = node.create_client(WaypointSetCurrent, '/mavros/mission/set_current')
    _call(node, set_cur, cur, 'set_current')
    arm = CommandBool.Request()
    arm.value = True
    _call(node, node.create_client(CommandBool, '/mavros/cmd/arming'), arm, 'arming')
    if not args.no_auto:
        mode = SetMode.Request()
        mode.custom_mode = 'AUTO'
        res = _call(node, node.create_client(SetMode, '/mavros/set_mode'), mode, 'set_mode')
        node.get_logger().info('AUTO accepté' if res.mode_sent else 'AUTO REFUSÉ')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
