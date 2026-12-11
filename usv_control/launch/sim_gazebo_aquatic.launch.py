from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
"""Simulation complète de l'USV : Gazebo + capteurs + TF + autopilote simulé + interface web.

Un seul lancement démarre tout :
  Gazebo (monde aquatique) -> ros_gz_bridge -> capteurs (LiDAR + 3 ultrasons)
  -> ultrasonic_to_laserscan (/scan, /obstacle/status) -> gazebo_fcu_bridge (autopilote simulé)
  odom_tf_relay (TF odom->base_link + marqueur RViz) ; rosbridge (9090) ;
  web_video_server (8081) ; serveur web de l'interface (8080) ; slam_toolbox (option).

Arguments utiles :
  sensors:=synthetic|gazebo   synthetic (défaut) = LiDAR/ultrasons par lancer de rayons, sans GPU
                              gazebo = capteurs gpu_lidar de Gazebo (exige ogre2 fonctionnel)
  slam:=true                  lance slam_toolbox sur /lidar/scan (carte sur /map)
  auto_arm:=true              démarre armé en GUIDED (teleop/tests sans interface web)
  use_sim_time:=true|false    horloge de simulation (/clock) pour tous les nœuds (défaut true)

NE PAS lancer en même temps usv_bringup.launch.py (MAVROS/SITL) : les deux publient /mavros/state.

Chaîne de commande (un seul propriétaire de /usv/cmd_vel) :
  interface web / teleop --/cmd_vel--> gazebo_fcu_bridge --/usv/cmd_vel--> Gazebo
"""

import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def _setup(context):
    """Actions qui dépendent de la valeur des arguments."""
    usv_share = get_package_share_directory('usv_control')
    world = LaunchConfiguration('world').perform(context)
    engine = LaunchConfiguration('render_engine').perform(context)
    sensors = LaunchConfiguration('sensors').perform(context)
    use_sim_time = _flag(context, 'use_sim_time')
    sim = {'use_sim_time': use_sim_time}
    auto_arm = _flag(context, 'auto_arm')

    # Le moteur de rendu est écrit dans une copie temporaire du monde (gpu_lidar : ogre2).
    with open(world, encoding='utf-8') as f:
        text = f.read()
    text = re.sub(r'<render_engine>[^<]*</render_engine>',
                  f'<render_engine>{engine}</render_engine>', text)
    world_tmp = os.path.join(tempfile.gettempdir(), f'usv_world_{engine}.sdf')
    with open(world_tmp, 'w', encoding='utf-8') as f:
        f.write(text)

    actions = [ExecuteProcess(cmd=['gz', 'sim', '-r', '-v', '1', world_tmp], output='screen')]

    # --- Pont Gazebo <-> ROS 2 ( [ = Gazebo->ROS, ] = ROS->Gazebo )
    bridge_args = [
        '/usv/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/world/aquatic_obstacles/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
    ]
    if use_sim_time:
        bridge_args.append('/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock')
    if sensors == 'gazebo':       # sinon ces topics sont publiés par synthetic_sensors
        bridge_args += [
            f'/{t}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
            for t in ('ultrasonic/left', 'ultrasonic/center', 'ultrasonic/right', 'lidar')]
    actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge',
                        name='ros_gz_bridge', remappings=[('/world/aquatic_obstacles/pose/info', '/world_poses')], output='screen', arguments=bridge_args))

    if sensors == 'synthetic':
        actions.append(Node(package='usv_control', executable='synthetic_sensors',
                            name='synthetic_sensors', output='screen',
                            parameters=[sim, {'world_file': world}]))

    actions += [
        Node(package='usv_control', executable='ultrasonic_to_laserscan',
             name='ultrasonic_to_laserscan', output='screen', parameters=[sim]),
        Node(package='usv_control', executable='gazebo_fcu_bridge',
             name='gazebo_fcu_bridge', output='screen',
             parameters=[sim, {'initial_armed': auto_arm,
                               'initial_mode': 'HOLD' if auto_arm else 'HOLD'}]),
        Node(package='usv_control', executable='odom_tf_relay',
             name='odom_tf_relay', output='screen', parameters=[sim]),
        Node(package='web_video_server', executable='web_video_server',
             name='web_video_server', output='screen',
             parameters=[{'port': 8081, 'address': '0.0.0.0'}]),
        IncludeLaunchDescription(
            XMLLaunchDescriptionSource(os.path.join(
                get_package_share_directory('rosbridge_server'),
                'launch', 'rosbridge_websocket_launch.xml')),
            launch_arguments={'port': LaunchConfiguration('rosbridge_port'),
                              'address': '0.0.0.0'}.items()),
    ]

    if _flag(context, 'serve_gcs'):
        actions.append(ExecuteProcess(
            cmd=['python3', '-m', 'http.server', LaunchConfiguration('web_port').perform(context),
                 '--bind', '0.0.0.0'],
            cwd=os.path.expanduser(LaunchConfiguration('gcs_dir').perform(context)),
            output='screen'))

    if _flag(context, 'slam'):
        slam_launch = os.path.join(get_package_share_directory('slam_toolbox'),
                                   'launch', 'online_async_launch.py')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'use_sim_time': 'true' if use_sim_time else 'false',
                'slam_params_file': os.path.join(usv_share, 'config', 'slam_params.yaml'),
            }.items()))
    return actions


def generate_launch_description():
    usv_share = get_package_share_directory('usv_control')
    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value=os.path.join(usv_share, 'worlds', 'aquatic_obstacles.sdf'),
            description='Monde SDF Gazebo'),
        DeclareLaunchArgument(
            'render_engine', default_value='ogre2',
            description='ogre2 (requis pour sensors:=gazebo) ou ogre (la caméra marche)'),
        DeclareLaunchArgument('sensors', default_value='synthetic',
                              description='synthetic (sans GPU) ou gazebo (gpu_lidar)'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='Lancer slam_toolbox sur /lidar/scan'),
        DeclareLaunchArgument('auto_arm', default_value='false',
                              description='Démarrer armé en GUIDED (teleop / tests)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('serve_gcs', default_value='true',
                              description="Servir l'interface web USV GCS"),
        DeclareLaunchArgument('gcs_dir', default_value='~/usv-gcs'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        OpaqueFunction(function=_setup),
    ])
