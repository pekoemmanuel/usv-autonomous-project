import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    usv_share = get_package_share_directory('usv_control')
    mavros_share = get_package_share_directory('mavros')

    # Fichiers de configuration fournis par MAVROS pour ArduPilot
    apm_pluginlists = os.path.join(mavros_share, 'launch', 'apm_pluginlists.yaml')
    apm_config = os.path.join(mavros_share, 'launch', 'apm_config.yaml')
    # Surcharge locale (repère BODY_NED) : chargée en dernier pour primer
    mavros_overrides = os.path.join(usv_share, 'config', 'mavros_overrides.yaml')
    usv_params = os.path.join(usv_share, 'config', 'usv_params.yaml')

    args = [
        DeclareLaunchArgument(
            'fcu_url', default_value='udp://:14551@',
            description='Lien vers le Pixhawk (USB: /dev/ttyACM0:115200, '
                        'UART Pi 5: /dev/ttyAMA0:921600, SITL: udp://:14551@)'),
        DeclareLaunchArgument(
            'gcs_url', default_value='',
            description='Relais MAVLink vers la station sol (ex: udp://@192.168.1.50:14550)'),
        DeclareLaunchArgument('tgt_system', default_value='1'),
        DeclareLaunchArgument('tgt_component', default_value='1'),
        DeclareLaunchArgument(
            'max_linear_speed', default_value='1.5',
            description='Vitesse linéaire max autorisée (m/s)'),
        DeclareLaunchArgument(
            'max_angular_speed', default_value='0.8',
            description='Vitesse angulaire max autorisée (rad/s)'),
        DeclareLaunchArgument(
            'require_armed', default_value='true',
            description='N\'envoyer des consignes que si le véhicule est armé'),
        DeclareLaunchArgument(
            'start_mavros', default_value='true',
            description='Mettre à false si MAVROS tourne déjà ailleurs'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Utiliser l\'horloge simulation (true en SITL)'),
    ]

    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        name='mavros',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_mavros')),
        parameters=[
            {
                'fcu_url': LaunchConfiguration('fcu_url'),
                'gcs_url': LaunchConfiguration('gcs_url'),
                'tgt_system': ParameterValue(LaunchConfiguration('tgt_system'), value_type=int),
                'tgt_component': ParameterValue(LaunchConfiguration('tgt_component'), value_type=int),
                'fcu_protocol': 'v2.0',
                'namespace': 'mavros',      # topics sous /mavros/...
            },
            apm_pluginlists,
            apm_config,
            mavros_overrides,               # en dernier : écrase mav_frame
        ],
    )

    bridge_node = Node(
        package='usv_control',
        executable='usv_command_bridge',
        name='usv_command_bridge',
        output='screen',
        parameters=[
            usv_params,
            {   # Les arguments de lancement priment sur le YAML
                'max_linear_speed': ParameterValue(
                    LaunchConfiguration('max_linear_speed'), value_type=float),
                'max_angular_speed': ParameterValue(
                    LaunchConfiguration('max_angular_speed'), value_type=float),
                'require_armed': ParameterValue(
                    LaunchConfiguration('require_armed'), value_type=bool),
            },
        ],
    )

    # --- Fusion capteurs EKF + arbre des repères TF ---
    ekf_localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(usv_share, 'launch', 'ekf_localization.launch.py')
        ),
        launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
    )

    # --- Navigation autonome Nav2 (costmaps, ultrasons -> /scan, obstacles flottants) ---
    nav2_usv_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(usv_share, 'launch', 'nav2_usv.launch.py')
        ),
        launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
    )

    # --- Sonar bathymétrique + cartographie autonome (étape 4) ---
    bathymetric_sonar_sim_node = Node(
        package='usv_control',
        executable='bathymetric_sonar_sim',
        name='bathymetric_sonar_sim',
        output='screen',
        parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
    )

    bathymetry_mapper_node = Node(
        package='usv_control',
        executable='bathymetry_mapper',
        name='bathymetry_mapper',
        output='screen',
        parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
    )

    return LaunchDescription(args + [
        mavros_node,
        bridge_node,
        ekf_localization_launch,
        nav2_usv_launch,
        bathymetric_sonar_sim_node,
        bathymetry_mapper_node,
    ])
