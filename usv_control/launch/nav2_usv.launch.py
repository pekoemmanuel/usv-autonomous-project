import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    usv_share = get_package_share_directory('usv_control')
    nav2_params = os.path.join(usv_share, 'config', 'nav2_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    autostart = LaunchConfiguration('autostart', default='true')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Utiliser l\'horloge simulation (true en SITL)')
    declare_autostart = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Démarrer automatiquement les nœuds Nav2')
    declare_scan_fusion = DeclareLaunchArgument(
        'start_scan_fusion', default_value='true',
        description='Lancer ultrasonic_to_laserscan (/scan)')

    # --- Nœuds Nav2 ---
    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
                    {'autostart': ParameterValue(autostart, value_type=bool)},
                    {'node_names': ['controller_server',
                                    'smoother_server',
                                    'planner_server',
                                    'behavior_server',
                                    'bt_navigator',
                                    'waypoint_follower',
                                    'velocity_smoother']}],
    )

    # --- Costmaps locaux et globaux (nav2_costmap_2d) ---
    # Dans ROS 2 Jazzy Nav2, les costmaps sont des composants internes
    # gérés directement par controller_server et planner_server.
    # Aucun nœud costmap_2d_node séparé n'est lancé ici.

    # --- Conversion ultrasons -> /scan (pour Nav2) ---
    # Désactiver avec start_scan_fusion:=false si ce nœud tourne déjà ailleurs.
    ultrasonic_to_laserscan = Node(
        package='usv_control',
        executable='ultrasonic_to_laserscan',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_scan_fusion')),
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_autostart,
        declare_scan_fusion,
        SetParameter('use_sim_time', ParameterValue(use_sim_time, value_type=bool)),
        ultrasonic_to_laserscan,
        controller_server,
        planner_server,
        smoother_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        velocity_smoother,
        lifecycle_manager,
    ])
