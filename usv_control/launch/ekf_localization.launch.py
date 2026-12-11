import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    usv_share = get_package_share_directory('usv_control')
    ekf_params = os.path.join(usv_share, 'config', 'ekf.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Utiliser l\'horloge simulation (true en SITL)'
    )

    # --- Nœud de correction des covariances MAVROS (odom + IMU) ---
    # Remplace les covariances nulles (0.0) par 0.05 sur la diagonale
    # pour éviter que robot_localization rejette les messages.
    odom_cov_fix_node = Node(
        package='usv_control',
        executable='odom_cov_fix',
        name='odom_cov_fix',
        output='screen',
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    # --- Nœud EKF de fusion capteurs (odom MAVROS + IMU 9 axes) ---
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_params,
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}
        ],
        remappings=[
            ('odometry/filtered', '/odometry/filtered'),
        ]
    )

    # --- Arbre des repères (TF) du robot USV ---
    # Chaîne complète pour Nav2 : map -> odom -> base_link -> capteurs
    tf_static_map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map_to_odom',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
    )

    # Tous les repères sont déclarés statiques par rapport à base_link (centre de la coque).
    tf_static_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_imu',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'imu_link'],
    )

    tf_static_gps = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_gps',
        arguments=['0.5', '0.0', '0.4', '0', '0', '0', 'base_link', 'gps_link'],
    )

    tf_static_sonar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_sonar',
        arguments=['0.0', '0.0', '-0.3', '0', '0', '0', 'base_link', 'sonar_link'],
    )

    tf_static_us_left = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_ultrasonic_left',
        arguments=['0.6', '0.25', '0.15', '0', '0', '0', 'base_link', 'ultrasonic_left_link'],
    )

    tf_static_us_center = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_ultrasonic_center',
        arguments=['0.7', '0.0', '0.15', '0', '0', '0', 'base_link', 'ultrasonic_center_link'],
    )

    tf_static_us_right = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_ultrasonic_right',
        arguments=['0.6', '-0.25', '0.15', '0', '0', '0', 'base_link', 'ultrasonic_right_link'],
    )

    return LaunchDescription([
        declare_use_sim_time,
        odom_cov_fix_node,
        ekf_node,
        tf_static_map_to_odom,
        tf_static_imu,
        tf_static_gps,
        tf_static_sonar,
        tf_static_us_left,
        tf_static_us_center,
        tf_static_us_right,
    ])
