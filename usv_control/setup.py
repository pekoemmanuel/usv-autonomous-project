from glob import glob
from setuptools import find_packages, setup

package_name = 'usv_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Peko',
    maintainer_email='you@example.com',
    description='Pont de commande sécurisé /cmd_vel vers MAVROS pour USV',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'usv_command_bridge = usv_control.usv_command_bridge:main',
            'odom_cov_fix = usv_control.odom_cov_fix:main',
            'ultrasonic_to_laserscan = usv_control.ultrasonic_to_laserscan:main',
            'synthetic_sensors = usv_control.synthetic_sensors:main',
            'odom_tf_relay = usv_control.odom_tf_relay:main',
            'send_test_mission = usv_control.send_test_mission:main',
            'bathymetric_sonar_sim = usv_control.bathymetric_sonar_sim:main',
            'bathymetry_mapper = usv_control.bathymetry_mapper:main',
            'gazebo_fcu_bridge = usv_control.gazebo_fcu_bridge:main',
        ],
    },
)
