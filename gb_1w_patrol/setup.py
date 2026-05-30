from setuptools import find_packages, setup

package_name = 'gb_1w_patrol'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/patrol_bringup.launch.py',
            'launch/navigation.launch.py',
            'launch/bridges.launch.py',
            'launch/sensors.launch.py',
        ]),
        ('share/' + package_name + '/config', [
            'config/patrol_waypoints.yaml',
            'config/patrol_params.yaml',
            'config/nav2_params.yaml',
        ]),
    ],
    install_requires=['setuptools', 'pyyaml'],
    zip_safe=True,
    maintainer='GB-1W Developer',
    maintainer_email='user@example.com',
    description='GB-1W patrol inspection system based on Navigation2',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'patrol_controller_node = gb_1w_patrol.patrol_controller_node:main',
            'cmd_vel_bridge_node = gb_1w_patrol.cmd_vel_bridge_node:main',
            'odom_bridge_node = gb_1w_patrol.odom_bridge_node:main',
            'inspection_node = gb_1w_patrol.inspection_node:main',
            'safety_monitor_node = gb_1w_patrol.safety_monitor_node:main',
            'keyboard_teleop_node = gb_1w_patrol.keyboard_teleop_node:main',
        ],
    },
)
