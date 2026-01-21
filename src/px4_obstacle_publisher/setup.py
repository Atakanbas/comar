from setuptools import setup
import os
from glob import glob

package_name = 'px4_obstacle_publisher'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='ROS2 node to convert LaserScan to PX4 ObstacleDistance message',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'scan_to_obstacle_distance = px4_obstacle_publisher.scan_to_obstacle_distance:main',
            'obstacle_distance_inspector = px4_obstacle_publisher.obstacle_distance_inspector:main',
        ],
    },
)



