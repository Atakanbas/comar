from setuptools import setup

package_name = 'enelsis_px4_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/dds_topics.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='PX4 to ROS2 IMU bridge with QoS BEST_EFFORT',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'px4_to_imu_bridge = enelsis_px4_bridge.px4_to_imu_bridge:main',
            'cmd_vel_to_px4_bridge = enelsis_px4_bridge.cmd_vel_to_px4_bridge:main',
            'simple_obstacle_stop = enelsis_px4_bridge.simple_obstacle_stop:main',
            'wheel_encoders_monitor = enelsis_px4_bridge.wheel_encoders_monitor:main',
            'wheel_odometry_publisher = enelsis_px4_bridge.wheel_odometry_publisher:main',
        ],
    },
)
