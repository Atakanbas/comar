#!/bin/bash
# Custom paket dosyalarını oluşturma scripti
# Yeni dokümana göre güncellenmiş

set -e

echo "=========================================="
echo "Custom Paket Dosyaları Oluşturuluyor"
echo "=========================================="
echo ""

cd ~/px4_lidar_slam_ws/src

# 1) enelsis_robot_description - URDF
echo "[1/5] enelsis_robot_description URDF oluşturuluyor..."
cat > enelsis_robot_description/urdf/enelsis.urdf << 'EOF'
<?xml version="1.0"?>
<robot name="enelsis_robot">

  <!-- Dummy root to avoid KDL root inertia limitation -->
  <link name="base_footprint"/>

  <link name="base_link">
    <visual>
      <geometry><box size="0.40 0.30 0.12"/></geometry>
      <origin xyz="0 0 0.06" rpy="0 0 0"/>
    </visual>
    <collision>
      <geometry><box size="0.40 0.30 0.12"/></geometry>
      <origin xyz="0 0 0.06" rpy="0 0 0"/>
    </collision>
    <inertial>
      <mass value="5.0"/>
      <origin xyz="0 0 0.06" rpy="0 0 0"/>
      <inertia ixx="0.10" ixy="0.0" ixz="0.0" iyy="0.10" iyz="0.0" izz="0.10"/>
    </inertial>
  </link>

  <joint name="base_footprint_to_base_link" type="fixed">
    <parent link="base_footprint"/>
    <child link="base_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </joint>

  <!-- IMU -->
  <link name="imu_link"/>
  <joint name="base_link_to_imu" type="fixed">
    <parent link="base_link"/>
    <child link="imu_link"/>
    <!-- imu konumunu kendi montajına göre değiştir -->
    <origin xyz="0.0 0.0 0.10" rpy="0 0 0"/>
  </joint>

  <!-- LIDAR frame: driver frame_id ile birebir aynı olacak -->
  <link name="laser_frame"/>
  <joint name="base_link_to_laser" type="fixed">
    <parent link="base_link"/>
    <child link="laser_frame"/>
    <!-- lidar konumunu kendi montajına göre değiştir -->
    <origin xyz="0.15 0.0 0.12" rpy="0 0 0"/>
  </joint>

</robot>
EOF

# CMakeLists.txt güncelle
cat > enelsis_robot_description/CMakeLists.txt << 'EOF'
cmake_minimum_required(VERSION 3.8)
project(enelsis_robot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
EOF

echo "✓ URDF oluşturuldu"
echo ""

# 2) enelsis_px4_bridge - px4_to_imu_bridge.py
echo "[2/5] enelsis_px4_bridge node oluşturuluyor..."
cat > enelsis_px4_bridge/enelsis_px4_bridge/px4_to_imu_bridge.py << 'EOF'
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from sensor_msgs.msg import Imu
from px4_msgs.msg import VehicleAttitude, SensorCombined

class Px4ToImuBridge(Node):
    def __init__(self):
        super().__init__('px4_to_imu_bridge')

        # PX4 uXRCE-DDS topics are commonly BEST_EFFORT; match it explicitly.
        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.declare_parameter('att_topic', '/fmu/out/vehicle_attitude')
        self.declare_parameter('sc_topic',  '/fmu/out/sensor_combined')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('imu_topic', '/imu/data')

        self.att_topic = self.get_parameter('att_topic').get_parameter_value().string_value
        self.sc_topic  = self.get_parameter('sc_topic').get_parameter_value().string_value
        self.imu_frame = self.get_parameter('imu_frame').get_parameter_value().string_value
        self.imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value

        self.last_q = None  # (w,x,y,z)
        self.last_gyro = None  # (x,y,z) rad/s
        self.last_accel = None # (x,y,z) m/s^2 approx

        self.sub_att = self.create_subscription(VehicleAttitude, self.att_topic, self.cb_att, qos)
        self.sub_sc  = self.create_subscription(SensorCombined, self.sc_topic, self.cb_sc, qos)

        self.pub_imu = self.create_publisher(Imu, self.imu_topic, 10)

        self.timer = self.create_timer(0.01, self.publish_imu)  # 100 Hz

        self.get_logger().info(f"Subscribed: {self.att_topic}, {self.sc_topic}")
        self.get_logger().info(f"Publishing: {self.imu_topic} frame_id={self.imu_frame}")

    def cb_att(self, msg: VehicleAttitude):
        # PX4 VehicleAttitude.q is [w, x, y, z]
        self.last_q = (float(msg.q[0]), float(msg.q[1]), float(msg.q[2]), float(msg.q[3]))

    def cb_sc(self, msg: SensorCombined):
        # gyro_rad is [x,y,z] rad/s
        self.last_gyro = (float(msg.gyro_rad[0]), float(msg.gyro_rad[1]), float(msg.gyro_rad[2]))
        # accel is [x,y,z] m/s^2
        self.last_accel = (float(msg.accelerometer_m_s2[0]), float(msg.accelerometer_m_s2[1]), float(msg.accelerometer_m_s2[2]))

    def publish_imu(self):
        if self.last_q is None and self.last_gyro is None and self.last_accel is None:
            return

        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = self.imu_frame

        if self.last_q is not None:
            w,x,y,z = self.last_q
            # sensor_msgs/Imu quaternion is x,y,z,w
            imu.orientation.x = x
            imu.orientation.y = y
            imu.orientation.z = z
            imu.orientation.w = w
        else:
            imu.orientation_covariance[0] = -1.0

        if self.last_gyro is not None:
            gx,gy,gz = self.last_gyro
            imu.angular_velocity.x = gx
            imu.angular_velocity.y = gy
            imu.angular_velocity.z = gz
        else:
            imu.angular_velocity_covariance[0] = -1.0

        if self.last_accel is not None:
            ax,ay,az = self.last_accel
            imu.linear_acceleration.x = ax
            imu.linear_acceleration.y = ay
            imu.linear_acceleration.z = az
        else:
            imu.linear_acceleration_covariance[0] = -1.0

        self.pub_imu.publish(imu)

def main():
    rclpy.init()
    node = Px4ToImuBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
EOF

chmod +x enelsis_px4_bridge/enelsis_px4_bridge/px4_to_imu_bridge.py

# setup.py güncelle
cat > enelsis_px4_bridge/setup.py << 'EOF'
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
        ],
    },
)
EOF

# resource dosyası
mkdir -p enelsis_px4_bridge/resource
touch enelsis_px4_bridge/resource/enelsis_px4_bridge

echo "✓ px4_to_imu_bridge oluşturuldu"
echo ""

# 3) enelsis_bringup - Config dosyaları
echo "[3/5] enelsis_bringup config dosyaları oluşturuluyor..."

# ydlidar_g2.yaml
cat > enelsis_bringup/config/ydlidar_g2.yaml << 'EOF'
ydlidar_ros2_driver_node:
  ros__parameters:
    port: /dev/ydlidar_g2
    frame_id: laser_frame
    baudrate: 230400
    lidar_type: 1
    device_type: 0
    sample_rate: 4
    abnormal_check_count: 4
    fixed_resolution: true
    reversion: true
    inverted: true
    auto_reconnect: true
    isSingleChannel: false
    intensity: true
    support_motor_dtr: false
    angle_max: 180.0
    angle_min: -180.0
    range_max: 16.0
    range_min: 0.1
    frequency: 10.0
    invalid_range_is_inf: false
EOF

# ekf.yaml
cat > enelsis_bringup/config/ekf.yaml << 'EOF'
ekf_filter_node:
  ros__parameters:
    frequency: 30.0
    sensor_timeout: 0.2
    two_d_mode: true

    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom

    publish_tf: true
    publish_acceleration: false

    odom0: /rf2o/odom
    odom0_config: [true,  true,  false,
                   false, false, true,
                   false, false, false,
                   false, false, false,
                   false, false, false]
    odom0_queue_size: 10
    odom0_differential: false
    odom0_relative: false

    imu0: /imu/data
    imu0_config: [false, false, false,
                  true,  true,  true,
                  false, false, false,
                  true,  true,  true,
                  true,  true,  true]
    imu0_queue_size: 50
    imu0_differential: false
    imu0_relative: false
    imu0_remove_gravitational_acceleration: true
EOF

# slam_toolbox.yaml
cat > enelsis_bringup/config/slam_toolbox.yaml << 'EOF'
slam_toolbox:
  ros__parameters:
    use_sim_time: false
    mode: mapping
    map_frame: map
    odom_frame: odom
    base_frame: base_link
    scan_topic: /scan
    throttle_scans: 1
    transform_publish_period: 0.02
    map_update_interval: 2.0
    resolution: 0.05
    max_laser_range: 16.0
    minimum_time_interval: 0.5
EOF

echo "✓ Config dosyaları oluşturuldu"
echo ""

# 4) enelsis_bringup - Launch dosyası
echo "[4/5] enelsis_bringup launch dosyası oluşturuluyor..."
cat > enelsis_bringup/launch/full_mapping.launch.py << 'EOF'
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    bringup_dir = get_package_share_directory('enelsis_bringup')
    desc_dir = get_package_share_directory('enelsis_robot_description')

    ydlidar_yaml = os.path.join(bringup_dir, 'config', 'ydlidar_g2.yaml')
    ekf_yaml     = os.path.join(bringup_dir, 'config', 'ekf.yaml')
    slam_yaml    = os.path.join(bringup_dir, 'config', 'slam_toolbox.yaml')
    urdf_path    = os.path.join(desc_dir, 'urdf', 'enelsis.urdf')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        arguments=[urdf_path],
    )

    ydlidar = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        parameters=[ydlidar_yaml],
    )

    # RF2O: input /scan, output /rf2o/odom (remap ile garanti)
    rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        remappings=[
            ('scan', '/scan'),
            ('odom', '/rf2o/odom'),
        ]
    )

    px4_imu = Node(
        package='enelsis_px4_bridge',
        executable='px4_to_imu_bridge',
        name='px4_to_imu_bridge',
        output='screen',
        parameters=[{
            'att_topic': '/fmu/out/vehicle_attitude',
            'sc_topic':  '/fmu/out/sensor_combined',
            'imu_frame': 'imu_link',
            'imu_topic': '/imu/data',
        }]
    )

    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_yaml],
    )

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_yaml],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
    )

    return LaunchDescription([
        robot_state_publisher,
        ydlidar,
        rf2o,
        px4_imu,
        ekf,
        slam,
        rviz
    ])
EOF

chmod +x enelsis_bringup/launch/full_mapping.launch.py

# setup.py güncelle
cat > enelsis_bringup/setup.py << 'EOF'
from setuptools import setup
import os
from glob import glob

package_name = 'enelsis_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Enelsis robot bringup launch files',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
EOF

# resource dosyası
mkdir -p enelsis_bringup/resource
touch enelsis_bringup/resource/enelsis_bringup

echo "✓ Launch dosyası oluşturuldu"
echo ""

# 5) Build
echo "[5/5] Paketler build ediliyor..."
cd ~/px4_lidar_slam_ws

# ROS2 kurulu mu kontrol et
if [ ! -f "/opt/ros/humble/setup.bash" ]; then
    echo "HATA: ROS2 Humble kurulu değil!"
    echo "Önce 'bash kurulum_scripti.sh' komutunu çalıştırın."
    exit 1
fi

source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select enelsis_robot_description enelsis_px4_bridge enelsis_bringup
source install/setup.bash

echo "✓ Tüm custom paketler oluşturuldu ve build edildi"
echo ""

echo "=========================================="
echo "CUSTOM PAKETLER HAZIR!"
echo "=========================================="
echo ""
echo "Sonraki adımlar:"
echo "1. UDEV kurallarını oluşturun: bash udev_kurallari_template.sh"
echo "2. PX4/QGC parametrelerini ayarlayın"
echo "3. MicroXRCEAgent'ı başlatın: sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600"
echo "4. ROS2 launch'ı başlatın: ros2 launch enelsis_bringup full_mapping.launch.py"
echo ""

