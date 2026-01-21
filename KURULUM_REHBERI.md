# ROS 2 Humble + YDLIDAR G2 + RF2O + SLAM Toolbox + Pixhawk 6X Entegrasyon Rehberi

**Hedef:** Ubuntu 22.04 (Jammy) sıfır PC'de ROS 2 Humble + YDLIDAR G2 + RF2O + SLAM Toolbox + Pixhawk 6X (TELEM2 uXRCE-DDS) + IMU bridge + robot_localization (EKF) + RViz2 robot model zincirini HATASIZ, TEKRARLANABİLİR ve KOPYALA-YAPIŞTIR çalışacak şekilde kurmak.

**Kaynak Linkler:**
- ROS2 Humble Debian install: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html
- YDLidar SDK: https://github.com/YDLIDAR/YDLidar-SDK
- YDLidar ROS2 driver: https://github.com/YDLIDAR/ydlidar_ros2_driver
- RF2O ROS2 port: https://github.com/Adlink-ROS/rf2o_laser_odometry
- PX4 uXRCE-DDS guide: https://docs.px4.io/v1.14/en/middleware/uxrce_dds.html
- PX4 px4_msgs: https://github.com/PX4/px4_msgs
- MicroXRCEAgent: https://github.com/eProsima/Micro-XRCE-DDS-Agent

---

## 0) Donanım ve Kablo Bağlantıları

1. **YDLIDAR G2**: USB kablosu ile PC'ye bağlanır. Baud rate: 230400
2. **Pixhawk 6X TELEM2**: 
   - TELEM2 portu (3.3V TTL) → USB-Seri adaptör (3.3V uyumlu) → PC USB
   - Baud rate: 921600
   - **ÖNEMLİ:** QGroundControl TELEM2'den bağlanmayacak (USB veya başka port kullanılacak)
3. **IMU**: Pixhawk 6X üzerinden uXRCE-DDS ile veri alınacak

---

## 1) OS Hazırlık

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y locales software-properties-common curl git build-essential cmake
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

---

## 2) ROS2 Humble Desktop Kurulum

**Kaynak:** https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html

```bash
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install -y curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions python3-rosdep
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

**Doğrulama:**
```bash
ros2 --version
# Çıktı: ros2cli version 0.18.0
rviz2
# RViz2 penceresi açılmalı (kapatabilirsiniz)
```

---

## 3) UDEV ile /dev/ydlidar_g2 ve /dev/px4_telem2 Sabitleme

**YDLIDAR G2 için:**

Önce cihazı bağlayın ve USB bilgilerini alın:
```bash
lsusb
# Çıktıda YDLIDAR cihazını bulun, örnek: "Bus 001 Device 003: ID 10c4:ea60 Silicon Labs CP210x UART Bridge"
# idVendor: 10c4, idProduct: ea60 (örnek değerler, sizinkini kullanın)
```

UDEV kuralını oluşturun:
```bash
sudo nano /etc/udev/rules.d/99-ydlidar.rules
```

**İçerik (XXXX ve YYYY yerine lsusb çıktısındaki değerleri yazın):**
```
SUBSYSTEM=="tty", ATTRS{idVendor}=="XXXX", ATTRS{idProduct}=="YYYY", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"
```

**Pixhawk TELEM2 için:**

USB-Seri adaptörü bağlayın ve USB bilgilerini alın:
```bash
lsusb
# USB-Seri adaptörünüzü bulun (örnek: CP210x, FTDI, CH340 vb.)
```

UDEV kuralını oluşturun:
```bash
sudo nano /etc/udev/rules.d/99-px4_telem2.rules
```

**İçerik (XXXX ve YYYY yerine lsusb çıktısındaki değerleri yazın):**
```
SUBSYSTEM=="tty", ATTRS{idVendor}=="XXXX", ATTRS{idProduct}=="YYYY", SYMLINK+="px4_telem2", MODE="0666", GROUP="dialout"
```

**Kullanıcıyı dialout grubuna ekleyin:**
```bash
sudo usermod -a -G dialout $USER
```

**UDEV kurallarını yeniden yükleyin:**
```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

**Doğrulama (cihazları bağladıktan sonra):**
```bash
ls -l /dev/ydlidar_g2
ls -l /dev/px4_telem2
# Her ikisi de /dev/ydlidar_g2 -> ttyUSB0 gibi bir symlink göstermeli
```

---

## 4) Tek Workspace: ~/px4_lidar_slam_ws

```bash
mkdir -p ~/px4_lidar_slam_ws/src
cd ~/px4_lidar_slam_ws
```

**Workspace yapısı:**
```
~/px4_lidar_slam_ws/
├── src/
│   ├── YDLidar-SDK/
│   ├── ydlidar_ros2_driver/
│   ├── rf2o_laser_odometry/
│   ├── enelsis_robot_description/
│   ├── enelsis_px4_bridge/
│   └── enelsis_bringup/
├── build/
├── install/
└── log/
```

---

## 5) YDLIDAR SDK + ydlidar_ros2_driver

**Kaynak:** 
- SDK: https://github.com/YDLIDAR/YDLidar-SDK
- Driver: https://github.com/YDLIDAR/ydlidar_ros2_driver

```bash
cd ~/px4_lidar_slam_ws/src
git clone https://github.com/YDLIDAR/YDLidar-SDK.git
cd YDLidar-SDK
mkdir build && cd build
cmake ..
make
sudo make install
sudo ldconfig
cd ~/px4_lidar_slam_ws/src
git clone https://github.com/YDLIDAR/ydlidar_ros2_driver.git
cd ~/px4_lidar_slam_ws
colcon build --symlink-install --packages-select ydlidar_ros2_driver
source install/setup.bash
```

---

## 6) RF2O ROS2 Humble Uyumlu Repo/Branch

**Kaynak:** https://github.com/Adlink-ROS/rf2o_laser_odometry

```bash
cd ~/px4_lidar_slam_ws/src
git clone https://github.com/Adlink-ROS/rf2o_laser_odometry.git
cd rf2o_laser_odometry
# ROS2 branch'ini kontrol edin (genellikle 'ros2' veya 'humble' branch'i)
git branch -a
# Eğer ros2 branch'i varsa:
git checkout ros2
# veya humble branch'i varsa:
# git checkout humble
cd ~/px4_lidar_slam_ws
colcon build --symlink-install --packages-select rf2o_laser_odometry
source install/setup.bash
```

**NOT:** RF2O'nun TF publish özelliğini kontrol etmek için launch dosyasında `publish_tf` parametresini kontrol edin (Bölüm 9'da detay).

---

## 7) enelsis_robot_description (URDF) + Doğru Frames

**Paket oluşturma:**
```bash
cd ~/px4_lidar_slam_ws/src
ros2 pkg create --build-type ament_cmake enelsis_robot_description
cd enelsis_robot_description
mkdir urdf
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_robot_description/package.xml**
```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>enelsis_robot_description</name>
  <version>0.0.0</version>
  <description>Enelsis robot URDF description</description>
  <maintainer email="user@example.com">user</maintainer>
  <license>Apache-2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>

  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>joint_state_publisher</exec_depend>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_robot_description/CMakeLists.txt**
```cmake
cmake_minimum_required(VERSION 3.8)
project(enelsis_robot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# Install URDF files
install(DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_robot_description/urdf/robot.urdf**
```xml
<?xml version="1.0"?>
<robot name="enelsis_robot">
  
  <!-- Base Link -->
  <link name="base_link">
    <visual>
      <geometry>
        <box size="0.3 0.3 0.1"/>
      </geometry>
      <material name="base_color">
        <color rgba="0.5 0.5 0.5 1.0"/>
      </material>
    </visual>
    <collision>
      <geometry>
        <box size="0.3 0.3 0.1"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="5.0"/>
      <inertia ixx="0.1" ixy="0.0" ixz="0.0" iyy="0.1" iyz="0.0" izz="0.1"/>
    </inertial>
  </link>

  <!-- Laser Frame (YDLIDAR G2) -->
  <link name="laser_frame">
    <visual>
      <geometry>
        <cylinder radius="0.05" length="0.08"/>
      </geometry>
      <material name="laser_color">
        <color rgba="1.0 0.0 0.0 1.0"/>
      </material>
    </visual>
    <collision>
      <geometry>
        <cylinder radius="0.05" length="0.08"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.001" ixy="0.0" ixz="0.0" iyy="0.001" iyz="0.0" izz="0.001"/>
    </inertial>
  </link>

  <!-- IMU Link -->
  <link name="imu_link">
    <visual>
      <geometry>
        <box size="0.02 0.02 0.01"/>
      </geometry>
      <material name="imu_color">
        <color rgba="0.0 1.0 0.0 1.0"/>
      </material>
    </visual>
    <inertial>
      <mass value="0.01"/>
      <inertia ixx="0.0001" ixy="0.0" ixz="0.0" iyy="0.0001" iyz="0.0" izz="0.0001"/>
    </inertial>
  </link>

  <!-- Base to Laser Joint -->
  <joint name="base_to_laser" type="fixed">
    <parent link="base_link"/>
    <child link="laser_frame"/>
    <origin xyz="0.0 0.0 0.15" rpy="0 0 0"/>
  </joint>

  <!-- Base to IMU Joint -->
  <joint name="base_to_imu" type="fixed">
    <parent link="base_link"/>
    <child link="imu_link"/>
    <origin xyz="0.0 0.0 0.05" rpy="0 0 0"/>
  </joint>

</robot>
```

**Build:**
```bash
cd ~/px4_lidar_slam_ws
colcon build --symlink-install --packages-select enelsis_robot_description
source install/setup.bash
```

**KRİTİK NOT:** URDF'deki link adları (`laser_frame`, `imu_link`) driver'lardaki `frame_id` parametreleri ile BİREBİR aynı olmalı!

---

## 8) enelsis_px4_bridge (rclpy) – QoS Fixli PX4->sensor_msgs/Imu

**Önce px4_msgs paketini kontrol edin:**
```bash
apt-cache search px4-msgs
# Eğer yoksa:
cd ~/px4_lidar_slam_ws/src
git clone https://github.com/PX4/px4_msgs.git
cd ~/px4_lidar_slam_ws
colcon build --symlink-install --packages-select px4_msgs
source install/setup.bash
```

**px4_msgs mesaj tiplerini kontrol edin:**
```bash
ros2 interface show px4_msgs/msg/SensorCombined
ros2 interface show px4_msgs/msg/VehicleImu
```

**Paket oluşturma:**
```bash
cd ~/px4_lidar_slam_ws/src
ros2 pkg create --build-type ament_python enelsis_px4_bridge --dependencies rclpy px4_msgs sensor_msgs
cd enelsis_px4_bridge
mkdir enelsis_px4_bridge
touch enelsis_px4_bridge/__init__.py
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_px4_bridge/package.xml**
```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>enelsis_px4_bridge</name>
  <version>0.0.0</version>
  <description>PX4 to ROS2 IMU bridge with QoS BEST_EFFORT</description>
  <maintainer email="user@example.com">user</maintainer>
  <license>Apache-2.0</license>

  <depend>rclpy</depend>
  <depend>px4_msgs</depend>
  <depend>sensor_msgs</depend>

  <test_depend>ament_copyright</test_depend>
  <test_depend>ament_flake8</test_depend>
  <test_depend>ament_pep257</test_depend>
  <test_depend>python3-pytest</test_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_px4_bridge/setup.py**
```python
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
            'px4_imu_bridge = enelsis_px4_bridge.px4_imu_bridge:main',
        ],
    },
)
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_px4_bridge/setup.cfg**
```
[develop]
script_dir=$base/lib/enelsis_px4_bridge
[install]
install_scripts=$base/lib/enelsis_px4_bridge
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_px4_bridge/enelsis_px4_bridge/px4_imu_bridge.py**

**ÖNEMLİ:** px4_msgs mesaj alan adlarını doğrulamak için önce şu komutu çalıştırın:
```bash
ros2 interface show px4_msgs/msg/SensorCombined
```

Bu komutun çıktısına göre aşağıdaki kodda alan adlarını düzeltin. Genellikle:
- `SensorCombined` mesajında: `accelerometer_m_s2[3]`, `gyro_rad[3]` alanları vardır
- Veya `VehicleImu` mesajında: `accel[3]`, `gyro[3]` alanları olabilir

**Aşağıdaki kod SensorCombined için yazılmıştır (en yaygın kullanım):**

```python
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from px4_msgs.msg import SensorCombined
from sensor_msgs.msg import Imu
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy

class PX4ImuBridge(Node):
    def __init__(self):
        super().__init__('px4_imu_bridge')
        
        # BEST_EFFORT QoS profile (PX4 /fmu/out publisher'ları BEST_EFFORT kullanır)
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=10
        )
        
        # PX4 SensorCombined subscriber
        self.subscription = self.create_subscription(
            SensorCombined,
            '/fmu/out/sensor_combined',
            self.sensor_combined_callback,
            qos_profile
        )
        
        # ROS2 standard Imu publisher
        self.publisher = self.create_publisher(
            Imu,
            '/imu/data',
            qos_profile
        )
        
        self.get_logger().info('PX4 IMU Bridge started. Subscribing to /fmu/out/sensor_combined, publishing to /imu/data')

    def sensor_combined_callback(self, msg):
        imu_msg = Imu()
        
        # Header
        imu_msg.header.stamp = self.get_clock().now().to_msg()
        imu_msg.header.frame_id = 'imu_link'
        
        # Linear acceleration (m/s^2)
        imu_msg.linear_acceleration.x = float(msg.accelerometer_m_s2[0])
        imu_msg.linear_acceleration.y = float(msg.accelerometer_m_s2[1])
        imu_msg.linear_acceleration.z = float(msg.accelerometer_m_s2[2])
        
        # Angular velocity (rad/s)
        imu_msg.angular_velocity.x = float(msg.gyro_rad[0])
        imu_msg.angular_velocity.y = float(msg.gyro_rad[1])
        imu_msg.angular_velocity.z = float(msg.gyro_rad[2])
        
        # Orientation covariance (unknown)
        imu_msg.orientation_covariance[0] = -1.0
        
        # Angular velocity covariance (unknown)
        imu_msg.angular_velocity_covariance[0] = -1.0
        
        # Linear acceleration covariance (unknown)
        imu_msg.linear_acceleration_covariance[0] = -1.0
        
        self.publisher.publish(imu_msg)

def main(args=None):
    rclpy.init(args=args)
    px4_imu_bridge = PX4ImuBridge()
    
    try:
        rclpy.spin(px4_imu_bridge)
    except KeyboardInterrupt:
        pass
    finally:
        px4_imu_bridge.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

**NOT:** Eğer `SensorCombined` yerine `VehicleImu` kullanılıyorsa, mesaj alan adları farklı olabilir. Önce `ros2 interface show px4_msgs/msg/VehicleImu` komutunu çalıştırıp alan adlarını kontrol edin.

**Build:**
```bash
cd ~/px4_lidar_slam_ws
colcon build --symlink-install --packages-select enelsis_px4_bridge
source install/setup.bash
```

---

## 9) enelsis_bringup: Config + Launch

**Paket oluşturma:**
```bash
cd ~/px4_lidar_slam_ws/src
ros2 pkg create --build-type ament_python enelsis_bringup --dependencies rclpy launch_ros
cd enelsis_bringup
mkdir config launch
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_bringup/package.xml**
```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>enelsis_bringup</name>
  <version>0.0.0</version>
  <description>Enelsis robot bringup launch files</description>
  <maintainer email="user@example.com">user</maintainer>
  <license>Apache-2.0</license>

  <depend>rclpy</depend>
  <depend>launch_ros</depend>
  <depend>robot_state_publisher</depend>
  <depend>joint_state_publisher</depend>
  <depend>ydlidar_ros2_driver</depend>
  <depend>rf2o_laser_odometry</depend>
  <depend>robot_localization</depend>
  <depend>slam_toolbox</depend>

  <test_depend>ament_copyright</test_depend>
  <test_depend>ament_flake8</test_depend>
  <test_depend>ament_pep257</test_depend>
  <test_depend>python3-pytest</test_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_bringup/setup.py**
```python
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
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_bringup/config/ydlidar.yaml**
```yaml
/ydlidar_ros2_driver_node:
  ros__parameters:
    port: /dev/ydlidar_g2
    frame_id: laser_frame
    baudrate: 230400
    lidar_type: 4
    device_type: 0
    sample_rate: 9
    abnormal_check_count: 4
    resolution_fixed: true
    reversion: false
    inverted: false
    auto_reconnect: true
    isSingleChannel: false
    intensity: false
    support_motor_dtr: true
    angle_min: -180.0
    angle_max: 180.0
    range_min: 0.1
    range_max: 12.0
    frequency: 10.0
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_bringup/config/rf2o.yaml**
```yaml
/rf2o_laser_odometry_node:
  ros__parameters:
    laser_scan_topic: /scan
    odom_topic: /odom
    base_frame_id: base_link
    odom_frame_id: odom
    publish_tf: false  # EKF ile çakışmayı önlemek için false
    freq: 20.0
```

**NOT:** RF2O'nun `publish_tf` parametresini `false` yaptık çünkü EKF TF yayınlayacak. RF2O sadece `/odom` topic'ini yayınlayacak.

**PATH: ~/px4_lidar_slam_ws/src/enelsis_bringup/config/ekf.yaml**
```yaml
ekf_filter_node:
  ros__parameters:
    # EKF node name
    frequency: 50.0
    
    # Sensor sources
    odom0: /odom
    odom0_config: [true,  true,  true,  # x, y, z position
                   false, false, false, # roll, pitch, yaw orientation
                   true,  true,  true,  # x, y, z linear velocity
                   false, false, true,  # roll, pitch, yaw angular velocity
                   false, false, false] # x, y, z linear acceleration
    odom0_differential: false
    odom0_queue_size: 10
    
    imu0: /imu/data
    imu0_config: [false, false, false,  # x, y, z position
                  false, false, false,  # roll, pitch, yaw orientation
                  false, false, false,  # x, y, z linear velocity
                  false, false, false,  # roll, pitch, yaw angular velocity
                  true,  true,  true,   # x, y, z linear acceleration
                  true,  true,  true]   # roll, pitch, yaw angular velocity
    imu0_differential: false
    imu0_relative: false
    imu0_queue_size: 10
    
    # Frame names
    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom
    
    # TF publishing
    publish_tf: true
    publish_acceleration: false
    
    # Process noise
    process_noise_covariance: [0.05, 0,    0,    0,    0,    0,    0,     0,     0,    0,    0,    0,    0,    0,    0,
                                0,    0.05, 0,    0,    0,    0,    0,     0,     0,    0,    0,    0,    0,    0,    0,
                                0,    0,    0.06, 0,    0,    0,    0,     0,     0,    0,    0,    0,    0,    0,    0,
                                0,    0,    0,    0.03, 0,    0,    0,     0,     0,    0,    0,    0,    0,    0,    0,
                                0,    0,    0,    0,    0.03, 0,    0,     0,     0,    0,    0,    0,    0,    0,    0,
                                0,    0,    0,    0,    0,    0.06, 0,     0,     0,    0,    0,    0,    0,    0,    0,
                                0,    0,    0,    0,    0,    0,    0.025, 0,     0,    0,    0,    0,    0,    0,    0,
                                0,    0,    0,    0,    0,    0,    0,     0.025, 0,    0,    0,    0,    0,    0,    0,
                                0,    0,    0,    0,    0,    0,    0,     0,     0.04, 0,    0,    0,    0,    0,    0,
                                0,    0,    0,    0,    0,    0,    0,     0,     0,    0.01, 0,    0,    0,    0,    0,
                                0,    0,    0,    0,    0,    0,    0,     0,     0,    0,    0.01, 0,    0,    0,    0,
                                0,    0,    0,    0,    0,    0,    0,     0,     0,    0,    0,    0.01, 0,    0,    0,
                                0,    0,    0,    0,    0,    0,    0,     0,     0,    0,    0,    0,    0.01, 0,    0,
                                0,    0,    0,    0,    0,    0,    0,     0,     0,    0,    0,    0,    0,    0.01, 0,
                                0,    0,    0,    0,    0,    0,    0,     0,     0,    0,    0,    0,    0,    0,    0.015]
    
    # Initial state
    initial_state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_bringup/config/slam_toolbox.yaml**
```yaml
slam_toolbox:
  ros__parameters:
    # General
    odom_frame: odom
    map_frame: map
    base_frame: base_link
    scan_topic: /scan
    
    # Mode
    mode: mapping  # mapping or localization
    
    # Resolution
    resolution: 0.05
    
    # Map update parameters
    map_update_interval: 5.0
    
    # Scan matcher
    scan_buffer_size: 10
    scan_buffer_maximum_scan_distance: 10.0
    link_match_minimum_response_fine: 0.1
    link_scan_maximum_distance: 1.5
    loop_search_maximum_distance: 3.0
    do_loop_closing: true
    loop_match_minimum_chain_size: 10
    loop_match_maximum_variance_coarse: 3.0
    loop_match_minimum_response_coarse: 0.35
    loop_match_minimum_response_fine: 0.45
    
    # Correlation search space
    correlation_search_space_dimension: 0.5
    correlation_search_space_resolution: 0.01
    correlation_search_space_smear_deviation: 0.1
    
    # Loop closure
    loop_search_space_dimension: 8.0
    loop_search_space_resolution: 0.05
    loop_search_space_smear_deviation: 0.03
    
    # Distance variance
    distance_variance_penalty: 0.5
    angle_variance_penalty: 1.0
    
    # Fine search
    fine_search_angle_offset: 0.00349
    coarse_search_angle_offset: 0.349
    coarse_angle_resolution: 0.0349
    minimum_angle_penalty: 0.9
    minimum_distance_penalty: 0.5
    
    # Use scan matching
    use_scan_matching: true
    use_scan_barycenter: true
    
    # Minimum travel distance
    minimum_travel_distance: 0.5
    minimum_travel_heading: 0.5
    
    # Scan queue size
    scan_queue_size: 10
```

**PATH: ~/px4_lidar_slam_ws/src/enelsis_bringup/launch/bringup.launch.py**

```python
#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    
    # Package paths
    pkg_enelsis_bringup = FindPackageShare('enelsis_bringup')
    pkg_enelsis_robot_description = FindPackageShare('enelsis_robot_description')
    
    # Config file paths
    ydlidar_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'ydlidar.yaml'])
    rf2o_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'rf2o.yaml'])
    ekf_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'ekf.yaml'])
    slam_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'slam_toolbox.yaml'])
    
    # URDF file path
    urdf_file = PathJoinSubstitution([pkg_enelsis_robot_description, 'urdf', 'robot.urdf'])
    
    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )
    
    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'robot_description': open(os.path.join(
                FindPackageShare('enelsis_robot_description').find('enelsis_robot_description'),
                'urdf', 'robot.urdf'
            )).read()
        }]
    )
    
    # YDLIDAR G2 Driver
    ydlidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        parameters=[ydlidar_config]
    )
    
    # RF2O Laser Odometry
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry_node',
        output='screen',
        parameters=[rf2o_config]
    )
    
    # PX4 IMU Bridge
    px4_imu_bridge_node = Node(
        package='enelsis_px4_bridge',
        executable='px4_imu_bridge',
        name='px4_imu_bridge',
        output='screen'
    )
    
    # EKF Filter (robot_localization)
    ekf_filter_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config, {
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )
    
    # SLAM Toolbox
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config, {
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )
    
    # RViz2
    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'rviz2.rviz'])]
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        LogInfo(msg='Starting Enelsis robot bringup...'),
        robot_state_publisher_node,
        ydlidar_node,
        rf2o_node,
        px4_imu_bridge_node,
        ekf_filter_node,
        slam_toolbox_node,
        # rviz2_node,  # İsteğe bağlı: yorumdan çıkarın
    ])
```

**NOT:** Launch dosyasında URDF okuma kısmında bir hata var. Düzeltilmiş versiyon:

**PATH: ~/px4_lidar_slam_ws/src/enelsis_bringup/launch/bringup.launch.py (DÜZELTİLMİŞ)**

```python
#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os

def generate_launch_description():
    
    # Package paths
    pkg_enelsis_bringup = FindPackageShare('enelsis_bringup')
    pkg_enelsis_robot_description = FindPackageShare('enelsis_robot_description')
    
    # Config file paths
    ydlidar_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'ydlidar.yaml'])
    rf2o_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'rf2o.yaml'])
    ekf_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'ekf.yaml'])
    slam_config = PathJoinSubstitution([pkg_enelsis_bringup, 'config', 'slam_toolbox.yaml'])
    
    # URDF file path
    urdf_path = os.path.join(
        FindPackageShare('enelsis_robot_description').find('enelsis_robot_description'),
        'urdf', 'robot.urdf'
    )
    
    # Read URDF file
    with open(urdf_path, 'r') as f:
        robot_description = f.read()
    
    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )
    
    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'robot_description': robot_description
        }]
    )
    
    # YDLIDAR G2 Driver
    ydlidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        parameters=[ydlidar_config]
    )
    
    # RF2O Laser Odometry
    rf2o_node = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry_node',
        output='screen',
        parameters=[rf2o_config]
    )
    
    # PX4 IMU Bridge
    px4_imu_bridge_node = Node(
        package='enelsis_px4_bridge',
        executable='px4_imu_bridge',
        name='px4_imu_bridge',
        output='screen'
    )
    
    # EKF Filter (robot_localization)
    ekf_filter_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config, {
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )
    
    # SLAM Toolbox
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config, {
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        LogInfo(msg='Starting Enelsis robot bringup...'),
        robot_state_publisher_node,
        ydlidar_node,
        rf2o_node,
        px4_imu_bridge_node,
        ekf_filter_node,
        slam_toolbox_node,
    ])
```

**Build:**
```bash
cd ~/px4_lidar_slam_ws
colcon build --symlink-install --packages-select enelsis_bringup
source install/setup.bash
```

---

## 10) PX4/QGC Tarafı: TELEM2 uXRCE-DDS

**Kaynak:** https://docs.px4.io/v1.14/en/middleware/uxrce_dds.html

**QGroundControl'de ayarlanacak parametreler:**

1. **UXRCE_DDS_CFG**: `102` (TELEM2 portu için)
   - QGC → Parameters → Search: `UXRCE_DDS_CFG`
   - Değer: `102` (TELEM2 = 102)

2. **SER_TEL2_BAUD**: `921600`
   - QGC → Parameters → Search: `SER_TEL2_BAUD`
   - Değer: `921600`

3. **MAV_1_CONFIG**: `0` (Disable - TELEM2'de MAVLink çakışmasını önlemek için)
   - QGC → Parameters → Search: `MAV_1_CONFIG`
   - Değer: `0` (Disable)
   - **NOT:** Eğer MAV_1_CONFIG zaten başka bir portta kullanılıyorsa, TELEM2'deki MAVLink instance'ını kapatmak için `SER_TEL2_CONFIG` parametresini kontrol edin.

4. **UXRCE_DDS_DOM_ID**: `0`
   - QGC → Parameters → Search: `UXRCE_DDS_DOM_ID`
   - Değer: `0`

**Parametreleri ayarladıktan sonra:**
- Pixhawk'ı reboot edin (QGC'den veya fiziksel olarak)

**QGC Bağlantı Notu:**
- QGroundControl TELEM2'den bağlanmayacak
- QGC USB veya başka bir telemetry portundan (TELEM1, USB vb.) bağlanacak

---

## 11) PC Tarafı: MicroXRCEAgent Seri Çalıştırma

**Kaynak:** https://github.com/eProsima/Micro-XRCE-DDS-Agent

**Kurulum seçenekleri:**

**Seçenek 1: Source Build (Önerilen - En garantili)**
```bash
cd ~/px4_lidar_slam_ws/src
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
mkdir build && cd build
cmake ..
make
sudo make install
```

**Seçenek 2: Snap (Alternatif)**
```bash
sudo snap install micro-xrce-dds-agent
```

**Seçenek 3: Docker (Alternatif)**
```bash
docker pull eprosima/micro-xrce-dds-agent
```

**Çalıştırma (Source Build sonrası):**
```bash
MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
```

**Çalıştırma (Snap sonrası):**
```bash
micro-xrce-dds-agent serial --dev /dev/px4_telem2 -b 921600
```

**Çalıştırma (Docker sonrası):**
```bash
docker run -it --device=/dev/px4_telem2 eprosima/micro-xrce-dds-agent serial --dev /dev/px4_telem2 -b 921600
```

**Doğrulama:**
Agent başladığında şu çıktıyı görmelisiniz:
```
Agent running...
```

---

## 12) Çalıştırma Sırası

**Terminal 1: MicroXRCEAgent**
```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash
MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
```

**Terminal 2: ROS2 Launch**
```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash
ros2 launch enelsis_bringup bringup.launch.py
```

**Terminal 3: RViz2 (İsteğe bağlı, launch dosyasında da başlatılabilir)**
```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash
rviz2
```

---

## 13) 5 Dakikalık Doğrulama Checklist'i

**1. Topic'leri kontrol edin:**
```bash
ros2 topic list
# Şunları görmelisiniz:
# /scan (sensor_msgs/LaserScan)
# /odom (nav_msgs/Odometry)
# /imu/data (sensor_msgs/Imu)
# /odom_combined (nav_msgs/Odometry)
# /map (nav_msgs/OccupancyGrid)
# /tf, /tf_static
```

**2. YDLIDAR verilerini kontrol edin:**
```bash
ros2 topic echo /scan --once
# LaserScan mesajı gelmeli, ranges dizisi dolu olmalı
```

**3. RF2O odometri verilerini kontrol edin:**
```bash
ros2 topic echo /odom --once
# Odometry mesajı gelmeli, pose ve twist bilgileri olmalı
```

**4. IMU verilerini kontrol edin:**
```bash
ros2 topic echo /imu/data --once
# Imu mesajı gelmeli, linear_acceleration ve angular_velocity dolu olmalı
```

**5. EKF çıktısını kontrol edin:**
```bash
ros2 topic echo /odom_combined --once
# Odometry mesajı gelmeli
```

**6. TF tree'yi kontrol edin:**
```bash
ros2 run tf2_tools view_frames
# Frames.pdf dosyası oluşmalı, şu frame'ler olmalı:
# map -> odom -> base_link -> laser_frame
# base_link -> imu_link
```

**7. TF'leri gerçek zamanlı kontrol edin:**
```bash
ros2 run tf2_ros tf2_echo base_link laser_frame
# Transform bilgisi gelmeli
```

**8. RViz2'de kontrol edin:**
- Fixed Frame: `map` veya `odom` seçin
- Add → By display type → RobotModel → RobotModel ekleyin
- Add → By topic → /scan → LaserScan ekleyin
- Add → By topic → /map → Map ekleyin
- Robot model görünmeli, lidar scan görünmeli, harita oluşmaya başlamalı

**9. QoS uyarılarını kontrol edin:**
```bash
ros2 topic info /fmu/out/sensor_combined
# Reliability: BEST_EFFORT olmalı
# Eğer "QoS incompatible RELIABILITY" hatası görüyorsanız, px4_imu_bridge.py'deki QoS ayarlarını kontrol edin
```

**10. Node'ları kontrol edin:**
```bash
ros2 node list
# Şunları görmelisiniz:
# /ydlidar_ros2_driver_node
# /rf2o_laser_odometry_node
# /px4_imu_bridge
# /ekf_filter_node
# /slam_toolbox
# /robot_state_publisher
```

---

## 14) En Basit Füzyon Mantığı (Kısa)

**Veri Akışı:**

1. **YDLIDAR G2** → `/scan` (sensor_msgs/LaserScan, frame_id: `laser_frame`)
2. **RF2O** → `/scan` alır, `/odom` yayınlar (nav_msgs/Odometry, frame_id: `odom`)
3. **PX4 IMU Bridge** → `/fmu/out/sensor_combined` alır, `/imu/data` yayınlar (sensor_msgs/Imu, frame_id: `imu_link`)
4. **EKF (robot_localization)** → `/odom` + `/imu/data` alır, `/odom_combined` yayınlar (nav_msgs/Odometry)
5. **SLAM Toolbox** → `/scan` + `/odom_combined` alır, `/map` yayınlar (nav_msgs/OccupancyGrid)
6. **robot_state_publisher** → URDF'den TF yayınlar: `base_link` → `laser_frame`, `base_link` → `imu_link`
7. **EKF** → TF yayınlar: `odom` → `base_link`
8. **SLAM Toolbox** → TF yayınlar: `map` → `odom`

**Frame Zinciri:**
```
map -> odom -> base_link -> laser_frame
                    \-> imu_link
```

---

## 15) Robot RViz'de Neden Oynamıyor? - Acil Debug Komutları

**8 satırlık acil debug komut listesi:**

```bash
# 1. TF tree'yi kontrol et
ros2 run tf2_tools view_frames && evince frames.pdf

# 2. TF'lerin yayınlanıp yayınlanmadığını kontrol et
ros2 topic echo /tf --once

# 3. Fixed frame'i kontrol et (RViz2'de map veya odom olmalı)
ros2 param get /rviz2 use_sim_time

# 4. Robot description'ı kontrol et
ros2 param get /robot_state_publisher robot_description | head -20

# 5. EKF'nin çalışıp çalışmadığını kontrol et
ros2 topic echo /odom_combined --once

# 6. Base_link'in odom'a göre pozisyonunu kontrol et
ros2 run tf2_ros tf2_echo odom base_link

# 7. Tüm node'ları listele
ros2 node list

# 8. Tüm topic'leri ve frame_id'lerini kontrol et
ros2 topic list && ros2 topic info /scan && ros2 topic info /odom
```

**Yaygın Sorunlar ve Çözümleri:**

1. **"No transform from [base_link] to [laser_frame]"**
   - Çözüm: `robot_state_publisher` çalışıyor mu kontrol edin, URDF'deki link adları driver'daki frame_id ile eşleşiyor mu kontrol edin

2. **"Fixed frame [map] does not exist"**
   - Çözüm: RViz2'de Fixed Frame'i `odom` veya `base_link` yapın, SLAM Toolbox başladıktan sonra `map` frame'i oluşur

3. **Robot model görünmüyor**
   - Çözüm: `robot_state_publisher` çalışıyor mu, URDF dosyası doğru mu kontrol edin

4. **Lidar scan görünmüyor**
   - Çözüm: `/scan` topic'i yayınlanıyor mu, frame_id `laser_frame` mi kontrol edin

5. **QoS incompatible RELIABILITY hatası**
   - Çözüm: `px4_imu_bridge.py`'de QoS profile BEST_EFFORT olmalı

---

## Tam Build Komutu (Tüm Paketler)

```bash
cd ~/px4_lidar_slam_ws
colcon build --symlink-install
source install/setup.bash
```

---

**KURULUM TAMAMLANDI!**

Herhangi bir sorun yaşarsanız, yukarıdaki debug komutlarını kullanın ve log çıktılarını kontrol edin.

