#!/bin/bash
# =============================================================================
# ENELSIS ROS2 PERCEPTION WS (TAMİR) — Ubuntu 22.04 + ROS2 Humble
# Hedef:
# 1) uXRCE-DDS seri hatasız çalışsın (TELEM2 TTL <-> PC MicroXRCEAgent)
# 2) YDLIDAR G2 -> /scan yayınlasın
# 3) /scan -> /fmu/in/obstacle_distance yayınlansın (PX4 tarafı listener görsün)
# 4) RF2O + PX4 IMU -> EKF -> /odometry/filtered
# 5) SLAM Toolbox mapping çalışsın
#
# Senin kilit portların:
# - Pixhawk USB (QGC): /dev/ttyACM0
# - TELEM2 TTL (uXRCE): /dev/px4_telem2 -> /dev/ttyUSB2  (PL2303)
# - LiDAR:             /dev/ydlidar_g2  -> /dev/ttyUSB1  (CP2102)
# =============================================================================

set -eo pipefail
# NOT: 'u' (unset) kaldırıldı - ROS2 setup.bash bazı opsiyonel değişkenler kullanıyor

echo "==[0] Sistem servisleri / izinler / udev =="
sudo systemctl disable --now ModemManager || true
sudo usermod -a -G dialout "$USER" || true

# udev kuralları (varsa overwrite)
sudo tee /etc/udev/rules.d/99-px4-telem2.rules >/dev/null <<'RULE'
SUBSYSTEM=="tty", ATTRS{idVendor}=="067b", ATTRS{idProduct}=="2303", SYMLINK+="px4_telem2", MODE="0666", GROUP="dialout"
RULE

sudo tee /etc/udev/rules.d/99-ydlidar-g2.rules >/dev/null <<'RULE'
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0001", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"
RULE

sudo udevadm control --reload-rules
sudo udevadm trigger

echo "==[0.1] Port doğrulama =="
ls -l /dev/serial/by-id/ || true
sleep 2  # UDEV'in symlink'leri oluşturması için bekle
ls -la /dev/px4_telem2 /dev/ydlidar_g2 2>&1 || echo "⚠️  Symlink'ler henüz oluşmadı (cihazlar takılı değil olabilir)"
readlink -f /dev/px4_telem2 2>&1 || echo "⚠️  /dev/px4_telem2 bulunamadı"
readlink -f /dev/ydlidar_g2 2>&1 || echo "⚠️  /dev/ydlidar_g2 bulunamadı"

echo "==[1] ROS2 workspace oluştur =="
# ROS2 setup.bash bazı opsiyonel değişkenler kullanıyor, hata vermemesi için:
export AMENT_TRACE_SETUP_FILES="${AMENT_TRACE_SETUP_FILES:-0}" || true
source /opt/ros/humble/setup.bash

WS=~/enelsis_perception_ws
mkdir -p $WS/src
cd $WS

echo "==[1.1] Paket bağımlılıkları =="
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions python3-rosdep git \
  ros-humble-rclpy ros-humble-sensor-msgs ros-humble-nav-msgs ros-humble-geometry-msgs \
  ros-humble-tf2-ros ros-humble-robot-localization ros-humble-slam-toolbox \
  ros-humble-px4-msgs 2>&1 | grep -v "already installed" || true

sudo rosdep init || true
rosdep update || true

echo "==[2] Kaynak paketleri kopyala (senin eski ws'den) =="
OLD_WS=~/px4_lidar_slam_ws

# LiDAR driver:
if [ -d "$OLD_WS/src/ydlidar_ros2_driver" ]; then
  echo "[OK] YDLIDAR driver bulundu, kopyalanıyor..."
  rm -rf $WS/src/ydlidar_ros2_driver || true
  cp -r "$OLD_WS/src/ydlidar_ros2_driver" $WS/src/
else
  echo "[HATA] $OLD_WS/src/ydlidar_ros2_driver bulunamadı"
  exit 1
fi

# RF2O paketini bul ve kopyala
echo "[OK] RF2O paketi aranıyor..."
RF2O_SRC=$(find "$OLD_WS/src" -maxdepth 2 -type f -name "package.xml" -print0 2>/dev/null | xargs -0 -n1 dirname 2>/dev/null | grep -i rf2o | head -n1 || true)

if [ -n "${RF2O_SRC}" ] && [ -d "${RF2O_SRC}" ]; then
  RF2O_DIR=$(basename "${RF2O_SRC}")
  echo "[OK] RF2O bulundu: $RF2O_DIR"
  rm -rf "$WS/src/$RF2O_DIR" || true
  cp -r "$RF2O_SRC" "$WS/src/"
  echo "[OK] RF2O kopyalandı: $RF2O_DIR"
else
  echo "[UYARI] RF2O paketi otomatik bulunamadı. Elle kopyalamanız gerekecek."
  echo "  Arama yapıldı: $OLD_WS/src"
fi

echo "==[3] Bringup paketi =="
cd $WS/src
ros2 pkg create enelsis_bringup --build-type ament_python --dependencies launch launch_ros || true
mkdir -p $WS/src/enelsis_bringup/{launch,config,scripts}

echo "==[4] PX4 IMU Bridge paketi (DDS -> /imu/data) =="
cd $WS/src
ros2 pkg create px4_imu_bridge --build-type ament_python --dependencies rclpy sensor_msgs px4_msgs || true
mkdir -p $WS/src/px4_imu_bridge/px4_imu_bridge

cat > $WS/src/px4_imu_bridge/px4_imu_bridge/node.py <<'PY'
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Imu
from px4_msgs.msg import SensorCombined, VehicleImu

class Px4ImuBridge(Node):
    def __init__(self):
        super().__init__('px4_imu_bridge')
        self.declare_parameter('out_topic', '/imu/data')
        self.declare_parameter('frame_id', 'base_link')
        out_topic = self.get_parameter('out_topic').value
        self.frame_id = self.get_parameter('frame_id').value

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE
        )

        self.pub = self.create_publisher(Imu, out_topic, qos)
        self.create_subscription(SensorCombined, '/fmu/out/sensor_combined', self.on_sc, qos)
        self.create_subscription(VehicleImu, '/fmu/out/vehicle_imu', self.on_vi, qos)

        self.get_logger().info('px4_imu_bridge ready (waiting /fmu/out/*)')

    def _publish(self, gyro, acc):
        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame_id
        m.angular_velocity.x = float(gyro[0]); m.angular_velocity.y = float(gyro[1]); m.angular_velocity.z = float(gyro[2])
        m.linear_acceleration.x = float(acc[0]); m.linear_acceleration.y = float(acc[1]); m.linear_acceleration.z = float(acc[2])
        m.orientation_covariance[0] = -1.0
        self.pub.publish(m)

    def on_sc(self, msg: SensorCombined):
        self._publish(msg.gyro_rad, msg.accelerometer_m_s2)

    def on_vi(self, msg: VehicleImu):
        self._publish(msg.gyro_rad, msg.accel_m_s2)

def main():
    rclpy.init()
    node = Px4ImuBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
PY
chmod +x $WS/src/px4_imu_bridge/px4_imu_bridge/node.py

# setup.py'yi düzelt
python3 <<PY
from pathlib import Path
p = Path("$WS/src/px4_imu_bridge/setup.py")
if p.exists():
    txt = p.read_text()
    if "px4_imu_bridge = px4_imu_bridge.node:main" not in txt:
        if "entry_points={" in txt:
            txt = txt.replace("entry_points={", "entry_points={\n        'console_scripts': [\n            'px4_imu_bridge = px4_imu_bridge.node:main',\n        ],")
        else:
            txt = txt.replace("setup(", "setup(\n    entry_points={\n        'console_scripts': [\n            'px4_imu_bridge = px4_imu_bridge.node:main',\n        ],\n    },")
        p.write_text(txt)
        print("[OK] px4_imu_bridge setup.py patched")
else:
    print("[UYARI] setup.py bulunamadı, elle oluşturulacak")
PY

echo "==[5] Obstacle Bridge paketi (/scan -> /fmu/in/obstacle_distance) =="
cd $WS/src
ros2 pkg create px4_obstacle_bridge --build-type ament_python --dependencies rclpy sensor_msgs px4_msgs || true
mkdir -p $WS/src/px4_obstacle_bridge/px4_obstacle_bridge

cat > $WS/src/px4_obstacle_bridge/px4_obstacle_bridge/node.py <<'PY'
#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from px4_msgs.msg import ObstacleDistance

def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v

class ScanToObstacleDistance(Node):
    def __init__(self):
        super().__init__('scan_to_obstacle_distance')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('out_topic', '/fmu/in/obstacle_distance')
        self.declare_parameter('fov_deg', 180.0)
        self.declare_parameter('bin_deg', 5.0)
        self.declare_parameter('invert_angle', True)
        self.declare_parameter('yaw_offset_deg', 0.0)
        self.declare_parameter('min_cm', 20)
        self.declare_parameter('max_cm', 600)
        self.declare_parameter('debug', True)
        self.declare_parameter('debug_every_n', 20)

        self.scan_topic = self.get_parameter('scan_topic').value
        self.out_topic  = self.get_parameter('out_topic').value
        self.fov_deg    = float(self.get_parameter('fov_deg').value)
        self.bin_deg    = float(self.get_parameter('bin_deg').value)
        self.invert     = bool(self.get_parameter('invert_angle').value)
        self.yaw_off    = float(self.get_parameter('yaw_offset_deg').value)
        self.min_cm     = int(self.get_parameter('min_cm').value)
        self.max_cm     = int(self.get_parameter('max_cm').value)
        self.debug      = bool(self.get_parameter('debug').value)
        self.dbgN       = int(self.get_parameter('debug_every_n').value)

        self.nbins = int(round(self.fov_deg / self.bin_deg))
        self.nbins = max(self.nbins, 1)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE
        )

        self.pub = self.create_publisher(ObstacleDistance, self.out_topic, qos)
        self.sub = self.create_subscription(LaserScan, self.scan_topic, self.on_scan, qos)

        self._cnt = 0
        self.get_logger().info(f"ObstacleBridge: {self.scan_topic} -> {self.out_topic} (nbins={self.nbins})")

    def on_scan(self, scan: LaserScan):
        max_cm = clamp(self.max_cm, 1, 6000)
        dist = [max_cm] * self.nbins

        half = math.radians(self.fov_deg * 0.5)
        yaw_off = math.radians(self.yaw_off)

        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r <= 0.01:
                continue
            ang = scan.angle_min + i * scan.angle_increment
            if self.invert:
                ang = -ang
            ang += yaw_off
            if ang < -half or ang > half:
                continue

            cm = int(round(r * 100.0))
            cm = max(cm, self.min_cm)
            cm = min(cm, max_cm)

            pos = (ang + half) / math.radians(self.fov_deg)  # 0..1
            b = int(pos * self.nbins)
            b = 0 if b < 0 else (self.nbins - 1 if b >= self.nbins else b)

            if cm < dist[b]:
                dist[b] = cm

        msg = ObstacleDistance()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.frame = ObstacleDistance.MAV_FRAME_BODY_FRD
        msg.sensor_type = ObstacleDistance.SENSOR_TYPE_LASER
        msg.increment = int(round(self.bin_deg))
        msg.angle_offset = int(round(-self.fov_deg * 0.5))
        msg.min_distance = self.min_cm
        msg.max_distance = max_cm
        msg.distances = dist
        self.pub.publish(msg)

        if self.debug:
            self._cnt += 1
            if self._cnt % self.dbgN == 0:
                c0 = max(self.nbins // 2 - 1, 0)
                c1 = min(self.nbins // 2, self.nbins - 1)
                center_min = min(dist[c0], dist[c1])
                side_min = min(dist[0], dist[-1])
                self.get_logger().info(f"center_min={center_min}cm side_min={side_min}cm")

def main():
    rclpy.init()
    n = ScanToObstacleDistance()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
PY
chmod +x $WS/src/px4_obstacle_bridge/px4_obstacle_bridge/node.py

# setup.py'yi düzelt
python3 <<PY
from pathlib import Path
p = Path("$WS/src/px4_obstacle_bridge/setup.py")
if p.exists():
    txt = p.read_text()
    if "px4_obstacle_bridge = px4_obstacle_bridge.node:main" not in txt:
        if "entry_points={" in txt:
            txt = txt.replace("entry_points={", "entry_points={\n        'console_scripts': [\n            'px4_obstacle_bridge = px4_obstacle_bridge.node:main',\n        ],")
        else:
            txt = txt.replace("setup(", "setup(\n    entry_points={\n        'console_scripts': [\n            'px4_obstacle_bridge = px4_obstacle_bridge.node:main',\n        ],\n    },")
        p.write_text(txt)
        print("[OK] px4_obstacle_bridge setup.py patched")
else:
    print("[UYARI] setup.py bulunamadı, elle oluşturulacak")
PY

echo "==[6] Config dosyaları =="
cat > $WS/src/enelsis_bringup/config/ydlidar_g2.yaml <<'YAML'
ydlidar_ros2_driver_node:
  ros__parameters:
    port: /dev/ydlidar_g2
    baudrate: 230400
    frame_id: laser_frame
    angle_min: -180.0
    angle_max: 180.0
    range_min: 0.28
    range_max: 16.0
    frequency: 10.0
    intensity: false
YAML

cat > $WS/src/enelsis_bringup/config/ekf.yaml <<'YAML'
ekf_filter_node:
  ros__parameters:
    frequency: 30.0
    sensor_timeout: 0.2
    two_d_mode: true
    publish_tf: true

    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom

    odom0: /rf2o/odom
    odom0_config: [true,  true,  false,
                   false, false, true,
                   true,  true,  false,
                   false, false, true,
                   false, false, false]
    odom0_queue_size: 10

    imu0: /imu/data
    imu0_config: [false, false, false,
                  true,  true,  true,
                  false, false, false,
                  true,  true,  true,
                  true,  true,  true]
    imu0_remove_gravitational_acceleration: true
    imu0_queue_size: 20
YAML

cat > $WS/src/enelsis_bringup/config/slam_toolbox.yaml <<'YAML'
slam_toolbox:
  ros__parameters:
    mode: mapping
    scan_topic: /scan
    odom_frame: odom
    map_frame: map
    base_frame: base_link
    resolution: 0.05
    max_laser_range: 16.0
YAML

cat > $WS/src/enelsis_bringup/config/obstacle_bridge.yaml <<'YAML'
scan_to_obstacle_distance:
  ros__parameters:
    scan_topic: /scan
    out_topic: /fmu/in/obstacle_distance
    fov_deg: 180.0
    bin_deg: 5.0
    invert_angle: true
    yaw_offset_deg: 0.0
    min_cm: 20
    max_cm: 600
    debug: true
    debug_every_n: 20
YAML

echo "==[6.1] RF2O config =="
cat > $WS/src/enelsis_bringup/config/rf2o.yaml <<'YAML'
rf2o_laser_odometry:
  ros__parameters:
    publish_tf: true
    base_frame_id: base_link
    odom_frame_id: odom
    laser_frame_id: laser_frame
    output_topic: /rf2o/odom
YAML

echo "==[7] Launch dosyası =="
cat > $WS/src/enelsis_bringup/launch/full_perception.launch.py <<'PY'
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('enelsis_bringup')
    ydl  = os.path.join(pkg, 'config', 'ydlidar_g2.yaml')
    rf2  = os.path.join(pkg, 'config', 'rf2o.yaml')
    ekf  = os.path.join(pkg, 'config', 'ekf.yaml')
    slam = os.path.join(pkg, 'config', 'slam_toolbox.yaml')
    obs  = os.path.join(pkg, 'config', 'obstacle_bridge.yaml')

    # RF2O executable adı - dinamik bulunacak veya varsayılan
    rf2o_exec = 'rf2o_laser_odometry_node'
    rf2o_pkg  = 'rf2o_laser_odometry'

    return LaunchDescription([
        Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            output='screen',
            parameters=[ydl],
        ),

        Node(
            package=rf2o_pkg,
            executable=rf2o_exec,
            name='rf2o_laser_odometry',
            output='screen',
            parameters=[rf2],
            remappings=[
                ('/laser_scan', '/scan'),
                ('/odom_rf2o', '/rf2o/odom'),
            ],
        ),

        Node(
            package='px4_imu_bridge',
            executable='px4_imu_bridge',
            name='px4_imu_bridge',
            output='screen',
            parameters=[{'out_topic': '/imu/data', 'frame_id': 'base_link'}],
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf],
        ),

        Node(
            package='slam_toolbox',
            executable='sync_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam],
        ),

        Node(
            package='px4_obstacle_bridge',
            executable='px4_obstacle_bridge',
            name='scan_to_obstacle_distance',
            output='screen',
            parameters=[obs],
        ),
    ])
PY

echo "==[8] MicroXRCEAgent başlatma scripti =="
cat > $WS/src/enelsis_bringup/scripts/start_agent.sh <<'BASH'
#!/usr/bin/env bash
set -euo pipefail
DEV="${1:-/dev/px4_telem2}"
BAUD="${2:-921600}"

sudo systemctl disable --now ModemManager || true
sudo pkill -f MicroXRCEAgent || true
sleep 1
sudo fuser -k "${DEV}" 2>/dev/null || true
sleep 1

echo "[INFO] Starting MicroXRCEAgent serial --dev ${DEV} -b ${BAUD}"
export LD_LIBRARY_PATH="/usr/local/lib:${LD_LIBRARY_PATH:-}"
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "${DEV}" -b "${BAUD}" -v 6
BASH
chmod +x $WS/src/enelsis_bringup/scripts/start_agent.sh

echo "==[9] Build =="
cd $WS
rosdep install --from-paths src --ignore-src -r -y || true
colcon build --symlink-install 2>&1 | tee build.log

echo "==[10] RF2O executable doğrulama =="
source install/setup.bash 2>/dev/null || true
echo "RF2O paket kontrolü:"
ros2 pkg list | grep -i rf2o || echo "⚠️  RF2O paketi bulunamadı - launch dosyasını kontrol edin"

if ros2 pkg list | grep -q rf2o; then
    RF2O_PKG=$(ros2 pkg list | grep -i rf2o | head -1)
    echo "RF2O paketi: $RF2O_PKG"
    echo "RF2O executable'ları:"
    ros2 pkg executables "$RF2O_PKG" 2>/dev/null || echo "⚠️  Executable'lar bulunamadı"
fi

echo ""
echo "==[11] ÇALIŞTIRMA TALİMATI =="
cat <<'RUN'
# Terminal-1: Agent (TEK BAŞINA, foreground)
cd ~/enelsis_perception_ws
./src/enelsis_bringup/scripts/start_agent.sh /dev/px4_telem2 921600

# Terminal-2: ROS2 sistem
cd ~/enelsis_perception_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch enelsis_bringup full_perception.launch.py

# Terminal-3: Kontroller
source /opt/ros/humble/setup.bash
source ~/enelsis_perception_ws/install/setup.bash
ros2 topic list | egrep "scan|rf2o|imu|odometry|map|obstacle"
ros2 topic hz /scan
ros2 topic hz /fmu/in/obstacle_distance

# PX4 (QGC MAVLink Console):
# listener obstacle_distance
# Artık "never published" olmayacak.
RUN

echo ""
echo "[OK] ROS2 workspace hazır: $WS"
echo "[NOT] REBOOT önerilir (dialout/newgrp/udev otursun)."
echo "[NOT] RF2O paket adı farklıysa launch dosyasını düzenleyin."


