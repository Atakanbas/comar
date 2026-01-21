#!/bin/bash
# ROS 2 Humble + YDLIDAR G2 + RF2O + SLAM Toolbox + Pixhawk 6X Kurulum Scripti
# Yeni dokümana göre güncellenmiş versiyon
# Bu scripti çalıştırmak için: bash kurulum_scripti.sh

set -e  # Hata durumunda dur

echo "=========================================="
echo "ROS 2 Humble + Robot Entegrasyon Kurulumu"
echo "=========================================="
echo ""

# 1) Ubuntu 22.04 ilk güncelleme + temel araçlar
echo "[1/10] OS hazırlık ve temel paketler kuruluyor..."
sudo apt update
sudo apt -y upgrade
sudo apt -y install git curl wget nano build-essential cmake pkg-config \
  python3-pip python3-venv \
  udev net-tools
echo "✓ OS hazırlık tamamlandı"
echo ""

# 2) ROS 2 Humble (Ubuntu 22.04) – "Desktop" kur
echo "[2/10] ROS 2 Humble Desktop kuruluyor..."
# Locale
sudo apt -y install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Repo anahtarı + kaynak listesi
sudo apt -y install software-properties-common curl
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | \
sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt -y install ros-humble-desktop python3-colcon-common-extensions

# Ortam
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source /opt/ros/humble/setup.bash

# Faydalı ek paketler
sudo apt -y install ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher-gui ros-humble-tf2-tools \
  ros-humble-slam-toolbox ros-humble-robot-localization

echo "✓ ROS 2 Humble kurulumu tamamlandı"
echo ""

# Kontrol
echo "ROS2 versiyonu kontrol ediliyor..."
ros2 --version || echo "UYARI: ros2 komutu bulunamadı"
rviz2 --version || echo "UYARI: rviz2 komutu bulunamadı"
echo ""

# 3) Workspace hazırlık
echo "[3/10] Workspace hazırlanıyor..."
cd ~/px4_lidar_slam_ws
mkdir -p src
echo "✓ Workspace hazır"
echo ""

# 4) YDLIDAR SDK + ROS2 Driver (G2) – kaynaklardan kur
echo "[4/10] YDLIDAR SDK ve driver kuruluyor..."
cd ~/px4_lidar_slam_ws/src
if [ ! -d "YDLidar-SDK" ]; then
    git clone https://github.com/YDLIDAR/YDLidar-SDK.git
fi
cd YDLidar-SDK
mkdir -p build && cd build
cmake ..
make -j"$(nproc)"
sudo make install
sudo ldconfig
cd ~/px4_lidar_slam_ws/src
if [ ! -d "ydlidar_ros2_driver" ]; then
    git clone https://github.com/YDLIDAR/ydlidar_ros2_driver.git
fi
echo "✓ YDLIDAR SDK ve driver kurulumu tamamlandı"
echo ""

# 5) RF2O (ROS2 Humble uyumlu port) kur
echo "[5/10] RF2O paketi kuruluyor..."
cd ~/px4_lidar_slam_ws/src
if [ ! -d "rf2o_laser_odometry" ]; then
    git clone https://github.com/Adlink-ROS/rf2o_laser_odometry.git
fi
cd rf2o_laser_odometry
# humble-devel branch'ini kontrol et ve checkout yap
if git branch -a | grep -q "humble-devel"; then
    git checkout humble-devel
    echo "✓ humble-devel branch'i kullanılıyor"
elif git branch -a | grep -q "ros2"; then
    git checkout ros2
    echo "✓ ros2 branch'i kullanılıyor"
elif git branch -a | grep -q "humble"; then
    git checkout humble
    echo "✓ humble branch'i kullanılıyor"
fi
echo "✓ RF2O kurulumu tamamlandı"
echo ""

# 6) px4_msgs
echo "[6/10] px4_msgs paketi kuruluyor..."
cd ~/px4_lidar_slam_ws/src
if [ ! -d "px4_msgs" ]; then
    git clone https://github.com/PX4/px4_msgs.git
fi
echo "✓ px4_msgs kurulumu tamamlandı"
echo ""

# 7) Custom paketleri oluştur (enelsis_robot_description, enelsis_px4_bridge, enelsis_bringup)
echo "[7/10] Custom paketler oluşturuluyor..."
cd ~/px4_lidar_slam_ws/src

# enelsis_robot_description
if [ ! -d "enelsis_robot_description" ]; then
    ros2 pkg create enelsis_robot_description --build-type ament_cmake
    mkdir -p enelsis_robot_description/urdf
fi

# enelsis_px4_bridge
if [ ! -d "enelsis_px4_bridge" ]; then
    ros2 pkg create enelsis_px4_bridge --build-type ament_python --dependencies rclpy sensor_msgs px4_msgs
    mkdir -p enelsis_px4_bridge/enelsis_px4_bridge
    touch enelsis_px4_bridge/enelsis_px4_bridge/__init__.py
fi

# enelsis_bringup
if [ ! -d "enelsis_bringup" ]; then
    ros2 pkg create enelsis_bringup --build-type ament_python \
      --dependencies rclpy launch launch_ros
    mkdir -p enelsis_bringup/launch enelsis_bringup/config
fi

echo "✓ Custom paketler oluşturuldu"
echo ""

# 8) MicroXRCEAgent (opsiyonel - kaynaktan derle)
echo "[8/10] MicroXRCEAgent kuruluyor (kaynaktan derleme)..."
cd ~/px4_lidar_slam_ws/src
if [ ! -d "Micro-XRCE-DDS-Agent" ]; then
    git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
fi
cd Micro-XRCE-DDS-Agent
mkdir -p build && cd build
cmake ..
make -j"$(nproc)"
sudo make install
echo "✓ MicroXRCEAgent kurulumu tamamlandı"
echo ""

# 9) Tüm paketleri build et
echo "[9/10] Tüm paketler build ediliyor..."
cd ~/px4_lidar_slam_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
echo "✓ Build tamamlandı"
echo ""

# 10) Kullanıcıyı dialout grubuna ekle
echo "[10/10] Kullanıcı dialout grubuna ekleniyor..."
sudo usermod -a -G dialout $USER
echo "✓ Kullanıcı dialout grubuna eklendi (yeni oturumda aktif olacak)"
echo ""

echo "=========================================="
echo "KURULUM TAMAMLANDI!"
echo "=========================================="
echo ""
echo "SONRAKI ADIMLAR:"
echo "1. Yeni bir terminal açın veya: source ~/.bashrc"
echo "2. Custom paket dosyalarını oluşturun (setup_paketler.sh scriptini çalıştırın)"
echo "3. UDEV kurallarını oluşturun (udev_kurallari_template.sh)"
echo "4. PX4/QGC parametrelerini ayarlayın:"
echo "   - UXRCE_DDS_CFG = 102 (TELEM2)"
echo "   - SER_TEL2_BAUD = 921600"
echo "   - MAV_1_CONFIG = 0 (Disable)"
echo "   - UXRCE_DDS_DOM_ID = 0"
echo "5. MicroXRCEAgent'ı başlatın: sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600"
echo "6. ROS2 launch'ı başlatın: ros2 launch enelsis_bringup full_mapping.launch.py"
echo ""
