#!/bin/bash
# PX4 Bridge ve IMU Verisi Kontrol Scripti

echo "=========================================="
echo "PX4 BRIDGE VE IMU VERİSİ KONTROLÜ"
echo "=========================================="
echo ""

# ROS2 environment
source /opt/ros/humble/setup.bash 2>/dev/null
[ -f "$HOME/px4_lidar_slam_ws/install/setup.bash" ] && source "$HOME/px4_lidar_slam_ws/install/setup.bash" 2>/dev/null

echo "[1/6] MicroXRCEAgent Kontrolü"
AGENT_PID=$(pgrep -f "MicroXRCEAgent.*serial")
if [ -n "$AGENT_PID" ]; then
    echo "✓ MicroXRCEAgent çalışıyor (PID: $AGENT_PID)"
    ps aux | grep "MicroXRCEAgent.*serial" | grep -v grep | head -1
else
    echo "✗ MicroXRCEAgent çalışmıyor!"
    echo "   Çözüm: bash baslat_sistem.sh"
fi
echo ""

echo "[2/6] PX4 Topic'leri Kontrolü"
echo "   /fmu/out/vehicle_attitude:"
timeout 2 ros2 topic hz /fmu/out/vehicle_attitude 2>&1 | head -3 || echo "     ✗ Topic yok veya veri gelmiyor"
echo ""
echo "   /fmu/out/sensor_combined:"
timeout 2 ros2 topic hz /fmu/out/sensor_combined 2>&1 | head -3 || echo "     ✗ Topic yok veya veri gelmiyor"
echo ""

echo "[3/6] IMU Bridge Node Kontrolü"
IMU_BRIDGE_NODE=$(ros2 node list 2>/dev/null | grep -E "px4_to_imu_bridge|px4_imu_bridge")
if [ -n "$IMU_BRIDGE_NODE" ]; then
    echo "✓ IMU Bridge node çalışıyor: $IMU_BRIDGE_NODE"
    ros2 node info "$IMU_BRIDGE_NODE" 2>/dev/null | grep -E "Subscribers|Publishers" | head -4
else
    echo "✗ IMU Bridge node çalışmıyor!"
    echo "   Çözüm: Launch dosyası kontrol edilmeli"
fi
echo ""

echo "[4/6] IMU Topic'leri Kontrolü"
echo "   /imu/data:"
timeout 2 ros2 topic hz /imu/data 2>&1 | head -3 || echo "     ✗ Topic yok veya veri gelmiyor"
echo ""
echo "   /imu/data_cov:"
timeout 2 ros2 topic hz /imu/data_cov 2>&1 | head -3 || echo "     ✗ Topic yok veya veri gelmiyor"
echo ""

echo "[5/6] Obstacle Distance Kontrolü"
OBSTACLE_NODE=$(ros2 node list 2>/dev/null | grep scan_to_obstacle)
if [ -n "$OBSTACLE_NODE" ]; then
    echo "✓ Obstacle Distance node çalışıyor: $OBSTACLE_NODE"
    echo "   /fmu/in/obstacle_distance:"
    timeout 2 ros2 topic hz /fmu/in/obstacle_distance 2>&1 | head -3 || echo "     ✗ Topic yok veya veri gelmiyor"
else
    echo "✗ Obstacle Distance node çalışmıyor!"
fi
echo ""

echo "[6/6] Port Kontrolü"
PX4_PORT=""
if [ -e "/dev/px4_telem2" ]; then
    PX4_PORT="/dev/px4_telem2"
    REAL_PORT=$(readlink -f /dev/px4_telem2)
    echo "✓ /dev/px4_telem2 mevcut (PX4 TELEM2 port - symlink → $REAL_PORT)"
elif [ -e "/dev/ttyUSB2" ]; then
    PX4_PORT="/dev/ttyUSB2"
    echo "✓ /dev/ttyUSB2 mevcut (PX4 TELEM2 port - direkt)"
elif [ -e "/dev/ttyUSB0" ]; then
    PX4_PORT="/dev/ttyUSB0"
    echo "✓ /dev/ttyUSB0 mevcut (PX4 TELEM2 port - direkt, fallback)"
else
    echo "✗ PX4 port bulunamadı!"
    echo "   /dev/px4_telem2, /dev/ttyUSB2 veya /dev/ttyUSB0 bulunamadı"
    echo ""
    exit 0
fi

PORT_USAGE=$(lsof "$PX4_PORT" 2>/dev/null | grep -v COMMAND | head -1)
if [ -n "$PORT_USAGE" ]; then
    echo "   Port kullanımı: $PORT_USAGE"
else
    echo "   ⚠️  Port kullanılmıyor (MicroXRCEAgent bağlanamıyor olabilir)"
fi
echo ""

echo "=========================================="
echo "ÖNERİLER"
echo "=========================================="
echo ""
echo "1. MicroXRCEAgent çalışmıyorsa:"
echo "   bash baslat_sistem.sh"
echo ""
echo "2. PX4 topic'leri gelmiyorsa:"
echo "   - PX4 parametrelerini kontrol et (QGroundControl):"
echo "     * UXRCE_DDS_CFG = 102 (TELEM2)"
echo "     * SER_TEL2_BAUD = 921600"
echo "     * MAV_1_CONFIG = 0 (Disable)"
echo "     * UXRCE_DDS_DOM_ID = 0"
echo "   - Pixhawk'ı REBOOT et"
echo ""
echo "3. IMU Bridge node çalışmıyorsa:"
echo "   - Launch dosyasını kontrol et"
echo "   - Node log'larını kontrol et: ros2 node info <node_name>"
echo ""
echo "4. Obstacle Distance gitmiyorsa:"
echo "   - Önce IMU bridge'in çalışması gerekiyor"
echo "   - /scan topic'i var mı kontrol et: ros2 topic hz /scan"
echo ""



