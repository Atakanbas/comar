#!/bin/bash
# Tüm Agent'ları Temizle ve Sistemi Yeniden Başlat

echo "=========================================="
echo "SİSTEM TEMİZLEME VE YENİDEN BAŞLATMA"
echo "=========================================="
echo ""

# 1. Tüm Agent'ları durdur
echo "[1/4] Tüm MicroXRCEAgent process'leri durduruluyor..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2

# Kaç tane agent process'i kaldı?
REMAINING=$(ps aux | grep -c "MicroXRCEAgent" | grep -v grep || echo "0")
if [ "$REMAINING" -gt "1" ]; then
    echo "⚠️  Hala $REMAINING agent process'i var, zorla durduruluyor..."
    sudo killall -9 MicroXRCEAgent 2>/dev/null || true
    sleep 2
fi
echo "✓ Agent'lar durduruldu"
echo ""

# 2. ROS2 launch'ı durdur
echo "[2/4] ROS2 launch process'leri durduruluyor..."
pkill -f "ros2 launch" 2>/dev/null || true
pkill -f "ydlidar_ros2_driver_node" 2>/dev/null || true
pkill -f "px4_to_imu_bridge" 2>/dev/null || true
pkill -f "rf2o_laser_odometry" 2>/dev/null || true
sleep 2
echo "✓ ROS2 process'leri durduruldu"
echo ""

# 3. Port'ları temizle
echo "[3/4] Port'lar temizleniyor..."
sudo fuser -k /dev/ydlidar_g2 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
REAL_PORT=$(readlink -f /dev/px4_telem2 2>/dev/null || echo "")
if [ -n "$REAL_PORT" ] && [ "$REAL_PORT" != "/dev/px4_telem2" ]; then
    sudo fuser -k "$REAL_PORT" 2>/dev/null || true
fi
sleep 2
echo "✓ Port'lar temizlendi"
echo ""

# 4. Sistemi yeniden başlat
echo "[4/4] Sistem yeniden başlatılıyor..."
echo ""
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh

echo ""
echo "=========================================="
echo "Temizleme ve başlatma tamamlandı!"
echo "=========================================="
