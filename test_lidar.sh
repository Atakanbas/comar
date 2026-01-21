#!/bin/bash
# LiDAR Test Scripti
# LiDAR'ın çalışıp çalışmadığını test eder

set -e

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

echo "=========================================="
echo "LiDAR Test"
echo "=========================================="
echo ""

# Port kontrolü
echo "[1/4] Port kontrolü..."
if [ ! -e "/dev/ydlidar_g2" ]; then
    echo "✗ HATA: /dev/ydlidar_g2 bulunamadı!"
    exit 1
fi

REAL_PORT=$(readlink -f /dev/ydlidar_g2)
echo "✓ Port: /dev/ydlidar_g2 → $REAL_PORT"

# Port erişim kontrolü
if ! stty -F /dev/ydlidar_g2 >/dev/null 2>&1; then
    echo "⚠️  Port erişim sorunu! Temizleniyor..."
    fuser -k /dev/ydlidar_g2 2>/dev/null || true
    sleep 1
fi

# Port reset
echo "[2/4] Port reset ediliyor..."
stty -F /dev/ydlidar_g2 230400 cs8 -cstopb -parenb raw -echo 2>/dev/null || true
sleep 1
echo "✓ Port reset edildi"

# Eski process'leri temizle
echo "[3/4] Eski process'leri temizliyorum..."
pkill -f ydlidar 2>/dev/null || true
sleep 2
echo "✓ Temizlik tamamlandı"

# ROS2 environment
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"

# LiDAR test
echo "[4/4] LiDAR test ediliyor..."
echo ""
echo "LiDAR başlatılıyor (10 saniye test)..."
echo "Durdurmak için: Ctrl+C"
echo ""

timeout 10 ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node \
    --ros-args \
    -p port:=/dev/ydlidar_g2 \
    -p baudrate:=230400 \
    -p frequency:=10.0 \
    -p lidar_type:=1 \
    -p frame_id:=laser_frame \
    2>&1 | tee /tmp/lidar_test.log || true

echo ""
echo "=========================================="
echo "Test tamamlandı"
echo "=========================================="
echo ""

# Log analizi
if grep -q "Failed to start scan mode" /tmp/lidar_test.log 2>/dev/null; then
    echo "✗ HATA: Scan mode başlatılamadı!"
    echo ""
    echo "Olası nedenler:"
    echo "  1. LiDAR motoru dönmüyor (fiziksel kontrol gerekli)"
    echo "  2. USB kablosu sorunlu (çıkar-tak dene)"
    echo "  3. LiDAR güç sorunu"
    echo ""
    echo "Çözüm:"
    echo "  1. LiDAR'ın fiziksel olarak döndüğünü kontrol et"
    echo "  2. USB kablosunu çıkar-tak"
    echo "  3. LiDAR'ı yeniden başlat"
    exit 1
elif grep -q "Lidar successfully connected" /tmp/lidar_test.log 2>/dev/null; then
    echo "✓ LiDAR bağlandı"
    
    # Topic kontrolü
    echo ""
    echo "Topic kontrolü (5 saniye)..."
    sleep 5
    if timeout 3 ros2 topic list 2>&1 | grep -q "^/scan$"; then
        echo "✓ /scan topic yayınlanıyor!"
        ros2 topic hz /scan --window 5 2>&1 | head -3 || true
    else
        echo "⚠️  /scan topic henüz yayınlanmıyor"
    fi
fi

echo ""
echo "Log dosyası: /tmp/lidar_test.log"

