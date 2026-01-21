#!/bin/bash
# Obstacle Distance Test Scripti
# /fmu/in/obstacle_distance topic'inin sürekli yayınlanıp yayınlanmadığını kontrol eder

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"

echo "=========================================="
echo "Obstacle Distance Test"
echo "=========================================="
echo ""

# Topic kontrolü
echo "[1/3] Topic kontrolü..."
if ! timeout 3 ros2 topic list 2>&1 | grep -q "/fmu/in/obstacle_distance"; then
    echo "✗ HATA: /fmu/in/obstacle_distance topic bulunamadı!"
    echo ""
    echo "Olası nedenler:"
    echo "  1. px4_obstacle_bridge çalışmıyor"
    echo "  2. /scan topic yayınlanmıyor"
    echo "  3. PX4 MicroXRCE-DDS bağlantısı yok"
    echo ""
    exit 1
fi
echo "✓ Topic bulundu"

# Frekans kontrolü
echo ""
echo "[2/3] Frekans kontrolü (10 saniye)..."
FREQ=$(timeout 10 ros2 topic hz /fmu/in/obstacle_distance 2>&1 | grep "average rate" | awk '{print $3}' || echo "0")
if [ "$FREQ" != "0" ] && [ $(echo "$FREQ > 0.5" | bc 2>/dev/null || echo "0") -eq 1 ]; then
    echo "✓ Topic sürekli yayınlanıyor: ~${FREQ} Hz"
else
    echo "⚠️  UYARI: Topic yavaş yayınlanıyor veya durmuş!"
    echo "   Frekans: ${FREQ} Hz (beklenen: >0.5 Hz)"
fi

# Son mesaj kontrolü
echo ""
echo "[3/3] Son mesaj kontrolü..."
ros2 topic echo /fmu/in/obstacle_distance --once 2>&1 | head -20 || echo "✗ Mesaj alınamadı!"

echo ""
echo "=========================================="
echo "Test tamamlandı"
echo "=========================================="

