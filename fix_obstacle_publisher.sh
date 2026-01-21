#!/bin/bash
# Obstacle Publisher libexec Düzeltme Scripti
# Python paketleri için libexec dizini oluşturur

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

echo "=========================================="
echo "Obstacle Publisher libexec Düzeltme"
echo "=========================================="
echo ""

# libexec dizinini oluştur ve symlink'ler ekle
mkdir -p install/px4_obstacle_publisher/lib/px4_obstacle_publisher

# Executable'ları libexec'e symlink'le
if [ -f "install/px4_obstacle_publisher/bin/scan_to_obstacle_distance" ]; then
    ln -sf ../../bin/scan_to_obstacle_distance install/px4_obstacle_publisher/lib/px4_obstacle_publisher/scan_to_obstacle_distance
    echo "✓ scan_to_obstacle_distance symlink oluşturuldu"
else
    echo "⚠️  scan_to_obstacle_distance bulunamadı (build gerekli)"
fi

if [ -f "install/px4_obstacle_publisher/bin/obstacle_distance_inspector" ]; then
    ln -sf ../../bin/obstacle_distance_inspector install/px4_obstacle_publisher/lib/px4_obstacle_publisher/obstacle_distance_inspector
    echo "✓ obstacle_distance_inspector symlink oluşturuldu"
else
    echo "⚠️  obstacle_distance_inspector bulunamadı (build gerekli)"
fi

echo ""
echo "=========================================="
echo "Düzeltme tamamlandı!"
echo "=========================================="
echo ""
echo "Test için:"
echo "  ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py"
echo ""



