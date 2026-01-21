#!/bin/bash
# px4_msgs build'i arka planda çalıştır

WS_DIR="/home/ati/px4_lidar_slam_ws"
cd "$WS_DIR"

echo "=========================================="
echo "px4_msgs Build (Arka Plan)"
echo "=========================================="
echo ""
echo "px4_msgs build'i arka planda başlatılıyor..."
echo "Bu işlem 10-20 dakika sürebilir."
echo ""
echo "İlerlemeyi kontrol etmek için:"
echo "  tail -f log/latest_build/px4_msgs/stdout_stderr.log"
echo ""

# Install dizini yapısını önceden oluştur (path sorununu önlemek için)
mkdir -p install/px4_msgs/include/px4_msgs/px4_msgs/msg/detail
mkdir -p install/px4_msgs/lib
mkdir -p install/px4_msgs/share/px4_msgs

# Arka planda build et
nohup colcon build --packages-select px4_msgs --cmake-args -DCMAKE_BUILD_TYPE=Release > /tmp/px4_msgs_build.log 2>&1 &

BUILD_PID=$!
echo "Build PID: $BUILD_PID"
echo ""
echo "Build arka planda çalışıyor..."
echo "Log dosyası: /tmp/px4_msgs_build.log"
echo ""
echo "Build'i durdurmak için: kill $BUILD_PID"
echo "Build durumunu kontrol etmek için: ps aux | grep $BUILD_PID"
echo ""
echo "Build tamamlandığında bildirim için:"
echo "  tail -f /tmp/px4_msgs_build.log | grep -E '(Finished|Failed)'"





