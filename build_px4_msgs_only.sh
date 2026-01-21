#!/bin/bash
# px4_msgs build script - sadece px4_msgs'i build eder

cd /home/ati/px4_lidar_slam_ws

echo "px4_msgs build ediliyor (bu uzun sürebilir, ~10-20 dakika)..."
echo "İptal etmek için Ctrl+C"
echo ""

colcon build --packages-select px4_msgs --symlink-install

if [ $? -eq 0 ]; then
    echo ""
    echo "✓ px4_msgs build başarılı!"
    echo "Şimdi tüm workspace'i build edebilirsin: colcon build"
else
    echo ""
    echo "✗ px4_msgs build başarısız"
fi





