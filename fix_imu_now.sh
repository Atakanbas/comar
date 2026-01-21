#!/bin/bash
# IMU Sorunu Hızlı Çözüm Scripti

echo "=========================================="
echo "IMU SORUNU ÇÖZÜMÜ"
echo "=========================================="
echo ""

WS_DIR="/home/ati/px4_lidar_slam_ws"
cd "$WS_DIR"

echo "[1/3] px4_msgs build dizinleri temizleniyor..."
rm -rf build/px4_msgs install/px4_msgs log/px4_msgs
echo "✓ Temizlik tamamlandı"
echo ""

echo "[2/3] px4_msgs build ediliyor..."
echo "   Bu işlem 10-20 dakika sürebilir."
echo "   İptal etmek için Ctrl+C"
echo ""

colcon build --packages-select px4_msgs --symlink-install

if [ $? -eq 0 ]; then
    echo ""
    echo "=========================================="
    echo "✓ px4_msgs build başarılı!"
    echo "=========================================="
    echo ""
    echo "[3/3] Sistemi yeniden başlat:"
    echo "   bash baslat_sistem.sh"
    echo ""
    echo "Sonra IMU verilerini kontrol et:"
    echo "   ros2 topic echo /imu/data_cov --once | egrep 'angular_velocity'"
else
    echo ""
    echo "=========================================="
    echo "✗ px4_msgs build başarısız"
    echo "=========================================="
    echo ""
    echo "Hata log'larını kontrol et:"
    echo "   cat log/latest_build/px4_msgs/stdout_stderr.log"
fi
