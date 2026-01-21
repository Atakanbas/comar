#!/bin/bash
# px4_msgs build hatası düzeltme scripti

echo "=========================================="
echo "px4_msgs Build Hatası Düzeltme"
echo "=========================================="
echo ""

WS_DIR="/home/ati/px4_lidar_slam_ws"
cd "$WS_DIR"

echo "[1/3] px4_msgs build/install dizinleri temizleniyor..."
rm -rf build/px4_msgs install/px4_msgs log/px4_msgs
echo "✓ Temizlik tamamlandı"
echo ""

echo "[2/3] Install dizini yapısı oluşturuluyor..."
mkdir -p install/px4_msgs/include/px4_msgs/px4_msgs/msg/detail
echo "✓ Dizin yapısı oluşturuldu"
echo ""

echo "[3/3] px4_msgs build ediliyor (bu uzun sürebilir, ~10-20 dakika)..."
echo "   İptal etmek için Ctrl+C"
echo ""

colcon build --packages-select px4_msgs --cmake-args -DCMAKE_BUILD_TYPE=Release

if [ $? -eq 0 ]; then
    echo ""
    echo "=========================================="
    echo "✓ px4_msgs build başarılı!"
    echo "=========================================="
    echo ""
    echo "Şimdi tüm workspace'i build edebilirsin:"
    echo "  colcon build"
else
    echo ""
    echo "=========================================="
    echo "✗ px4_msgs build başarısız"
    echo "=========================================="
    echo ""
    echo "Alternatif: px4_msgs'i atlayarak diğer paketleri build et:"
    echo "  colcon build --packages-ignore px4_msgs"
fi





