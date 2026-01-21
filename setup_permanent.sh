#!/bin/bash
# Kalıcı Setup Scripti - PC kapanıp açılınca otomatik çalışması için
# Bu script'i bir kez çalıştır, sonra her açılışta otomatik çalışacak

echo "=========================================="
echo "KALICI SETUP AYARLARI"
echo "=========================================="
echo ""

# 1. ROS2 Workspace Setup'ı bashrc'ye ekle
BASHRC_FILE="$HOME/.bashrc"
WS_DIR="$HOME/px4_lidar_slam_ws"

echo "[1/3] ROS2 Workspace setup bashrc'ye ekleniyor..."

# Eğer zaten eklenmemişse ekle
if ! grep -q "px4_lidar_slam_ws/install/setup.bash" "$BASHRC_FILE"; then
    echo "" >> "$BASHRC_FILE"
    echo "# ROS2 Workspace Setup (px4_lidar_slam_ws)" >> "$BASHRC_FILE"
    echo "if [ -f \"$WS_DIR/install/setup.bash\" ]; then" >> "$BASHRC_FILE"
    echo "    source \"$WS_DIR/install/setup.bash\"" >> "$BASHRC_FILE"
    echo "fi" >> "$BASHRC_FILE"
    echo "✓ Workspace setup bashrc'ye eklendi"
else
    echo "✓ Workspace setup zaten bashrc'de var"
fi

# 2. UDEV Rules kontrolü
echo ""
echo "[2/3] UDEV Rules kontrol ediliyor..."

if [ -f "/etc/udev/rules.d/99-ydlidar-g2.rules" ]; then
    echo "✓ YDLIDAR UDEV kuralı mevcut"
else
    echo "⚠️  YDLIDAR UDEV kuralı bulunamadı"
    echo "   Çalıştır: sudo bash udev_olustur_manuel.sh"
fi

if [ -f "/etc/udev/rules.d/99-serial-open.rules" ]; then
    echo "✓ Serial port UDEV kuralı mevcut"
else
    echo "⚠️  Serial port UDEV kuralı bulunamadı"
fi

# 3. Port kontrolü
echo ""
echo "[3/3] Port kontrolü yapılıyor..."

if [ -L "/dev/ydlidar_g2" ]; then
    YDLIDAR_TARGET=$(readlink -f /dev/ydlidar_g2)
    echo "✓ /dev/ydlidar_g2 -> $YDLIDAR_TARGET"
else
    echo "⚠️  /dev/ydlidar_g2 bulunamadı (cihaz takılı değil veya UDEV kuralı çalışmıyor)"
fi

if [ -L "/dev/px4_telem2" ]; then
    PX4_TARGET=$(readlink -f /dev/px4_telem2)
    echo "✓ /dev/px4_telem2 -> $PX4_TARGET"
else
    echo "⚠️  /dev/px4_telem2 bulunamadı (cihaz takılı değil veya UDEV kuralı çalışmıyor)"
fi

echo ""
echo "=========================================="
echo "KALICI SETUP TAMAMLANDI"
echo "=========================================="
echo ""
echo "Yeni terminal aç veya şunu çalıştır:"
echo "  source ~/.bashrc"
echo ""
echo "Sistem her açılışta otomatik çalışacak:"
echo "  bash $WS_DIR/baslat_sistem.sh"
echo ""





