#!/bin/bash
# HIZLI DÜZELTME: Tüm sistemi temizle ve yeniden başlat

echo "=========================================="
echo "HIZLI DÜZELTME - TÜM SİSTEM TEMİZLİĞİ"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# 1. TÜM PROCESS'LERİ DURDUR
echo "[1/4] Tüm process'ler durduruluyor..."
pkill -f "ros2 launch" 2>/dev/null || true
pkill -f "MicroXRCEAgent" 2>/dev/null || true
sudo pkill -f "MicroXRCEAgent.*px4_telem2" 2>/dev/null || true
pkill -f "ydlidar_ros2_driver_node" 2>/dev/null || true
pkill -f "rf2o_laser_odometry" 2>/dev/null || true
pkill -f "ekf_node" 2>/dev/null || true
pkill -f "slam_toolbox" 2>/dev/null || true
pkill -f "px4_to_imu_bridge" 2>/dev/null || true
pkill -f "scan_to_obstacle_distance" 2>/dev/null || true
sleep 3
echo "✓ Tüm process'ler durduruldu"
echo ""

# 2. PORT'LARI TEMİZLE
echo "[2/4] Port'lar temizleniyor..."
sudo fuser -k /dev/ydlidar_g2 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2
echo "✓ Port'lar temizlendi"
echo ""

# PX4 port kontrolü - önce symlink, sonra direkt port
PX4_PORT=""
if [ -e "/dev/px4_telem2" ]; then
    PX4_PORT="/dev/px4_telem2"
    echo "✓ PX4 port: /dev/px4_telem2 (symlink)"
elif [ -e "/dev/ttyUSB0" ]; then
    PX4_PORT="/dev/ttyUSB0"
    echo "✓ PX4 port: /dev/ttyUSB0 (direkt)"
else
    echo "✗ HATA: PX4 port bulunamadı!"
    exit 1
fi
echo ""

# 3. MicroXRCEAgent'ı BAŞLAT
echo "[3/4] MicroXRCEAgent başlatılıyor..."
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent.log"

if [ -d "/usr/local/lib" ]; then
    export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
fi

# NOT: --discovery flag'i SERIAL transport'ta desteklenmiyor
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "$PX4_PORT" -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "   Agent başlatılıyor (10 saniye bekleniyor - PX4 bağlantısı için)..."
sleep 10

if ! ps -p $AGENT_PID > /dev/null 2>&1; then
    echo "✗ HATA: MicroXRCEAgent başlatılamadı!"
    echo "   Log: $AGENT_LOG"
    tail -20 "$AGENT_LOG" 2>/dev/null || true
    exit 1
fi

echo "✓ MicroXRCEAgent başlatıldı (PID: $AGENT_PID)"
echo ""

# 4. PX4 TOPIC'LERİNİ KONTROL ET
echo "[4/4] PX4 topic'leri kontrol ediliyor..."
source /opt/ros/humble/setup.bash 2>/dev/null
[ -f "$WS_DIR/install/setup.bash" ] && source "$WS_DIR/install/setup.bash" 2>/dev/null

echo "   /fmu/out/vehicle_attitude:"
timeout 3 ros2 topic hz /fmu/out/vehicle_attitude 2>&1 | head -3 || echo "     ✗ Topic yok veya veri gelmiyor"
echo ""
echo "   /fmu/out/sensor_combined:"
timeout 3 ros2 topic hz /fmu/out/sensor_combined 2>&1 | head -3 || echo "     ✗ Topic yok veya veri gelmiyor"
echo ""

echo "=========================================="
echo "TEMİZLİK TAMAMLANDI"
echo "=========================================="
echo ""
echo "Şimdi sistemi başlat:"
echo "  bash baslat_sistem.sh"
echo ""
echo "VEYA PX4 topic'leri hala gelmiyorsa:"
echo "  1. QGroundControl'de parametreleri kontrol et"
echo "  2. Pixhawk'ı REBOOT et"
echo "  3. Tekrar: bash baslat_sistem.sh"
echo ""



