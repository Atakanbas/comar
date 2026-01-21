#!/bin/bash
# PX4 Bağlantı Sorunlarını Düzeltme Scripti

echo "=========================================="
echo "PX4 BAĞLANTI SORUNLARI DÜZELTME"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# 1. Eski process'leri temizle
echo "[1/5] Eski process'ler temizleniyor..."
pkill -f "MicroXRCEAgent" 2>/dev/null || true
pkill -f "ros2 launch" 2>/dev/null || true
sudo pkill -f "MicroXRCEAgent.*px4_telem2" 2>/dev/null || true
sleep 2
echo "✓ Temizlik tamamlandı"
echo ""

# 2. Port kontrolü
echo "[2/5] Port kontrolü..."
PX4_PORT=""
if [ -e "/dev/px4_telem2" ]; then
    PX4_PORT="/dev/px4_telem2"
    REAL_PORT=$(readlink -f /dev/px4_telem2)
    echo "✓ /dev/px4_telem2 bulundu (PX4 TELEM2 port - symlink → $REAL_PORT)"
elif [ -e "/dev/ttyUSB2" ]; then
    PX4_PORT="/dev/ttyUSB2"
    echo "✓ /dev/ttyUSB2 bulundu (PX4 TELEM2 port - direkt)"
elif [ -e "/dev/ttyUSB0" ]; then
    PX4_PORT="/dev/ttyUSB0"
    echo "✓ /dev/ttyUSB0 bulundu (PX4 TELEM2 port - direkt, fallback)"
else
    echo "✗ HATA: PX4 port bulunamadı!"
    echo "   /dev/px4_telem2, /dev/ttyUSB2 veya /dev/ttyUSB0 bulunamadı"
    exit 1
fi

# Port'u temizle
sudo fuser -k "$PX4_PORT" 2>/dev/null || true
sleep 1
echo "✓ Port temizlendi"
echo ""

# 3. MicroXRCEAgent'ı başlat
echo "[3/5] MicroXRCEAgent başlatılıyor..."
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent.log"

# Library path
if [ -d "/usr/local/lib" ]; then
    export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
fi

# Agent'ı başlat
# NOT: --discovery flag'i SERIAL transport'ta desteklenmiyor, kaldırıldı
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "$PX4_PORT" -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

# Agent'ın başlamasını bekle
echo "   Agent başlatılıyor (5 saniye bekleniyor)..."
sleep 5

# Agent çalışıyor mu kontrol et
if ! ps -p $AGENT_PID > /dev/null 2>&1; then
    echo "✗ HATA: MicroXRCEAgent başlatılamadı!"
    echo "   Log dosyasını kontrol edin: $AGENT_LOG"
    if [ -f "$AGENT_LOG" ]; then
        echo ""
        echo "   Son 20 satır:"
        tail -20 "$AGENT_LOG"
    fi
    exit 1
fi

echo "✓ MicroXRCEAgent başlatıldı (PID: $AGENT_PID)"
echo ""

# 4. ROS2 environment
echo "[4/5] ROS2 environment hazırlanıyor..."
source /opt/ros/humble/setup.bash 2>/dev/null
[ -f "$WS_DIR/install/setup.bash" ] && source "$WS_DIR/install/setup.bash" 2>/dev/null
echo "✓ ROS2 environment hazır"
echo ""

# 5. PX4 topic'lerini kontrol et
echo "[5/5] PX4 topic'leri kontrol ediliyor..."
echo "   Bekleniyor (10 saniye)..."
sleep 10

echo ""
echo "   /fmu/out/vehicle_attitude:"
timeout 3 ros2 topic hz /fmu/out/vehicle_attitude 2>&1 | head -3 || echo "     ✗ Topic yok veya veri gelmiyor"
echo ""
echo "   /fmu/out/sensor_combined:"
timeout 3 ros2 topic hz /fmu/out/sensor_combined 2>&1 | head -3 || echo "     ✗ Topic yok veya veri gelmiyor"
echo ""

echo "=========================================="
echo "DÜZELTME TAMAMLANDI"
echo "=========================================="
echo ""
echo "Eğer topic'ler hala gelmiyorsa:"
echo "1. PX4 parametrelerini kontrol et (QGroundControl):"
echo "   - UXRCE_DDS_CFG = 102 (TELEM2)"
echo "   - SER_TEL2_BAUD = 921600"
echo "   - MAV_1_CONFIG = 0 (Disable)"
echo "   - UXRCE_DDS_DOM_ID = 0"
echo ""
echo "2. Pixhawk'ı REBOOT et"
echo ""
echo "3. MicroXRCEAgent log'unu kontrol et:"
echo "   tail -f $AGENT_LOG"
echo ""



