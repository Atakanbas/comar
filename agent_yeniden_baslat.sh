#!/bin/bash
# MicroXRCEAgent'ı yeniden başlatma scripti
# PX4 topic'leri gelmiyorsa kullan

echo "=========================================="
echo "MicroXRCEAgent YENİDEN BAŞLATMA"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# 1. Eski Agent'ı durdur
echo "[1/3] Eski Agent durduruluyor..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
REAL_PORT=$(readlink -f /dev/px4_telem2 2>/dev/null || echo "/dev/ttyUSB1")
sudo fuser -k "$REAL_PORT" 2>/dev/null || true
sleep 3
echo "✓ Eski Agent durduruldu"
echo ""

# 2. Port kontrolü
echo "[2/3] Port kontrolü..."
if [ ! -e "/dev/px4_telem2" ]; then
    echo "✗ HATA: /dev/px4_telem2 bulunamadı!"
    exit 1
fi
echo "✓ Port bulundu: /dev/px4_telem2 → $(readlink -f /dev/px4_telem2)"
echo ""

# 3. Agent'ı yeniden başlat
echo "[3/3] Agent yeniden başlatılıyor..."
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent.log"

# LD_LIBRARY_PATH'i ayarla
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
[ -f "$WS_DIR/install/px4_msgs/lib" ] && export LD_LIBRARY_PATH="$WS_DIR/install/px4_msgs/lib:$LD_LIBRARY_PATH"
[ -f "$WS_DIR/install/microxrcedds_agent/lib" ] && export LD_LIBRARY_PATH="$WS_DIR/install/microxrcedds_agent/lib:$LD_LIBRARY_PATH"
export LD_LIBRARY_PATH="/opt/ros/humble/lib/x86_64-linux-gnu:/opt/ros/humble/lib:$LD_LIBRARY_PATH"

# Agent'ı başlat
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "✓ Agent başlatıldı (PID: $AGENT_PID)"
echo "  Log: $AGENT_LOG"
echo ""

# Handshake için bekle
echo "Handshake için 25 saniye bekleniyor..."
for i in {25..1}; do
    echo -ne "\r  Kalan: $i saniye..."
    sleep 1
done
echo -ne "\r  ✓ Bekleme tamamlandı"
echo ""
echo ""

# Kontrol
echo "=== KONTROL ==="
echo ""
echo "1. Agent çalışıyor mu:"
if ps -p $AGENT_PID > /dev/null 2>&1; then
    echo "   ✓ Agent çalışıyor (PID: $AGENT_PID)"
else
    echo "   ✗ Agent çalışmıyor!"
    echo "   Log kontrol edin: $AGENT_LOG"
fi
echo ""

echo "2. PX4 topic'leri:"
source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$WS_DIR/install/setup.bash" 2>/dev/null || true
PX4_TOPICS=$(timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | wc -l)
if [ "$PX4_TOPICS" -gt 0 ]; then
    echo "   ✓ PX4 topic'leri bulundu ($PX4_TOPICS adet)"
    
    # Publisher kontrolü
    echo ""
    echo "3. sensor_combined publisher:"
    PUB_COUNT=$(timeout 2 ros2 topic info /fmu/out/sensor_combined 2>&1 | grep "Publisher count" | awk '{print $3}' || echo "0")
    if [ "$PUB_COUNT" != "0" ] && [ "$PUB_COUNT" != "" ]; then
        echo "   ✓ Publisher var (count: $PUB_COUNT)"
        echo ""
        echo "4. Veri kontrolü:"
        timeout 3 ros2 topic hz /fmu/out/sensor_combined 2>&1 | head -3 || echo "   ⚠️  Veri henüz gelmiyor (biraz bekleyin)"
    else
        echo "   ✗ Publisher YOK! (Agent topic'leri yayınlamıyor)"
        echo "   Çözüm: PX4'ü reboot et veya agent'ı tekrar başlat"
    fi
else
    echo "   ⚠️  PX4 topic'leri henüz gelmedi"
fi
echo ""

echo "5. IMU verisi:"
IMU_HZ=$(timeout 3 ros2 topic hz /imu/data 2>&1 | grep "average rate" | awk '{print $3}' || echo "0")
if [ "$IMU_HZ" != "0" ] && [ ! -z "$IMU_HZ" ]; then
    echo "   ✓ IMU verisi geliyor: $IMU_HZ Hz"
else
    echo "   ⚠️  IMU verisi henüz gelmiyor (PX4 topic'leri gelince gelecek)"
fi
echo ""

echo "=========================================="
echo "Agent yeniden başlatma tamamlandı!"
echo "=========================================="

