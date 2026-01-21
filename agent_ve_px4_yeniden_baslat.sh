#!/bin/bash
# Agent ve PX4'ü yeniden başlatma scripti (tam çözüm)

echo "=========================================="
echo "AGENT VE PX4 YENİDEN BAŞLATMA"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# 1. Agent'ı temizle
echo "[1/5] Agent temizleniyor..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
REAL_PORT=$(readlink -f /dev/px4_telem2 2>/dev/null || echo "")
if [ -n "$REAL_PORT" ] && [ "$REAL_PORT" != "/dev/px4_telem2" ]; then
    sudo fuser -k "$REAL_PORT" 2>/dev/null || true
fi
sleep 3
REMAINING=$(ps aux | grep "MicroXRCEAgent" | grep -v grep | wc -l)
if [ "$REMAINING" -gt 0 ]; then
    echo "   ⚠️  Hala $REMAINING Agent process kaldı, tekrar temizleniyor..."
    sudo killall -9 MicroXRCEAgent 2>/dev/null || true
    sleep 2
fi
echo "✓ Agent temizlendi"
echo ""

# 2. PX4 reboot uyarısı
echo "[2/5] PX4 REBOOT GEREKLİ!"
echo ""
echo "⚠️  ŞİMDİ QGC'DE PX4'Ü REBOOT ET:"
echo "   QGC → MAVLink Console → nsh:"
echo "     reboot"
echo ""
echo "   30-60 saniye bekle (reboot tamamlanana kadar)"
echo ""
read -p "PX4'ü reboot ettiniz mi? (Enter'a basın devam etmek için)..."

# 3. PX4 durum kontrolü
echo ""
echo "[3/5] PX4 durumunu kontrol edin:"
echo "   QGC → MAVLink Console → nsh:"
echo "     uxrce_dds_client status"
echo ""
echo "   Beklenen:"
echo "     Status: connected"
echo "     Publications: 13 (outgoing)"
echo "     TX: >0 B/s"
echo ""
read -p "PX4 durumu kontrol edildi mi? (Enter'a basın devam etmek için)..."

# 4. Agent'ı başlat
echo ""
echo "[4/5] Agent başlatılıyor..."
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent.log"

# LD_LIBRARY_PATH'i ayarla
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
[ -d "$WS_DIR/install/px4_msgs/lib" ] && export LD_LIBRARY_PATH="$WS_DIR/install/px4_msgs/lib:$LD_LIBRARY_PATH"
[ -d "$WS_DIR/install/microxrcedds_agent/lib" ] && export LD_LIBRARY_PATH="$WS_DIR/install/microxrcedds_agent/lib:$LD_LIBRARY_PATH"
export LD_LIBRARY_PATH="/opt/ros/humble/lib/x86_64-linux-gnu:/opt/ros/humble/lib:$LD_LIBRARY_PATH"

# Agent'ı başlat
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "✓ Agent başlatıldı (PID: $AGENT_PID)"
echo "  Log: $AGENT_LOG"
echo ""

# 5. Handshake için bekle
echo "[5/5] Handshake için 30 saniye bekleniyor..."
for i in {30..1}; do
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

echo "2. Publisher kontrolü:"
source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$WS_DIR/install/setup.bash" 2>/dev/null || true
PUB_COUNT=$(timeout 2 ros2 topic info /fmu/out/sensor_combined 2>&1 | grep "Publisher count" | awk '{print $3}' || echo "0")
if [ "$PUB_COUNT" != "0" ] && [ "$PUB_COUNT" != "" ]; then
    echo "   ✓ Publisher var (count: $PUB_COUNT)"
    echo ""
    echo "3. Veri kontrolü:"
    timeout 3 ros2 topic hz /fmu/out/sensor_combined 2>&1 | head -3 || echo "   ⚠️  Veri henüz gelmiyor (biraz daha bekleyin)"
    echo ""
    echo "4. IMU verisi:"
    timeout 3 ros2 topic hz /imu/data 2>&1 | head -3 || echo "   ⚠️  IMU verisi henüz gelmiyor (PX4 topic'leri gelince gelecek)"
else
    echo "   ✗ Publisher YOK! (count: $PUB_COUNT)"
    echo ""
    echo "   Çözüm:"
    echo "   1. PX4'ü tekrar reboot et"
    echo "   2. PX4'te uxrce_dds_client status kontrol et (connected olmalı)"
    echo "   3. Agent'ı tekrar başlat"
fi
echo ""

echo "=========================================="
echo "İşlem tamamlandı!"
echo "=========================================="

