#!/bin/bash
# TTL LED Sorunu Düzeltme Scripti
# Mavi LED yanıp sönüyorsa → Handshake tamamlanmamış

echo "=========================================="
echo "TTL LED SORUNU DÜZELTME"
echo "=========================================="
echo ""
echo "Sorun: Mavi LED yanıp sönüyor"
echo "Normal: Mavi yanıyor → Mavi sönüyor, 2 kırmızı yanıyor"
echo ""

# 1. Agent'ı durdur
echo "[1/4] Agent durduruluyor..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2
echo "✓ Agent durduruldu"
echo ""

# 2. Port'u temizle
echo "[2/4] Port temizleniyor..."
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
REAL_PORT=$(readlink -f /dev/px4_telem2 2>/dev/null || echo "/dev/ttyUSB1")
sudo fuser -k "$REAL_PORT" 2>/dev/null || true
sleep 2
echo "✓ Port temizlendi"
echo ""

# 3. PX4 tarafını yeniden başlat (QGC'de)
echo "[3/4] PX4 tarafını yeniden başlatın:"
echo ""
echo "QGC → MAVLink Console → nsh:"
echo "  uxrce_dds_client stop"
echo "  sleep 2"
echo "  uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600"
echo "  uxrce_dds_client status"
echo ""
read -p "PX4 tarafını yeniden başlattınız mı? (Enter'a basın devam etmek için)..."

# 4. Agent'ı yeniden başlat
echo "[4/4] Agent yeniden başlatılıyor..."
cd ~/px4_lidar_slam_ws

LOG_DIR="$HOME/px4_lidar_slam_ws/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent.log"

# Agent'ı başlat
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "✓ Agent başlatıldı (PID: $AGENT_PID)"
echo "  Log: $AGENT_LOG"
echo ""

# Handshake için bekle
echo "Handshake için 20 saniye bekleniyor..."
for i in {20..1}; do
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

echo "2. QGC'de kontrol edin:"
echo "   uxrce_dds_client status"
echo "   → 'Running, connected' görünmeli"
echo ""

echo "3. TTL LED durumu:"
echo "   Normal: Mavi sönmeli, 2 kırmızı yanmalı"
echo "   Sorun: Mavi yanıp sönüyorsa → PX4 tarafını yeniden başlatın"
echo ""

echo "4. ROS2 topic'leri:"
source /opt/ros/humble/setup.bash 2>/dev/null || true
source ~/px4_lidar_slam_ws/install/setup.bash 2>/dev/null || true
PX4_TOPICS=$(timeout 2 ros2 topic list 2>&1 | grep -E "fmu/out" | wc -l)
if [ "$PX4_TOPICS" -gt 0 ]; then
    echo "   ✓ PX4 topic'leri geliyor ($PX4_TOPICS adet)"
else
    echo "   ⚠️  PX4 topic'leri henüz gelmedi (biraz bekleyin)"
fi
echo ""

echo "=========================================="
echo "Düzeltme tamamlandı!"
echo "=========================================="

