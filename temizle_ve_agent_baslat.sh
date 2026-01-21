#!/bin/bash
# Agent Process'lerini Temizle ve Yeniden Başlat

echo "=========================================="
echo "AGENT TEMİZLEME VE YENİDEN BAŞLATMA"
echo "=========================================="
echo ""

cd ~/px4_lidar_slam_ws

# 1. Tüm agent process'lerini durdur
echo "[1/4] Agent process'leri durduruluyor..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sleep 2
echo "✓ Agent process'leri durduruldu"
echo ""

# 2. Port'u temizle
echo "[2/4] Port temizleniyor..."
REAL_PORT=$(readlink -f /dev/px4_telem2 2>/dev/null || echo "/dev/ttyUSB1")
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sudo fuser -k "$REAL_PORT" 2>/dev/null || true
sleep 2
echo "✓ Port temizlendi"
echo ""

# 3. Agent'ı başlat
echo "[3/4] Agent başlatılıyor..."
LOG_DIR="$HOME/px4_lidar_slam_ws/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent.log"

# LD_LIBRARY_PATH ayarla
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
export LD_LIBRARY_PATH="$HOME/px4_lidar_slam_ws/install/px4_msgs/lib:$LD_LIBRARY_PATH"
export LD_LIBRARY_PATH="$HOME/px4_lidar_slam_ws/install/microxrcedds_agent/lib:$LD_LIBRARY_PATH"
export LD_LIBRARY_PATH="/opt/ros/humble/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export LD_LIBRARY_PATH="/opt/ros/humble/lib:$LD_LIBRARY_PATH"

# Agent'ı başlat
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "✓ Agent başlatıldı (PID: $AGENT_PID)"
echo "  Log: $AGENT_LOG"
echo ""

# 4. Handshake için bekle
echo "[4/4] Handshake için bekleniyor (30 saniye)..."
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

# Agent çalışıyor mu?
if ps -p $AGENT_PID > /dev/null 2>&1; then
    echo "✓ Agent çalışıyor (PID: $AGENT_PID)"
else
    echo "✗ Agent çalışmıyor!"
    echo "  Log kontrol edin: $AGENT_LOG"
    if [ -f "$AGENT_LOG" ]; then
        echo ""
        echo "  Son 20 satır:"
        tail -20 "$AGENT_LOG"
    fi
fi
echo ""

# ROS2 topic'leri kontrol
echo "ROS2 topic'leri kontrol ediliyor..."
source /opt/ros/humble/setup.bash 2>/dev/null || true
source ~/px4_lidar_slam_ws/install/setup.bash 2>/dev/null || true
PX4_TOPICS=$(timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | wc -l)
if [ "$PX4_TOPICS" -gt 0 ]; then
    echo "✓ PX4 topic'leri bulundu ($PX4_TOPICS adet)"
    echo ""
    echo "Topic'ler:"
    timeout 2 ros2 topic list 2>&1 | grep -E "fmu/out" | head -5
else
    echo "⚠️  PX4 topic'leri henüz gelmedi"
    echo ""
    echo "Kontrol edilecekler:"
    echo "  1. PX4 tarafında: uxrce_dds_client status (connected olmalı)"
    echo "  2. QGC → Parameters → UXRCE_DDS_DOM_ID = 0"
    echo "  3. Agent log: $AGENT_LOG"
fi
echo ""

echo "=========================================="
echo "Tamamlandı!"
echo "=========================================="
