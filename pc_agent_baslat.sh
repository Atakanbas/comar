#!/bin/bash
# PC Tarafı Agent Başlatma Scripti (Hızlı)
# QGC tarafı zaten çalışıyorsa sadece PC'yi başlatır

echo "=========================================="
echo "PC Agent Başlatma (Hızlı)"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# Port bul
PX4_PORT=""
if [ -e "/dev/px4_telem2" ]; then
    PX4_PORT="/dev/px4_telem2"
    REAL_PORT=$(readlink -f /dev/px4_telem2)
elif [ -e "/dev/ttyUSB2" ]; then
    PX4_PORT="/dev/ttyUSB2"
    REAL_PORT="/dev/ttyUSB2"
elif [ -e "/dev/ttyUSB0" ]; then
    PX4_PORT="/dev/ttyUSB0"
    REAL_PORT="/dev/ttyUSB0"
else
    echo "✗ HATA: PX4 port bulunamadı!"
    exit 1
fi

echo "Port: $PX4_PORT → $REAL_PORT"
echo ""

# Eski agent'ı durdur
echo "[1/2] Eski agent'ı durduruyorum..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sudo fuser -k "$PX4_PORT" 2>/dev/null || true
sleep 2
echo "✓ Temizlik tamamlandı"
echo ""

# Agent'ı başlat
echo "[2/2] Agent'ı başlatıyorum..."
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent.log"

sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "$PX4_PORT" -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "Agent PID: $AGENT_PID"
echo "Başlatılıyor (15 saniye bekleniyor)..."
sleep 15

# Kontrol
if ! ps -p $AGENT_PID > /dev/null 2>&1; then
    echo "✗ HATA: Agent başlatılamadı!"
    cat "$AGENT_LOG" 2>/dev/null || echo "Log bulunamadı"
    exit 1
fi

AGENT_STATE=$(ps -o state= -p $AGENT_PID 2>/dev/null | tr -d ' ')
if [ "$AGENT_STATE" = "T" ]; then
    echo "⚠️  UYARI: Agent durdurulmuş (T state)!"
    cat "$AGENT_LOG" 2>/dev/null || echo "Log bulunamadı"
    exit 1
fi

echo "✓ Agent çalışıyor (PID: $AGENT_PID, State: $AGENT_STATE)"
echo ""

# Bağlantı kontrolü
source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$WS_DIR/install/setup.bash" 2>/dev/null || true

PX4_TOPICS=$(timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | wc -l)
if [ "$PX4_TOPICS" -gt 0 ]; then
    echo "✓✓✓ BAĞLANTI BAŞARILI! ✓✓✓"
    echo "   PX4 topic'leri: $PX4_TOPICS adet"
else
    echo "⚠️  PX4 topic'leri henüz gelmedi (15-20 saniye daha bekleyin)"
    echo "   Log: tail -f $AGENT_LOG"
fi

echo ""
echo "Log: $AGENT_LOG"
echo "PID: $AGENT_PID"


