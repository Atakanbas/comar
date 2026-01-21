#!/bin/bash
# Agent Hemen Başlat - QGC zaten çalışıyorsa direkt başlatır

echo "=========================================="
echo "Agent Hemen Başlat (QGC Hazır)"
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

# Eski agent'ları durdur
echo "[1/2] Eski agent'ları durduruyorum..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sudo fuser -k "$PX4_PORT" 2>/dev/null || true
sudo fuser -k "$REAL_PORT" 2>/dev/null || true
sleep 3
echo "✓ Temizlik tamamlandı"
echo ""

# Port'u kontrol et - başka bir process kullanıyor mu?
echo "[2/2] Port kontrolü ve agent başlatma..."
PORT_IN_USE=$(sudo lsof "$REAL_PORT" 2>/dev/null | grep -v COMMAND | wc -l)
if [ "$PORT_IN_USE" -gt 0 ]; then
    echo "⚠️  Port kullanımda, temizleniyor..."
    sudo fuser -k "$REAL_PORT" 2>/dev/null || true
    sleep 2
fi

# Agent'ı başlat - hem stdout hem stderr'i log'a yaz
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent_$(date +%s).log"

echo "Agent başlatılıyor..."
echo "Log: $AGENT_LOG"
echo ""

# Hem stdout hem stderr'i log'a yaz, ayrıca terminal'e de göster
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "$PX4_PORT" -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "Agent PID: $AGENT_PID"
echo "Başlatılıyor (20 saniye bekleniyor)..."
sleep 20

# Kontrol
if ! ps -p $AGENT_PID > /dev/null 2>&1; then
    echo "✗ HATA: Agent başlatılamadı!"
    echo ""
    echo "Log:"
    cat "$AGENT_LOG" 2>/dev/null || echo "Log bulunamadı"
    exit 1
fi

AGENT_STATE=$(ps -o state= -p $AGENT_PID 2>/dev/null | tr -d ' ')
if [ "$AGENT_STATE" = "T" ]; then
    echo "✗ HATA: Agent durdurulmuş (T state)!"
    echo ""
    echo "Log:"
    cat "$AGENT_LOG" 2>/dev/null || echo "Log bulunamadı"
    exit 1
fi

echo "✓ Agent çalışıyor (PID: $AGENT_PID, State: $AGENT_STATE)"
echo ""

# Log kontrolü
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "Agent Log (son 50 satır)"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
tail -50 "$AGENT_LOG" 2>/dev/null || echo "Log okunamadı"
echo ""

# Bağlantı kontrolü
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "Bağlantı Kontrolü"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""

source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$WS_DIR/install/setup.bash" 2>/dev/null || true

PX4_TOPICS=$(timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | wc -l)
if [ "$PX4_TOPICS" -gt 0 ]; then
    echo "✓✓✓ BAĞLANTI BAŞARILI! ✓✓✓"
    echo "   PX4 topic'leri: $PX4_TOPICS adet"
    echo ""
    echo "   Örnek topic'ler:"
    timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | head -5
else
    echo "⚠️  PX4 topic'leri henüz gelmedi"
    echo ""
    echo "Kontrol edin:"
    echo "1. QGC'de: uxrce_dds_client status → 'connected' olmalı"
    echo "2. Agent log: tail -f $AGENT_LOG"
    echo "3. Port: ls -la $REAL_PORT"
fi

echo ""
echo "=========================================="
echo "Tamamlandı"
echo "=========================================="
echo ""
echo "Agent PID: $AGENT_PID"
echo "Log: $AGENT_LOG"
echo ""
echo "Log'u canlı takip etmek için:"
echo "  tail -f $AGENT_LOG"


