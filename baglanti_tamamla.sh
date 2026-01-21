#!/bin/bash
# PX4 tarafı hazır, PC tarafını başlat ve bağlantıyı tamamla

echo "=========================================="
echo "Bağlantı Tamamlama (PX4 Hazır)"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# PX4 durumu kontrolü
echo "[1/4] PX4 Durumu Kontrolü"
echo ""
echo "QGC'de kontrol edin:"
echo "  uxrce_dds_client status"
echo ""
echo "Beklenen:"
echo "  - Using transport: serial  ✅"
echo "  - Running, ... (connected veya disconnected)"
echo ""
read -t 5 -p "QGC'de kontrol ettiniz mi? (Enter: devam): " || true
echo ""

# Port bul
echo "[2/4] Port Kontrolü"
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
echo "[3/4] Eski Agent'ları Durduruyorum..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sudo fuser -k "$PX4_PORT" 2>/dev/null || true
sudo fuser -k "$REAL_PORT" 2>/dev/null || true
sleep 2
echo "✓ Temizlik tamamlandı"
echo ""

# Agent'ı başlat
echo "[4/4] Agent'ı Başlatıyorum..."
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent_$(date +%s).log"

echo "Komut: sudo MicroXRCEAgent serial --dev $PX4_PORT -b 921600 -v 6"
echo "Port: $PX4_PORT → $REAL_PORT"
echo "Log: $AGENT_LOG"
echo ""

sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "$PX4_PORT" -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "Agent PID: $AGENT_PID"
echo "Başlatılıyor (20 saniye bekleniyor - bağlantı kurulması için)..."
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

# Bağlantı kontrolü
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "Bağlantı Kontrolü"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""

# Agent log kontrolü
LOG_LINES=$(wc -l < "$AGENT_LOG" 2>/dev/null || echo 0)
if [ "$LOG_LINES" -gt 5 ]; then
    echo "Agent log (son 20 satır):"
    tail -20 "$AGENT_LOG" 2>/dev/null || echo "Log okunamadı"
    echo ""
fi

# ROS2 topic kontrolü
source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$WS_DIR/install/setup.bash" 2>/dev/null || true

PX4_TOPICS=$(timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | wc -l)
if [ "$PX4_TOPICS" -gt 0 ]; then
    echo "✓✓✓ BAĞLANTI BAŞARILI! ✓✓✓"
    echo "   PX4 topic'leri: $PX4_TOPICS adet"
    echo ""
    echo "   Örnek topic'ler:"
    timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | head -5
    echo ""
    echo "QGC'de kontrol edin:"
    echo "  uxrce_dds_client status"
    echo "  → 'Running, connected' görünmeli ✅"
else
    echo "⚠️  PX4 topic'leri henüz gelmedi"
    echo ""
    echo "Kontrol edin:"
    echo "1. QGC'de: uxrce_dds_client status → 'connected' olmalı"
    echo "2. Agent log: tail -f $AGENT_LOG"
    echo "3. Agent process: ps aux | grep MicroXRCEAgent"
    echo ""
    echo "Agent log (son 30 satır):"
    tail -30 "$AGENT_LOG" 2>/dev/null || echo "Log bulunamadı"
fi

echo ""
echo "=========================================="
echo "Tamamlandı"
echo "=========================================="
echo ""
echo "Agent PID: $AGENT_PID"
echo "Log: $AGENT_LOG"
echo ""
echo "QGC'de kontrol:"
echo "  uxrce_dds_client status"
echo ""
echo "PC'de kontrol:"
echo "  ros2 topic list | grep fmu"


