#!/bin/bash
# PX4-MicroXRCEAgent Bağlantı Kurma Çözüm Scripti
# PC tarafını otomatik başlatır (QGC tarafı manuel)

echo "=========================================="
echo "Bağlantı Kurma Çözümü (PC Tarafı)"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# QGC talimatları
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "ÖNCE QGC'DE ŞUNLARI YAPIN:"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo "1. QGC → MAVLink Console → nsh"
echo ""
echo "2. Durdur (eğer çalışıyorsa):"
echo "   uxrce_dds_client stop"
echo ""
echo "3. Başlat (SERIAL modunda):"
echo "   uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600"
echo ""
echo "4. Kontrol et:"
echo "   uxrce_dds_client status"
echo "   → 'Using transport: serial' görünmeli"
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
read -t 10 -p "QGC'de yukarıdaki adımları tamamladınız mı? (Enter: devam, Ctrl+C: iptal): " || true
echo ""

# 1. PC tarafını durdur
echo "[1/3] PC tarafını durduruyorum..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2
echo "✓ PC tarafı durduruldu"
echo ""

# 2. Port'u temizle
echo "[2/3] Port temizleniyor..."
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

sudo fuser -k "$PX4_PORT" 2>/dev/null || true
sudo fuser -k "$REAL_PORT" 2>/dev/null || true
sleep 2
echo "✓ Port temizlendi: $REAL_PORT"
echo ""

# 3. PC tarafını başlat
echo "[3/3] PC tarafını başlatıyorum..."
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent.log"

echo "Komut: sudo MicroXRCEAgent serial --dev $PX4_PORT -b 921600 -v 6"
echo "Port: $PX4_PORT → $REAL_PORT"
echo ""

sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "$PX4_PORT" -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "Agent PID: $AGENT_PID"
echo "Başlatılıyor (15 saniye bekleniyor - bağlantı kurulması için)..."
sleep 15

# Agent kontrolü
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

# 5. Bağlantı kontrolü
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "Bağlantı kontrolü..."
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""

# ROS2 topic kontrolü
source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$WS_DIR/install/setup.bash" 2>/dev/null || true

PX4_TOPICS=$(timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | wc -l)
if [ "$PX4_TOPICS" -gt 0 ]; then
    echo "✓✓✓ BAĞLANTI BAŞARILI! ✓✓✓"
    echo "   PX4 topic'leri bulundu ($PX4_TOPICS adet)"
    echo ""
    echo "   Örnek topic'ler:"
    timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | head -5
    echo ""
    echo "QGC'de kontrol edin:"
    echo "  uxrce_dds_client status"
    echo "  → 'Running, connected' görünmeli"
else
    echo "⚠️  UYARI: PX4 topic'leri henüz gelmedi"
    echo ""
    echo "Kontrol edin:"
    echo "1. QGC'de: uxrce_dds_client status → 'connected' olmalı"
    echo "2. Agent log: tail -f $AGENT_LOG"
    echo "3. Agent process: ps aux | grep MicroXRCEAgent"
    echo ""
    echo "Agent log (son 20 satır):"
    tail -20 "$AGENT_LOG" 2>/dev/null || echo "Log bulunamadı"
fi

echo ""
echo "=========================================="
echo "Tamamlandı"
echo "=========================================="
echo ""
echo "Agent PID: $AGENT_PID"
echo "Log: $AGENT_LOG"
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "KONTROL:"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo "QGC'de:"
echo "  uxrce_dds_client status"
echo "  → 'Running, connected' görünmeli"
echo ""
echo "PC'de:"
echo "  ros2 topic list | grep fmu"
echo "  → Topic'ler görünmeli"
echo ""
echo "Agent log:"
echo "  tail -f $AGENT_LOG"


