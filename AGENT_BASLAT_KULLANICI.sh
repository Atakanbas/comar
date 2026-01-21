#!/bin/bash
# Agent Başlatma - Kullanıcı için (sudo şifresi ister)

echo "=========================================="
echo "Agent Başlatma"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# Port kontrolü
if [ ! -e "/dev/px4_telem2" ]; then
    echo "✗ HATA: /dev/px4_telem2 bulunamadı!"
    exit 1
fi

REAL_PORT=$(readlink -f /dev/px4_telem2)
echo "Port: /dev/px4_telem2 → $REAL_PORT"
echo ""

# Eski agent'ları durdur
echo "Eski agent'ları durduruyorum..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sleep 2
echo "✓ Temizlik tamamlandı"
echo ""

# Agent'ı başlat
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent_$(date +%s).log"

echo "Agent başlatılıyor..."
echo "Log: $AGENT_LOG"
echo ""
echo "NOT: Sudo şifresi istenecek!"
echo ""

sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "Agent PID: $AGENT_PID"
echo "Başlatılıyor (5 saniye bekleniyor)..."
sleep 5

# Kontrol
if ps -p $AGENT_PID > /dev/null 2>&1; then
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
    echo "Log (ilk 10 satır):"
    head -10 "$AGENT_LOG" 2>/dev/null || echo "Log okunamadı"
    echo ""
    echo "Log'u canlı takip etmek için:"
    echo "  tail -f $AGENT_LOG"
else
    echo "✗ HATA: Agent başlatılamadı!"
    echo ""
    echo "Log:"
    cat "$AGENT_LOG" 2>/dev/null || echo "Log bulunamadı"
    exit 1
fi

echo ""
echo "=========================================="
echo "Tamamlandı"
echo "=========================================="
echo ""
echo "20 saniye sonra bağlantıyı kontrol edin:"
echo "  bash baglanti_son_kontrol.sh"
echo ""
echo "QGC'de kontrol:"
echo "  uxrce_dds_client status"


