#!/bin/bash
# Bağlantı Sorun Çözme - Tüm olası sorunları kontrol eder ve çözer

echo "=========================================="
echo "Bağlantı Sorun Çözme"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# 1. Tüm agent'ları durdur
echo "[1/6] Tüm agent'ları durduruyorum..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sleep 2
echo "✓ Agent'lar durduruldu"
echo ""

# 2. Port'u temizle
echo "[2/6] Port'u temizliyorum..."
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

# 3. Port izinlerini kontrol et
echo "[3/6] Port izinlerini kontrol ediyorum..."
if [ ! -r "$REAL_PORT" ]; then
    echo "⚠️  Port okunabilir değil, izinler ayarlanıyor..."
    sudo chmod 666 "$REAL_PORT" 2>/dev/null || true
    sudo chown root:dialout "$REAL_PORT" 2>/dev/null || true
fi
echo "✓ Port izinleri: $(ls -la "$REAL_PORT" | awk '{print $1, $3, $4}')"
echo ""

# 4. QGC talimatları
echo "[4/6] QGC Kontrolü"
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "QGC'DE ŞUNLARI YAPIN:"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo "1. QGC → MAVLink Console → nsh"
echo ""
echo "2. Durdur (eğer çalışıyorsa):"
echo "   uxrce_dds_client stop"
echo ""
echo "3. 2 saniye bekle"
echo ""
echo "4. Başlat (SERIAL modunda - PARAMETRELER ÖNEMLİ!):"
echo "   uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600"
echo ""
echo "   ⚠️  DİKKAT: -t serial MUTLAKA olmalı!"
echo "   ⚠️  DİKKAT: -d /dev/ttyS2 MUTLAKA olmalı!"
echo "   ⚠️  DİKKAT: -b 921600 MUTLAKA olmalı!"
echo ""
echo "5. Kontrol et:"
echo "   uxrce_dds_client status"
echo ""
echo "   Beklenen çıktı:"
echo "   - INFO [uxrce_dds_client] init serial /dev/ttyS2 @ 921600 baud"
echo "   - INFO [uxrce_dds_client] Using transport:     serial"
echo "   - INFO [uxrce_dds_client] Running, ... (connected veya disconnected)"
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
read -t 10 -p "QGC'de yukarıdaki adımları tamamladınız mı? (Enter: devam): " || true
echo ""

# 5. 5 saniye bekle (PX4'in hazır olması için)
echo "[5/6] PX4'in hazır olması için bekleniyor (5 saniye)..."
sleep 5
echo "✓ Bekleme tamamlandı"
echo ""

# 6. PC agent'ını başlat
echo "[6/6] PC Agent'ını başlatıyorum..."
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

# Log kontrolü
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "Agent Log Kontrolü"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
LOG_LINES=$(wc -l < "$AGENT_LOG" 2>/dev/null || echo 0)
echo "Log satır sayısı: $LOG_LINES"
echo ""

if [ "$LOG_LINES" -lt 5 ]; then
    echo "⚠️  UYARI: Log çok kısa - agent bağlantı kuramıyor olabilir!"
    echo ""
    echo "Mevcut log:"
    cat "$AGENT_LOG" 2>/dev/null || echo "Log bulunamadı"
    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo "SORUN GİDERME:"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo ""
    echo "1. QGC'de kontrol edin:"
    echo "   uxrce_dds_client status"
    echo "   → 'Using transport: serial' görünmeli"
    echo ""
    echo "2. Agent'ı foreground'da test edin:"
    echo "   bash agent_detayli_test.sh"
    echo ""
    echo "3. Port'u kontrol edin:"
    echo "   ls -la $REAL_PORT"
    echo "   dmesg | tail -20"
else
    echo "Log içeriği (son 30 satır):"
    tail -30 "$AGENT_LOG" 2>/dev/null || echo "Log okunamadı"
fi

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
    echo "3. Agent process: ps aux | grep MicroXRCEAgent"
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


