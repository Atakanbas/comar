#!/bin/bash
# Bağlantı Sorunu Final Çözüm - Tüm olası sorunları kontrol eder ve çözer

echo "=========================================="
echo "Bağlantı Sorunu Final Çözüm"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# 1. Her iki tarafı da durdur
echo "[1/6] Her iki tarafı durduruyorum..."
echo ""
echo "QGC'de çalıştırın:"
echo "  uxrce_dds_client stop"
echo ""
read -t 5 -p "QGC'de durduruldu mu? (Enter: devam): " || true
echo ""

# PC tarafını durdur
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sleep 2
echo "✓ PC tarafı durduruldu"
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

echo "Port: $PX4_PORT → $REAL_PORT"
sudo fuser -k "$PX4_PORT" 2>/dev/null || true
sudo fuser -k "$REAL_PORT" 2>/dev/null || true
sleep 3
echo "✓ Port temizlendi"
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

# 4. QGC tarafını başlat
echo "[4/6] QGC Tarafını Başlatın"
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
echo "4. Başlat (SERIAL modunda):"
echo "   uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600"
echo ""
echo "5. Kontrol et:"
echo "   uxrce_dds_client status"
echo ""
echo "   Beklenen:"
echo "   - Using transport: serial  ✅"
echo "   - Running, ... (connected veya disconnected)"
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
echo "NOT: Sudo şifresi istenecek!"
echo ""

sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "$PX4_PORT" -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "Agent PID: $AGENT_PID"
echo "Başlatılıyor (25 saniye bekleniyor - bağlantı kurulması için)..."
sleep 25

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
    echo "⚠️  UYARI: Log çok kısa - bağlantı kurulmuyor olabilir!"
    echo ""
    echo "Mevcut log:"
    cat "$AGENT_LOG" 2>/dev/null || echo "Log bulunamadı"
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
    echo ""
    echo "QGC'de kontrol edin:"
    echo "  uxrce_dds_client status"
    echo "  → 'Running, connected' görünmeli ✅"
else
    echo "⚠️  PX4 topic'leri henüz gelmedi"
    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo "SORUN GİDERME:"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo ""
    echo "1. QGC'de kontrol edin:"
    echo "   uxrce_dds_client status"
    echo "   → 'connected' olmalı"
    echo ""
    echo "2. Port'ları kontrol edin:"
    echo "   QGC: dmesg | grep UXRCE-DDS"
    echo "   → 'Starting UXRCE-DDS Client on /dev/ttyS4' görünmeli"
    echo ""
    echo "   PC: readlink -f /dev/px4_telem2"
    echo "   → /dev/ttyUSB0 veya /dev/ttyUSB2 olmalı"
    echo ""
    echo "3. Fiziksel bağlantıyı kontrol edin:"
    echo "   - TTL adaptörü doğru bağlı mı?"
    echo "   - Kablo sağlam mı?"
    echo "   - LED'ler yanıyor mu?"
    echo ""
    echo "4. Agent log'u kontrol edin:"
    echo "   tail -f $AGENT_LOG"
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


