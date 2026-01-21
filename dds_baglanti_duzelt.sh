#!/bin/bash
# DDS Bağlantı Düzeltme Scripti
# MicroXRCEAgent'ı temizleyip yeniden başlatır ve PX4 parametrelerini kontrol eder

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

echo "=========================================="
echo "DDS Bağlantı Düzeltme"
echo "=========================================="
echo ""

# 1. Tüm eski process'leri temizle
echo "[1/5] Eski process'ler temizleniyor..."
pkill -9 -f "MicroXRCEAgent" 2>/dev/null || true
sleep 2
echo "✓ Process'ler temizlendi"
echo ""

# 2. Port'u temizle
echo "[2/5] Port temizleniyor..."
PX4_PORT=""
if [ -e "/dev/px4_telem2" ]; then
    PX4_PORT="/dev/px4_telem2"
    REAL_PORT=$(readlink -f /dev/px4_telem2)
    echo "✓ /dev/px4_telem2 bulundu (symlink → $REAL_PORT)"
elif [ -e "/dev/ttyUSB2" ]; then
    PX4_PORT="/dev/ttyUSB2"
    echo "✓ /dev/ttyUSB2 bulundu (direkt)"
elif [ -e "/dev/ttyUSB0" ]; then
    PX4_PORT="/dev/ttyUSB0"
    echo "✓ /dev/ttyUSB0 bulundu (fallback)"
else
    echo "✗ HATA: PX4 port bulunamadı!"
    echo "   /dev/px4_telem2, /dev/ttyUSB2 veya /dev/ttyUSB0 bulunamadı"
    exit 1
fi

sudo fuser -k "$PX4_PORT" 2>/dev/null || true
sleep 2
echo "✓ Port temizlendi: $PX4_PORT"
echo ""

# 3. Port ayarlarını kontrol et
echo "[3/5] Port ayarları kontrol ediliyor..."
if ! stty -F "$PX4_PORT" 921600 >/dev/null 2>&1; then
    echo "✗ HATA: Port ayarları yapılamadı!"
    exit 1
fi
echo "✓ Port ayarları: 921600 baud"
echo ""

# 4. PX4 parametrelerini kontrol et (QGC üzerinden)
echo "[4/5] PX4 Parametre Kontrolü"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "QGroundControl açık mı kontrol edin ve şu parametreleri doğrulayın:"
echo ""
echo "  UXRCE_DDS_CFG = 102 (TELEM2 için DDS aktif)"
echo "  SER_TEL2_BAUD = 921600"
echo "  MAV_1_CONFIG = 0 (MAVLink TELEM2'de kapalı)"
echo "  UXRCE_DDS_DOM_ID = 0"
echo ""
echo "Eğer parametreler yanlışsa:"
echo "  1. QGroundControl'da Parameters sekmesine gidin"
echo "  2. Yukarıdaki parametreleri ayarlayın"
echo "  3. Pixhawk'ı reboot edin"
echo ""
read -p "Parametreler doğru mu? (y/n): " -n 1 -r
echo ""
if [[ ! $REPLY =~ ^[Yy]$ ]]; then
    echo "⚠️  Lütfen parametreleri düzeltin ve Pixhawk'ı reboot edin"
    echo "   Sonra bu script'i tekrar çalıştırın"
    exit 1
fi
echo ""

# 5. MicroXRCEAgent'ı başlat
echo "[5/5] MicroXRCEAgent başlatılıyor..."
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

# ROS2 environment
source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$WS_DIR/install/setup.bash" 2>/dev/null || true

# Library path
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"

# Log dosyası
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent.log"

echo "   Port: $PX4_PORT"
echo "   Baud: 921600"
echo "   Log: $AGENT_LOG"
echo ""

# Agent'ı başlat
# NOT: --discovery flag'i SERIAL transport'ta desteklenmiyor, kaldırıldı
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "$PX4_PORT" -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

echo "   Agent PID: $AGENT_PID"
echo "   Başlatılıyor (15 saniye bekleniyor - PX4 handshake için)..."
sleep 15

# Agent çalışıyor mu?
if ! ps -p $AGENT_PID > /dev/null 2>&1; then
    echo "✗ HATA: Agent başlatılamadı!"
    echo "   Log: $AGENT_LOG"
    if [ -f "$AGENT_LOG" ]; then
        echo ""
        echo "   Son 20 satır:"
        tail -20 "$AGENT_LOG"
    fi
    exit 1
fi

# Agent durumunu kontrol et
AGENT_STATE=$(ps -o state= -p $AGENT_PID 2>/dev/null | tr -d ' ')
if [ "$AGENT_STATE" = "T" ]; then
    echo "⚠️  UYARI: Agent durdurulmuş (T state)!"
    echo "   Bu genellikle port erişim sorunu veya PX4 bağlantı sorunu anlamına gelir"
    echo "   Log: $AGENT_LOG"
    if [ -f "$AGENT_LOG" ]; then
        echo ""
        echo "   Son 20 satır:"
        tail -20 "$AGENT_LOG"
    fi
    exit 1
fi

echo "✓ Agent çalışıyor (PID: $AGENT_PID, State: $AGENT_STATE)"
echo ""

# 6. PX4 topic'lerini kontrol et
echo "[6/6] PX4 Topic Kontrolü (10 saniye bekleniyor)..."
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
sleep 10

source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$WS_DIR/install/setup.bash" 2>/dev/null || true

PX4_TOPICS=$(timeout 3 ros2 topic list 2>&1 | grep -E "fmu|px4" | wc -l)
if [ "$PX4_TOPICS" -gt 0 ]; then
    echo "✓ PX4 topic'leri bulundu ($PX4_TOPICS adet)"
    echo ""
    echo "   Örnek topic'ler:"
    timeout 3 ros2 topic list 2>&1 | grep -E "fmu|px4" | head -5
    echo ""
    echo "✓✓✓ DDS BAĞLANTISI BAŞARILI! ✓✓✓"
else
    echo "✗ HATA: PX4 topic'leri bulunamadı!"
    echo ""
    echo "   Olası nedenler:"
    echo "   1. PX4 parametreleri yanlış (UXRCE_DDS_CFG=102 olmalı)"
    echo "   2. PX4 reboot edilmemiş"
    echo "   3. Port yanlış veya bağlantı sorunu"
    echo "   4. TTL adaptörü çalışmıyor"
    echo ""
    echo "   Log: $AGENT_LOG"
    if [ -f "$AGENT_LOG" ]; then
        echo ""
        echo "   Son 30 satır:"
        tail -30 "$AGENT_LOG"
    fi
    exit 1
fi

echo ""
echo "=========================================="
echo "DDS Bağlantısı Hazır!"
echo "=========================================="


