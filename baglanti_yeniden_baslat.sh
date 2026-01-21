#!/bin/bash
# MicroXRCEAgent - PX4 Bağlantı Yeniden Başlatma Scripti
# Parametreler doğru ama bağlantı kurulmuyorsa bu scripti kullanın

echo "=========================================="
echo "MicroXRCEAgent - PX4 Bağlantı Yeniden Başlatma"
echo "=========================================="
echo ""

# 1. MicroXRCEAgent'ı durdur
echo "[1/5] MicroXRCEAgent durduruluyor..."
sudo pkill -f "MicroXRCEAgent.*px4_telem2"
sleep 2

# Port'u temizle
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 1

echo "✓ MicroXRCEAgent durduruldu"
echo ""

# 2. QGC'de uxrce_dds_client durdurma talimatı
echo "[2/5] QGC'de uxrce_dds_client durdurulması gerekiyor"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "QGroundControl → MAVLink Console → nsh"
echo ""
echo "Şu komutu çalıştırın:"
echo "   uxrce_dds_client stop"
echo ""
read -p "QGC'de uxrce_dds_client durduruldu mu? (y/n): " QGC_STOPPED
if [ "$QGC_STOPPED" != "y" ]; then
    echo "⚠️  Lütfen QGC'de uxrce_dds_client stop komutunu çalıştırın"
    echo "   Sonra scripti tekrar çalıştırın"
    exit 1
fi
echo ""

# 3. MicroXRCEAgent'ı başlat
echo "[3/5] MicroXRCEAgent başlatılıyor..."
echo ""

# LD_LIBRARY_PATH ayarla
if [ -d "/usr/local/lib" ]; then
    export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
fi

# Port'u tekrar temizle
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 1

# MicroXRCEAgent'ı arka planda başlat
LOG_DIR="$HOME/px4_lidar_slam_ws/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent_restart.log"

echo "   Komut: sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6"
echo "   Log: $AGENT_LOG"
echo ""

sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

# Agent'ın başlamasını bekle
echo "   Agent başlatılıyor (3 saniye bekleniyor)..."
sleep 3

# Agent çalışıyor mu kontrol et
if ! ps -p $AGENT_PID > /dev/null 2>&1; then
    echo "✗ HATA: MicroXRCEAgent başlatılamadı!"
    echo "   Log: $AGENT_LOG"
    if [ -f "$AGENT_LOG" ]; then
        echo ""
        echo "   Son 20 satır:"
        tail -20 "$AGENT_LOG"
    fi
    exit 1
fi

echo "✓ MicroXRCEAgent başlatıldı (PID: $AGENT_PID)"
echo ""

# 4. QGC'de uxrce_dds_client başlatma talimatı
echo "[4/5] QGC'de uxrce_dds_client başlatılması gerekiyor"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "QGroundControl → MAVLink Console → nsh"
echo ""
echo "Şu komutu çalıştırın:"
echo "   uxrce_dds_client start"
echo ""
read -p "QGC'de uxrce_dds_client başlatıldı mı? (y/n): " QGC_STARTED
if [ "$QGC_STARTED" != "y" ]; then
    echo "⚠️  Lütfen QGC'de uxrce_dds_client start komutunu çalıştırın"
    echo "   Sonra bağlantıyı kontrol edin"
    exit 1
fi
echo ""

# 5. Bağlantı kontrolü
echo "[5/5] Bağlantı kontrol ediliyor..."
echo "   Bekleniyor (10 saniye)..."
sleep 10

# ROS2 ortamı
source /opt/ros/humble/setup.bash 2>/dev/null

FMU_TOPICS=$(ros2 topic list 2>/dev/null | grep -E "fmu" | head -5)

if [ -n "$FMU_TOPICS" ]; then
    echo ""
    echo "✅✅✅ BAĞLANTI KURULDU! ✅✅✅"
    echo ""
    echo "   Bulunan topic'ler:"
    echo "$FMU_TOPICS" | sed 's/^/   - /'
    echo ""
    echo "   QGC'de kontrol edin:"
    echo "   uxrce_dds_client status"
    echo "   (connected olmalı!)"
else
    echo ""
    echo "❌ Hala bağlantı yok"
    echo ""
    echo "   QGC'de kontrol edin:"
    echo "   uxrce_dds_client status"
    echo ""
    echo "   Eğer hala 'disconnected' ise:"
    echo "   1. Pixhawk'ı reboot edin"
    echo "   2. MicroXRCEAgent'ı yeniden başlatın"
    echo "   3. uxrce_dds_client start komutunu tekrar çalıştırın"
fi
echo ""

echo "=========================================="
echo "İşlem tamamlandı"
echo "=========================================="
echo ""
echo "MicroXRCEAgent PID: $AGENT_PID"
echo "Durdurmak için: sudo pkill -f MicroXRCEAgent"

