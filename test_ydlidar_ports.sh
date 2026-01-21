#!/bin/bash
# YDLIDAR Port ve Baudrate Test Scripti
# Farklı port ve baudrate kombinasyonlarını test eder

set -e

echo "=========================================="
echo "YDLIDAR Port ve Baudrate Test"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# Mevcut port'ları listele
echo "[1/6] Mevcut port'lar:"
echo ""
for port in /dev/ttyUSB* /dev/ttyACM*; do
    if [ -e "$port" ]; then
        echo "  $port"
    fi
done
echo ""

# Test edilecek port'lar
PORTS=(
    "/dev/ydlidar_g2"
    "/dev/ttyUSB0"
    "/dev/ttyUSB1"
    "/dev/ttyACM0"
)

# Test edilecek baudrate'ler
BAUDRATES=(230400 115200 256000 512000 921600)

# Test edilecek lidar type'lar
LIDAR_TYPES=(1 3 4 0)  # 1=TYPE_TRIANGLE (G2 burada ✅), 3=TYPE_GS, 4=TYPE_SCL, 0=Unknown

echo "[2/6] Test parametreleri:"
echo "  Port'lar: ${PORTS[@]}"
echo "  Baudrate'ler: ${BAUDRATES[@]}"
echo "  Lidar Type'lar: ${LIDAR_TYPES[@]}"
echo ""
echo "⚠️  Bu test uzun sürebilir. Her kombinasyon test edilecek."
echo ""
read -p "Devam etmek istiyor musunuz? (y/n): " CONTINUE
if [ "$CONTINUE" != "y" ]; then
    exit 0
fi
echo ""

# Test programı kontrolü
TEST_PROG="$WS_DIR/src/YDLidar-SDK/test_g2_simple"
if [ ! -f "$TEST_PROG" ]; then
    echo "✗ HATA: Test programı bulunamadı: $TEST_PROG"
    echo "   Önce test programını derleyin."
    exit 1
fi

# Log dosyası
LOG_FILE="$WS_DIR/logs/ydlidar_port_test.log"
mkdir -p "$WS_DIR/logs"
echo "Test başlangıç: $(date)" > "$LOG_FILE"
echo "" >> "$LOG_FILE"

SUCCESS_COUNT=0
FAIL_COUNT=0

echo "[3/6] Test başlatılıyor..."
echo ""

for port in "${PORTS[@]}"; do
    if [ ! -e "$port" ]; then
        echo "⚠️  Port bulunamadı: $port (atlanıyor)"
        continue
    fi
    
    for baudrate in "${BAUDRATES[@]}"; do
        for lidar_type in "${LIDAR_TYPES[@]}"; do
            echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
            echo "Test: Port=$port, Baudrate=$baudrate, Type=$lidar_type"
            echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
            
            # Port'u temizle
            fuser -k "$port" 2>/dev/null || true
            sleep 0.5
            
            # Test çalıştır (timeout ile)
            timeout 10s "$TEST_PROG" "$port" "$baudrate" "$lidar_type" > /tmp/ydlidar_test_output.txt 2>&1 &
            TEST_PID=$!
            
            # 8 saniye bekle
            sleep 8
            
            # Process hala çalışıyorsa öldür
            if ps -p $TEST_PID > /dev/null 2>&1; then
                kill $TEST_PID 2>/dev/null || true
                wait $TEST_PID 2>/dev/null || true
            fi
            
            # Sonuçları kontrol et
            if grep -q "Scan modu başlatıldı\|Scan #" /tmp/ydlidar_test_output.txt; then
                echo "✅ BAŞARILI! Scan modu çalışıyor!"
                echo "   Port: $port"
                echo "   Baudrate: $baudrate"
                echo "   Lidar Type: $lidar_type"
                echo ""
                echo "✅ BAŞARILI: Port=$port, Baudrate=$baudrate, Type=$lidar_type" >> "$LOG_FILE"
                SUCCESS_COUNT=$((SUCCESS_COUNT + 1))
                
                echo ""
                echo "🎯 BULUNDU! Bu kombinasyonu kullanın:"
                echo "   Port: $port"
                echo "   Baudrate: $baudrate"
                echo "   Lidar Type: $lidar_type"
                echo ""
                read -p "Tüm testleri durdurmak istiyor musunuz? (y/n): " STOP
                if [ "$STOP" == "y" ]; then
                    echo ""
                    echo "[4/6] Test özeti:"
                    echo "  Başarılı: $SUCCESS_COUNT"
                    echo "  Başarısız: $FAIL_COUNT"
                    echo ""
                    echo "Log dosyası: $LOG_FILE"
                    exit 0
                fi
            elif grep -q "Failed to start scan mode\|Error, cannot retrieve Lidar health" /tmp/ydlidar_test_output.txt; then
                echo "❌ Başarısız: Scan modu başlatılamadı"
                FAIL_COUNT=$((FAIL_COUNT + 1))
                echo "❌ BAŞARISIZ: Port=$port, Baudrate=$baudrate, Type=$lidar_type" >> "$LOG_FILE"
            else
                echo "⚠️  Belirsiz sonuç (log kontrol edin)"
                echo "⚠️  BELİRSİZ: Port=$port, Baudrate=$baudrate, Type=$lidar_type" >> "$LOG_FILE"
            fi
            
            echo ""
            sleep 1
        done
    done
done

echo ""
echo "=========================================="
echo "[5/6] Test tamamlandı!"
echo "=========================================="
echo ""
echo "Özet:"
echo "  Başarılı: $SUCCESS_COUNT"
echo "  Başarısız: $FAIL_COUNT"
echo ""
echo "Detaylı log: $LOG_FILE"
echo ""

if [ $SUCCESS_COUNT -eq 0 ]; then
    echo "⚠️  Hiçbir kombinasyon çalışmadı!"
    echo ""
    echo "Olası sorunlar:"
    echo "  1. Lidar fiziksel olarak çalışmıyor (güç kontrolü)"
    echo "  2. USB kablosu/adaptör sorunlu"
    echo "  3. Lidar firmware sorunu"
    echo "  4. Port izinleri sorunu"
    echo ""
    echo "Kontrol edin:"
    echo "  - Lidar'a güç gidiyor mu? (LED yanıyor mu?)"
    echo "  - USB kablosu sağlam mı?"
    echo "  - Farklı bir USB portu deneyin"
    echo "  - lsusb ile cihaz görünüyor mu?"
fi

echo ""
echo "=========================================="

