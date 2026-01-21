#!/bin/bash
# YDLIDAR Hızlı Port/Baudrate Test
# En olası kombinasyonları test eder

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

echo "=========================================="
echo "YDLIDAR Hızlı Port/Baudrate Test"
echo "=========================================="
echo ""

# Port'ları listele
echo "Mevcut port'lar:"
for port in /dev/ttyUSB* /dev/ttyACM*; do
    if [ -e "$port" ]; then
        echo "  $port"
    fi
done
echo ""

# Test programı
TEST_PROG="$WS_DIR/src/YDLidar-SDK/test_g2_simple"
if [ ! -f "$TEST_PROG" ]; then
    echo "✗ Test programı bulunamadı!"
    exit 1
fi

# En olası kombinasyonlar (G2 için)
TEST_COMBOS=(
    # Port, Baudrate, LidarType
    "/dev/ydlidar_g2 230400 4"
    "/dev/ydlidar_g2 115200 4"
    "/dev/ydlidar_g2 256000 4"
    "/dev/ydlidar_g2 512000 4"
    "/dev/ttyUSB1 230400 4"
    "/dev/ttyUSB1 115200 4"
    "/dev/ttyUSB1 256000 4"
    "/dev/ttyUSB1 512000 4"
    "/dev/ttyUSB0 230400 4"
    "/dev/ttyUSB0 115200 4"
    "/dev/ydlidar_g2 230400 1"
    "/dev/ydlidar_g2 115200 1"
)

echo "Test edilecek kombinasyonlar: ${#TEST_COMBOS[@]}"
echo ""
read -p "Başlat? (y/n): " START
if [ "$START" != "y" ]; then
    exit 0
fi
echo ""

for combo in "${TEST_COMBOS[@]}"; do
    read -r port baudrate lidar_type <<< "$combo"
    
    if [ ! -e "$port" ]; then
        echo "⚠️  Port yok: $port (atlanıyor)"
        continue
    fi
    
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo "Test: $port @ $baudrate baud, Type=$lidar_type"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    
    # Port temizle
    fuser -k "$port" 2>/dev/null || true
    sleep 0.5
    
    # Port baudrate'ini ayarla
    stty -F "$port" $baudrate 2>/dev/null || true
    
    # Test çalıştır (timeout 8 saniye)
    timeout 8s "$TEST_PROG" "$port" "$baudrate" "$lidar_type" 2>&1 | tee /tmp/ydlidar_test.txt | grep -E "(OK|ERROR|Scan|Failed|health|baseplate)" || true
    
    # Sonuç kontrolü
    if grep -q "Scan modu başlatıldı\|Scan #" /tmp/ydlidar_test.txt; then
        echo ""
        echo "🎯🎯🎯 BAŞARILI! 🎯🎯🎯"
        echo "   Port: $port"
        echo "   Baudrate: $baudrate"
        echo "   Lidar Type: $lidar_type"
        echo ""
        echo "✅ Bu kombinasyonu kullanın!"
        echo ""
        read -p "Tüm testleri durdur? (y/n): " STOP
        if [ "$STOP" == "y" ]; then
            exit 0
        fi
    elif grep -q "Failed to start scan mode" /tmp/ydlidar_test.txt; then
        echo "❌ Scan modu başlatılamadı"
    elif grep -q "health code -1\|baseplate device information" /tmp/ydlidar_test.txt; then
        echo "❌ Health code hatası (iletişim sorunu)"
    else
        echo "⚠️  Belirsiz sonuç"
    fi
    
    echo ""
    sleep 1
done

echo "=========================================="
echo "Test tamamlandı"
echo "=========================================="

