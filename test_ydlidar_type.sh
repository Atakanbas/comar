#!/bin/bash
# YDLIDAR Lidar Type Test
# Baudrate 230400 sabit, sadece lidar_type değişecek

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

echo "=========================================="
echo "YDLIDAR Lidar Type Test"
echo "=========================================="
echo "Baudrate: 230400 (SABİT)"
echo "Port: /dev/ydlidar_g2"
echo "=========================================="
echo ""

# Test programı
TEST_PROG="$WS_DIR/src/YDLidar-SDK/test_g2_simple"
if [ ! -f "$TEST_PROG" ]; then
    echo "✗ Test programı bulunamadı!"
    exit 1
fi

# Test edilecek lidar type'lar
# Enum'dan: TYPE_TRIANGLE=1 (S2, S2 Pro, S4, G4, G6, G2, Tmini - triangular protokol)
#           TYPE_GS=3 (GS serisi)
#           TYPE_SCL=4 (SCL serisi)
# G2 için öncelikli: TYPE_TRIANGLE (1) - çünkü enum'da G2 TYPE_TRIANGLE içinde geçiyor!
LIDAR_TYPES=(1 3 4 0)

PORT="/dev/ydlidar_g2"
BAUDRATE=230400

echo "Test edilecek Lidar Type'lar: ${LIDAR_TYPES[@]}"
echo ""
read -p "Başlat? (y/n): " START
if [ "$START" != "y" ]; then
    exit 0
fi
echo ""

for lidar_type in "${LIDAR_TYPES[@]}"; do
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo "Test: Lidar Type = $lidar_type"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    
    # Port temizle
    fuser -k "$PORT" 2>/dev/null || true
    sleep 0.5
    
    # Port baudrate'ini ayarla
    stty -F "$PORT" $BAUDRATE 2>/dev/null || true
    
    # Test çalıştır (timeout 10 saniye)
    timeout 10s "$TEST_PROG" "$PORT" "$BAUDRATE" "$lidar_type" 2>&1 | tee /tmp/ydlidar_type_test.txt | grep -E "(OK|ERROR|Scan|Failed|health|baseplate|successfully connected)" || true
    
    # Sonuç kontrolü
    if grep -q "Scan modu başlatıldı\|Scan #" /tmp/ydlidar_type_test.txt; then
        echo ""
        echo "🎯🎯🎯 BAŞARILI! 🎯🎯🎯"
        echo "   Lidar Type: $lidar_type"
        echo "   Port: $PORT"
        echo "   Baudrate: $BAUDRATE"
        echo ""
        echo "✅ Bu lidar_type değerini kullanın: $lidar_type"
        echo ""
        
        # Config dosyasını güncelle
        CONFIG_FILE="$WS_DIR/src/enelsis_bringup/config/ydlidar_g2.yaml"
        if [ -f "$CONFIG_FILE" ]; then
            echo "Config dosyası güncelleniyor..."
            sed -i "s/lidar_type:.*/lidar_type: $lidar_type/" "$CONFIG_FILE"
            echo "✓ Config güncellendi: lidar_type: $lidar_type"
        fi
        
        echo ""
        read -p "Tüm testleri durdur? (y/n): " STOP
        if [ "$STOP" == "y" ]; then
            exit 0
        fi
    elif grep -q "Failed to start scan mode" /tmp/ydlidar_type_test.txt; then
        echo "❌ Scan modu başlatılamadı (Type $lidar_type)"
    elif grep -q "health code -1\|baseplate device information" /tmp/ydlidar_type_test.txt; then
        echo "❌ Health code hatası (Type $lidar_type)"
    else
        echo "⚠️  Belirsiz sonuç (Type $lidar_type)"
    fi
    
    echo ""
    sleep 2
done

echo "=========================================="
echo "Test tamamlandı"
echo "=========================================="
echo ""
echo "⚠️  Hiçbir lidar_type çalışmadıysa:"
echo "   1. Hardware kontrolü yapın (güç, kablo)"
echo "   2. Lidar firmware'ini kontrol edin"
echo "   3. Farklı USB portu deneyin"

