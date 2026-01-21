#!/bin/bash
# TTL RX/TX Bağlantı Test Scripti

echo "=========================================="
echo "TTL RX/TX Bağlantı Testi"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# Port bul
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

# 1. Port erişim testi
echo "[1/4] Port Erişim Testi"
echo ""
if [ ! -r "$REAL_PORT" ]; then
    echo "⚠️  Port okunabilir değil!"
    echo "   İzinler ayarlanıyor..."
    sudo chmod 666 "$REAL_PORT" 2>/dev/null || true
    sudo chown root:dialout "$REAL_PORT" 2>/dev/null || true
fi

if [ -r "$REAL_PORT" ]; then
    echo "✓ Port okunabilir"
else
    echo "✗ Port okunamıyor!"
    exit 1
fi
echo ""

# 2. Baudrate ayarlama testi
echo "[2/4] Baudrate Ayar Testi"
echo ""
if stty -F "$REAL_PORT" 921600 >/dev/null 2>&1; then
    CURRENT_BAUD=$(stty -F "$REAL_PORT" -a 2>/dev/null | grep -oP 'speed \K[0-9]+' || echo "unknown")
    echo "✓ Baudrate ayarlandı: $CURRENT_BAUD"
else
    echo "⚠️  Baudrate ayarlanamadı (port kullanımda olabilir)"
fi
echo ""

# 3. Loopback test (TX → RX)
echo "[3/4] Loopback Test (TX → RX)"
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "LOOPBACK TEST İÇİN:"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo "1. TTL adaptörünü bilgisayardan çıkarın"
echo "2. TTL adaptörünün TX ve RX pinlerini kısa devre yapın (birbirine bağlayın)"
echo "3. Adaptörü bilgisayara tekrar takın"
echo ""
read -p "Loopback bağlantısı yapıldı mı? (y/n): " LOOPBACK_DONE

if [ "$LOOPBACK_DONE" = "y" ]; then
    echo ""
    echo "Test verisi gönderiliyor..."
    
    # Test verisi gönder
    TEST_MSG="TTL_TEST_$(date +%s)"
    echo "$TEST_MSG" > "$REAL_PORT" 2>/dev/null &
    SEND_PID=$!
    sleep 0.5
    
    # Veriyi oku
    timeout 1 cat "$REAL_PORT" 2>/dev/null | grep -q "TTL_TEST" && echo "✓ Loopback test BAŞARILI - RX/TX çalışıyor!" || echo "✗ Loopback test BAŞARISIZ - RX/TX sorunu var!"
    
    kill $SEND_PID 2>/dev/null || true
else
    echo "⚠️  Loopback test atlandı"
fi
echo ""

# 4. Port durumu
echo "[4/4] Port Durumu"
echo ""
echo "Port bilgileri:"
ls -la "$REAL_PORT" 2>/dev/null | head -1
echo ""
echo "Port kullanımı:"
fuser "$REAL_PORT" 2>/dev/null | head -3 || echo "  Port kullanılmıyor"
echo ""

# 5. Öneriler
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "RX/TX KONTROLÜ İÇİN:"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo "1. Fiziksel Kontrol:"
echo "   - TTL adaptörünün LED'leri yanıyor mu?"
echo "   - TX LED'i veri gönderirken yanıp sönüyor mu?"
echo "   - RX LED'i veri alırken yanıp sönüyor mu?"
echo ""
echo "2. Multimetre Testi:"
echo "   - TX ve RX pinleri arasında süreklilik testi"
echo "   - GND bağlantısı kontrolü"
echo ""
echo "3. Pinout Kontrolü:"
echo "   - PX4 TELEM2: TX → TTL RX (adaptör tarafında)"
echo "   - PX4 TELEM2: RX → TTL TX (adaptör tarafında)"
echo "   - PX4 TELEM2: GND → TTL GND"
echo ""
echo "4. Manuel Test:"
echo "   - minicom veya screen ile port'a bağlan"
echo "   - QGC'de veri gönder, PC'de görünüyor mu?"
echo ""

echo "=========================================="
echo "Tamamlandı"
echo "=========================================="


