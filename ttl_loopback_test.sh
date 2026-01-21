#!/bin/bash
# TTL Loopback Test - RX/TX bağlantısını kontrol eder

echo "=========================================="
echo "TTL Loopback Test (RX/TX Kontrolü)"
echo "=========================================="
echo ""

# Port bul
PORT=""
if [ -e "/dev/px4_telem2" ]; then
    PORT=$(readlink -f /dev/px4_telem2)
elif [ -e "/dev/ttyUSB2" ]; then
    PORT="/dev/ttyUSB2"
elif [ -e "/dev/ttyUSB0" ]; then
    PORT="/dev/ttyUSB0"
else
    echo "✗ HATA: TTL port bulunamadı!"
    echo ""
    echo "Lütfen TTL adaptörünü PC'ye bağlayın ve tekrar deneyin"
    exit 1
fi

BAUD=921600

echo "Port: $PORT"
echo "Baudrate: $BAUD"
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "HAZIRLIK:"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo "1. TTL adaptörünü PC'ye bağlayın (PX4'e bağlı OLMAMALI!)"
echo ""
echo "2. TTL adaptörünün TX pinini RX pinine bağlayın:"
echo "   - TX → RX (jumper kablosu veya kısa tel ile)"
echo "   - GND → GND (referans için)"
echo ""
echo "3. Adaptörün LED'lerini gözlemleyin"
echo ""
read -p "Hazır mısınız? (Enter: devam, Ctrl+C: iptal): "
echo ""

# Port'u kontrol et
if [ ! -e "$PORT" ]; then
    echo "✗ HATA: Port bulunamadı: $PORT"
    exit 1
fi

# Port'u ayarla
echo "[1/3] Port ayarlanıyor..."
stty -F "$PORT" $BAUD cs8 -cstopb -parenb raw 2>/dev/null || {
    echo "✗ HATA: Port açılamadı: $PORT"
    echo ""
    echo "Kontrol edin:"
    echo "  1. Port doğru mu? ($PORT)"
    echo "  2. Port başka bir process tarafından kullanılıyor mu?"
    echo "  3. Port izinleri doğru mu? (sudo chmod 666 $PORT)"
    exit 1
}
echo "✓ Port açıldı"
echo ""

# Test verisi gönder
echo "[2/3] Test verisi gönderiliyor..."
TEST_DATA="TTL_TEST_$(date +%s)"
echo "$TEST_DATA" > "$PORT"
sleep 0.2
echo "✓ Veri gönderildi: $TEST_DATA"
echo ""

# Geri al
echo "[3/3] Veri geri alınıyor (3 saniye)..."
RECEIVED=$(timeout 3 cat < "$PORT" | head -1 | tr -d '\r\n')
echo ""

# Sonuç
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "SONUÇ:"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
if [ -n "$RECEIVED" ] && echo "$RECEIVED" | grep -q "TTL_TEST"; then
    echo "✅✅✅ BAŞARILI! ✅✅✅"
    echo ""
    echo "TX/RX bağlantısı DOĞRU!"
    echo "Gönderilen: $TEST_DATA"
    echo "Alınan: $RECEIVED"
    echo ""
    echo "TTL adaptörü çalışıyor ve bağlantı doğru."
else
    echo "❌❌❌ BAŞARISIZ! ❌❌❌"
    echo ""
    echo "TX/RX bağlantısı YANLIŞ veya adaptör bozuk!"
    echo ""
    echo "Kontrol edin:"
    echo "  1. TX pinini RX pinine bağladınız mı?"
    echo "  2. GND bağlantısı var mı?"
    echo "  3. Adaptör LED'leri yanıyor mu?"
    echo "  4. Adaptör farklı bir USB portunda deneyin"
    echo "  5. Farklı bir adaptör deneyin"
    echo ""
    if [ -n "$RECEIVED" ]; then
        echo "Alınan veri: '$RECEIVED' (beklenen ile eşleşmiyor)"
    else
        echo "Hiç veri alınamadı!"
    fi
fi

echo ""
echo "=========================================="
echo "Tamamlandı"
echo "=========================================="
