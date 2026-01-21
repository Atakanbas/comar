#!/bin/bash
# YDLIDAR ve PX4 Sorunlarını Çözme Scripti

echo "=========================================="
echo "YDLIDAR ve PX4 Sorun Giderme"
echo "=========================================="
echo ""

# 1. QGroundControl ve diğer process'leri kapat
echo "[1/5] Port'ları kullanan process'ler kapatılıyor..."
killall -9 QGroundControl 2>/dev/null
fuser -k /dev/ydlidar_g2 2>/dev/null
fuser -k /dev/px4_telem2 2>/dev/null
sleep 2
echo "✓ Process'ler temizlendi"
echo ""

# 2. Port izinlerini kontrol et
echo "[2/5] Port izinleri kontrol ediliyor..."
if [ -e "/dev/ydlidar_g2" ] && [ -e "/dev/px4_telem2" ]; then
    echo "✓ Port'lar mevcut"
    ls -l /dev/ydlidar_g2 /dev/px4_telem2
else
    echo "✗ HATA: Port'lar bulunamadı! UDEV kurallarını kontrol edin."
    exit 1
fi
echo ""

# 3. Port'ları test et
echo "[3/5] Port'lar test ediliyor..."
if stty -F /dev/ydlidar_g2 2>&1 | grep -q "Device or resource busy"; then
    echo "⚠️  YDLIDAR port'u hala meşgul. 5 saniye bekleniyor..."
    sleep 5
    fuser -k /dev/ydlidar_g2 2>/dev/null
fi

if stty -F /dev/px4_telem2 2>&1 | grep -q "Device or resource busy"; then
    echo "⚠️  PX4 port'u hala meşgul. 5 saniye bekleniyor..."
    sleep 5
    fuser -k /dev/px4_telem2 2>/dev/null
fi
echo "✓ Port testleri tamamlandı"
echo ""

# 4. PX4 parametrelerini kontrol et
echo "[4/5] PX4 Parametreleri Kontrolü:"
echo ""
echo "ÖNEMLİ: QGroundControl'de şu parametreleri kontrol edin:"
echo "  1. UXRCE_DDS_CFG = 102 (TELEM2)"
echo "  2. SER_TEL2_BAUD = 921600"
echo "  3. MAV_1_CONFIG = 0 (Disable)"
echo "  4. UXRCE_DDS_DOM_ID = 0"
echo ""
echo "Parametreleri ayarladıktan sonra Pixhawk'ı REBOOT edin!"
echo ""
read -p "PX4 parametrelerini ayarladınız mı? (y/n): " PX4_OK
if [ "$PX4_OK" != "y" ]; then
    echo "⚠️  Lütfen önce PX4 parametrelerini ayarlayın!"
    exit 1
fi
echo ""

# 5. Sistem başlatma önerisi
echo "[5/5] Sistem Başlatma:"
echo ""
echo "Şimdi sistem başlatılabilir:"
echo "  1. Terminal 1: bash baslat_sistem.sh"
echo "  2. Veya manuel:"
echo "     - sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600"
echo "     - ros2 launch enelsis_bringup full_mapping.launch.py"
echo ""
echo "=========================================="
echo "Hazır!"
echo "=========================================="

