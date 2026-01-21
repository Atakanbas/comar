#!/bin/bash
# Port Eşlemesi Düzeltme Scripti
# PORT_ESLEMESI.md'ye göre doğru eşlemeyi yapar

echo "=========================================="
echo "PORT EŞLEMESİ DÜZELTME"
echo "=========================================="
echo ""

# PORT_ESLEMESI.md'ye göre:
# - YDLIDAR: /dev/ttyUSB1 → /dev/ydlidar_g2
# - PX4: /dev/ttyUSB0 (direkt, symlink değil)

echo "[1/3] Mevcut port durumu:"
echo "  /dev/ydlidar_g2 → $(readlink -f /dev/ydlidar_g2 2>/dev/null || echo 'YOK')"
echo "  /dev/px4_telem2 → $(readlink -f /dev/px4_telem2 2>/dev/null || echo 'YOK')"
echo "  /dev/ttyUSB0 → $(ls -la /dev/ttyUSB0 2>/dev/null | awk '{print $NF}' || echo 'YOK')"
echo "  /dev/ttyUSB1 → $(ls -la /dev/ttyUSB1 2>/dev/null | awk '{print $NF}' || echo 'YOK')"
echo ""

# YDLIDAR için ttyUSB1 bilgilerini al
if [ -e "/dev/ttyUSB1" ]; then
    echo "[2/3] YDLIDAR UDEV kuralı oluşturuluyor (/dev/ttyUSB1 → /dev/ydlidar_g2)..."
    VENDOR=$(sudo udevadm info -q property -n /dev/ttyUSB1 2>/dev/null | grep "ID_VENDOR_ID=" | cut -d'=' -f2)
    PRODUCT=$(sudo udevadm info -q property -n /dev/ttyUSB1 2>/dev/null | grep "ID_MODEL_ID=" | cut -d'=' -f2)
    SERIAL=$(sudo udevadm info -q property -n /dev/ttyUSB1 2>/dev/null | grep "ID_SERIAL_SHORT=" | cut -d'=' -f2)
    
    if [ -n "$VENDOR" ] && [ -n "$PRODUCT" ]; then
        if [ -n "$SERIAL" ]; then
            sudo tee /etc/udev/rules.d/99-ydlidar-g2.rules > /dev/null <<EOF
SUBSYSTEM=="tty", ATTRS{idVendor}=="$VENDOR", ATTRS{idProduct}=="$PRODUCT", ATTRS{serial}=="$SERIAL", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"
EOF
        else
            sudo tee /etc/udev/rules.d/99-ydlidar-g2.rules > /dev/null <<EOF
SUBSYSTEM=="tty", ATTRS{idVendor}=="$VENDOR", ATTRS{idProduct}=="$PRODUCT", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"
EOF
        fi
        echo "✓ YDLIDAR UDEV kuralı oluşturuldu (ttyUSB1 → ydlidar_g2)"
    else
        echo "⚠️  YDLIDAR bilgileri alınamadı (ttyUSB1)"
    fi
else
    echo "⚠️  /dev/ttyUSB1 bulunamadı (YDLIDAR port)"
fi
echo ""

# PX4 için ttyUSB0 - symlink oluşturma (opsiyonel, direkt kullanılabilir)
if [ -e "/dev/ttyUSB0" ]; then
    echo "[3/3] PX4 port kontrolü (/dev/ttyUSB0)..."
    VENDOR=$(sudo udevadm info -q property -n /dev/ttyUSB0 2>/dev/null | grep "ID_VENDOR_ID=" | cut -d'=' -f2)
    PRODUCT=$(sudo udevadm info -q property -n /dev/ttyUSB0 2>/dev/null | grep "ID_MODEL_ID=" | cut -d'=' -f2)
    
    echo "  Vendor: $VENDOR"
    echo "  Product: $PRODUCT"
    echo "  ✓ /dev/ttyUSB0 mevcut (PX4 için direkt kullanılacak)"
    echo "  NOT: PX4 için symlink gerekmez, direkt /dev/ttyUSB0 kullanılıyor"
else
    echo "⚠️  /dev/ttyUSB0 bulunamadı (PX4 port)"
fi
echo ""

# UDEV kurallarını yeniden yükle
echo "UDEV kuralları yeniden yükleniyor..."
sudo udevadm control --reload-rules
sudo udevadm trigger

echo ""
echo "=========================================="
echo "DÜZELTME TAMAMLANDI"
echo "=========================================="
echo ""
echo "Cihazları çıkarıp tekrar takın ve kontrol edin:"
echo "  ls -la /dev/ydlidar_g2"
echo "  readlink -f /dev/ydlidar_g2  # /dev/ttyUSB1 olmalı"
echo ""
echo "PX4 için direkt /dev/ttyUSB0 kullanılacak (symlink gerekmez)"
echo ""


