#!/bin/bash
# Manuel UDEV Kuralları Oluşturma Scripti
# Bu script mevcut portları gösterir ve hangi portun hangi cihaza ait olduğunu sorar

echo "=========================================="
echo "UDEV Kuralları Oluşturma (Manuel)"
echo "=========================================="
echo ""

# Mevcut portları listele
echo "Mevcut seri portlar:"
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | awk '{print $NF, "(" $5, $6, $7, $8, $9 ")"}'
echo ""

# YDLIDAR portunu sor
read -p "YDLIDAR G2 hangi portta? (örnek: /dev/ttyUSB0) [boş bırakabilirsiniz]: " YDLIDAR_PORT

# Pixhawk TELEM2 portunu sor
read -p "Pixhawk TELEM2 hangi portta? (örnek: /dev/ttyUSB1) [boş bırakabilirsiniz]: " PX4_PORT

# YDLIDAR için UDEV kuralı
if [ -n "$YDLIDAR_PORT" ] && [ -e "$YDLIDAR_PORT" ]; then
    echo ""
    echo "YDLIDAR için bilgiler alınıyor..."
    VENDOR=$(sudo udevadm info -q property -n "$YDLIDAR_PORT" 2>/dev/null | grep "ID_VENDOR_ID=" | cut -d'=' -f2)
    PRODUCT=$(sudo udevadm info -q property -n "$YDLIDAR_PORT" 2>/dev/null | grep "ID_MODEL_ID=" | cut -d'=' -f2)
    SERIAL=$(sudo udevadm info -q property -n "$YDLIDAR_PORT" 2>/dev/null | grep "ID_SERIAL_SHORT=" | cut -d'=' -f2)
    
    echo "  Vendor ID: $VENDOR"
    echo "  Product ID: $PRODUCT"
    echo "  Serial: $SERIAL"
    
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
        echo "✓ YDLIDAR UDEV kuralı oluşturuldu"
    else
        echo "✗ YDLIDAR bilgileri alınamadı"
    fi
fi

# Pixhawk TELEM2 için UDEV kuralı
if [ -n "$PX4_PORT" ] && [ -e "$PX4_PORT" ]; then
    echo ""
    echo "Pixhawk TELEM2 için bilgiler alınıyor..."
    VENDOR=$(sudo udevadm info -q property -n "$PX4_PORT" 2>/dev/null | grep "ID_VENDOR_ID=" | cut -d'=' -f2)
    PRODUCT=$(sudo udevadm info -q property -n "$PX4_PORT" 2>/dev/null | grep "ID_MODEL_ID=" | cut -d'=' -f2)
    SERIAL=$(sudo udevadm info -q property -n "$PX4_PORT" 2>/dev/null | grep "ID_SERIAL_SHORT=" | cut -d'=' -f2)
    
    echo "  Vendor ID: $VENDOR"
    echo "  Product ID: $PRODUCT"
    echo "  Serial: $SERIAL"
    
    if [ -n "$VENDOR" ] && [ -n "$PRODUCT" ]; then
        if [ -n "$SERIAL" ]; then
            sudo tee /etc/udev/rules.d/99-px4-telem2.rules > /dev/null <<EOF
SUBSYSTEM=="tty", ATTRS{idVendor}=="$VENDOR", ATTRS{idProduct}=="$PRODUCT", ATTRS{serial}=="$SERIAL", SYMLINK+="px4_telem2", MODE="0666", GROUP="dialout"
EOF
        else
            sudo tee /etc/udev/rules.d/99-px4-telem2.rules > /dev/null <<EOF
SUBSYSTEM=="tty", ATTRS{idVendor}=="$VENDOR", ATTRS{idProduct}=="$PRODUCT", SYMLINK+="px4_telem2", MODE="0666", GROUP="dialout"
EOF
        fi
        echo "✓ Pixhawk TELEM2 UDEV kuralı oluşturuldu"
    else
        echo "✗ Pixhawk TELEM2 bilgileri alınamadı"
    fi
fi

# UDEV kurallarını yeniden yükle
echo ""
echo "UDEV kuralları yeniden yükleniyor..."
sudo udevadm control --reload-rules
sudo udevadm trigger

echo ""
echo "✓ Tamamlandı!"
echo ""
echo "Cihazları çıkarıp tekrar takın ve kontrol edin:"
echo "  ls -l /dev/ydlidar_g2"
echo "  ls -l /dev/px4_telem2"
echo ""

