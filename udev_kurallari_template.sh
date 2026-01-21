#!/bin/bash
# UDEV Kuralları Oluşturma Scripti
# Bu scripti çalıştırmadan önce cihazları bağlayın ve lsusb komutu ile idVendor ve idProduct değerlerini alın

echo "=========================================="
echo "UDEV Kuralları Oluşturma"
echo "=========================================="
echo ""
echo "ÖNEMLİ: Bu scripti çalıştırmadan önce:"
echo "1. YDLIDAR G2'yi USB'ye bağlayın"
echo "2. Pixhawk TELEM2 USB-Seri adaptörünü bağlayın"
echo "3. lsusb komutunu çalıştırıp cihazların ID'lerini not edin"
echo ""
read -p "Devam etmek için Enter'a basın..."

# YDLIDAR için USB bilgilerini al
echo ""
echo "YDLIDAR G2 için USB bilgileri:"
lsusb | grep -i "ydlidar\|cp210\|ch340\|ftdi" || echo "YDLIDAR cihazı bulunamadı. lsusb çıktısını kontrol edin."
echo ""
read -p "YDLIDAR idVendor (örnek: 10c4): " YDLIDAR_VENDOR
read -p "YDLIDAR idProduct (örnek: ea60): " YDLIDAR_PRODUCT

# Boş değer kontrolü
if [ -z "$YDLIDAR_VENDOR" ] || [ -z "$YDLIDAR_PRODUCT" ]; then
    echo "HATA: YDLIDAR ID'leri boş olamaz!"
    exit 1
fi

# Pixhawk TELEM2 için USB bilgilerini al
echo ""
echo "Pixhawk TELEM2 USB-Seri adaptör için USB bilgileri:"
lsusb | grep -i "cp210\|ch340\|ftdi" || echo "USB-Seri adaptör bulunamadı. lsusb çıktısını kontrol edin."
echo ""
read -p "Pixhawk TELEM2 idVendor (örnek: 10c4): " PX4_VENDOR
read -p "Pixhawk TELEM2 idProduct (örnek: ea60): " PX4_PRODUCT

# Boş değer kontrolü
if [ -z "$PX4_VENDOR" ] || [ -z "$PX4_PRODUCT" ]; then
    echo "HATA: Pixhawk TELEM2 ID'leri boş olamaz!"
    exit 1
fi

# Serial number ile ayırt etmek için /dev/ttyUSB seçimi
echo ""
echo "Mevcut seri portlar:"
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | awk '{print $NF}'
echo ""
read -p "YDLIDAR G2 hangi portta? (örnek: /dev/ttyUSB0): " YDLIDAR_PORT
read -p "Pixhawk TELEM2 hangi portta? (örnek: /dev/ttyUSB1): " PX4_PORT

# Serial number'ları al
YDLIDAR_SERIAL=$(sudo udevadm info -q property -n "$YDLIDAR_PORT" 2>/dev/null | grep "ID_SERIAL_SHORT=" | cut -d'=' -f2)
PX4_SERIAL=$(sudo udevadm info -q property -n "$PX4_PORT" 2>/dev/null | grep "ID_SERIAL_SHORT=" | cut -d'=' -f2)

# UDEV kurallarını oluştur
echo ""
echo "UDEV kuralları oluşturuluyor..."

# YDLIDAR kuralı (serial number ile)
if [ -n "$YDLIDAR_SERIAL" ]; then
    sudo tee /etc/udev/rules.d/99-ydlidar-g2.rules > /dev/null <<EOF
SUBSYSTEM=="tty", ATTRS{idVendor}=="$YDLIDAR_VENDOR", ATTRS{idProduct}=="$YDLIDAR_PRODUCT", ATTRS{serial}=="$YDLIDAR_SERIAL", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"
EOF
else
    # Serial number yoksa sadece vendor/product
    sudo tee /etc/udev/rules.d/99-ydlidar-g2.rules > /dev/null <<EOF
SUBSYSTEM=="tty", ATTRS{idVendor}=="$YDLIDAR_VENDOR", ATTRS{idProduct}=="$YDLIDAR_PRODUCT", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"
EOF
fi

# Pixhawk TELEM2 kuralı (serial number ile)
if [ -n "$PX4_SERIAL" ]; then
    sudo tee /etc/udev/rules.d/99-px4-telem2.rules > /dev/null <<EOF
SUBSYSTEM=="tty", ATTRS{idVendor}=="$PX4_VENDOR", ATTRS{idProduct}=="$PX4_PRODUCT", ATTRS{serial}=="$PX4_SERIAL", SYMLINK+="px4_telem2", MODE="0666", GROUP="dialout"
EOF
else
    # Serial number yoksa sadece vendor/product
    sudo tee /etc/udev/rules.d/99-px4-telem2.rules > /dev/null <<EOF
SUBSYSTEM=="tty", ATTRS{idVendor}=="$PX4_VENDOR", ATTRS{idProduct}=="$PX4_PRODUCT", SYMLINK+="px4_telem2", MODE="0666", GROUP="dialout"
EOF
fi

# UDEV kurallarını yeniden yükle
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "✓ UDEV kuralları oluşturuldu ve yüklendi"
echo ""
echo "Doğrulama için cihazları çıkarıp tekrar takın ve şu komutları çalıştırın:"
echo "  ls -l /dev/ydlidar_g2"
echo "  ls -l /dev/px4_telem2"
echo ""

