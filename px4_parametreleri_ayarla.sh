#!/bin/bash
# PX4 Parametrelerini Terminalden Ayarlama Scripti
# NOT: Bu script MAVLink üzerinden çalışır, bu yüzden QGC GUI kullanmak daha kolay olabilir

echo "=========================================="
echo "PX4 Parametreleri Ayarlama"
echo "=========================================="
echo ""
echo "⚠️  NOT: Bu script MAVLink gerektirir."
echo "QGC GUI kullanmak daha kolay olabilir:"
echo "  QGC → Parameters → Search → Parametre adı → Değer"
echo ""
echo "Terminalden yapmak için iki seçenek var:"
echo ""
echo "1️⃣  QGC GUI (ÖNERİLEN - En Kolay)"
echo "   QGroundControl'ü açın:"
echo "   - Parameters → Search: 'UXRCE_DDS_CFG' → 102"
echo "   - Parameters → Search: 'SER_TEL2_BAUD' → 921600"
echo "   - Parameters → Search: 'MAV_1_CONFIG' → 0"
echo "   - Parameters → Search: 'UXRCE_DDS_DOM_ID' → 0"
echo "   - Pixhawk'ı reboot edin"
echo ""
echo "2️⃣  Terminal (MAVLink araçları gerekli)"
echo "   MAVProxy veya mavlink-router kurulu olmalı"
echo ""

# MAVLink araçlarını kontrol et
if command -v mavproxy.py &> /dev/null; then
    echo "✓ MAVProxy bulundu"
    USE_MAVPROXY=true
elif command -v mavlink-routerd &> /dev/null; then
    echo "✓ mavlink-router bulundu"
    USE_MAVLINK_ROUTER=true
else
    echo "✗ MAVLink araçları bulunamadı"
    echo ""
    echo "QGC GUI kullanmanızı öneririm. Alternatif olarak:"
    echo "  sudo apt install mavproxy"
    echo "  veya"
    echo "  QGC GUI kullanın (daha kolay)"
    exit 1
fi

echo ""
read -p "Terminalden devam etmek istiyor musunuz? (y/n): " CONTINUE

if [ "$CONTINUE" != "y" ]; then
    echo "QGC GUI kullanın. Script sonlandırılıyor."
    exit 0
fi

# Pixhawk bağlantısını kontrol et
echo ""
echo "Pixhawk bağlantısı kontrol ediliyor..."
echo "NOT: QGC USB veya başka bir porttan bağlı olmalı (TELEM2 değil!)"

if [ "$USE_MAVPROXY" = true ]; then
    echo ""
    echo "MAVProxy ile bağlanılıyor..."
    echo "Pixhawk'ın bağlı olduğu portu girin (örnek: /dev/ttyACM0):"
    read -p "Port: " PX4_PORT
    
    if [ -z "$PX4_PORT" ] || [ ! -e "$PX4_PORT" ]; then
        echo "HATA: Port bulunamadı: $PX4_PORT"
        exit 1
    fi
    
    echo ""
    echo "Parametreler ayarlanıyor..."
    mavproxy.py --master=$PX4_PORT --baudrate=57600 --cmd="param set UXRCE_DDS_CFG 102; param set SER_TEL2_BAUD 921600; param set MAV_1_CONFIG 0; param set UXRCE_DDS_DOM_ID 0; param save; reboot"
    
elif [ "$USE_MAVLINK_ROUTER" = true ]; then
    echo "mavlink-router ile parametre ayarlama daha karmaşık."
    echo "QGC GUI kullanmanızı öneririm."
    exit 1
fi

echo ""
echo "✓ Parametreler ayarlandı"
echo "Pixhawk reboot ediliyor..."
echo ""
echo "⚠️  ÖNEMLİ:"
echo "1. Pixhawk reboot olduktan sonra QGC'den bağlantıyı kontrol edin"
echo "2. MicroXRCEAgent'ı başlatın:"
echo "   sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600"

