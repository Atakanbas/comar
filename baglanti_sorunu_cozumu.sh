#!/bin/bash
# MicroXRCEAgent - PX4 Bağlantı Sorunu Çözüm Scripti

echo "=========================================="
echo "MicroXRCEAgent - PX4 Bağlantı Sorunu Çözümü"
echo "=========================================="
echo ""

# 1. Port kontrolü
echo "[1/6] Port kontrolü..."
if [ ! -e "/dev/px4_telem2" ]; then
    echo "✗ HATA: /dev/px4_telem2 bulunamadı!"
    exit 1
fi
echo "✓ /dev/px4_telem2 bulundu"
echo ""

# 2. Port izinleri
echo "[2/6] Port izinleri kontrol ediliyor..."
PERMS=$(ls -l /dev/px4_telem2 | awk '{print $1}')
if [[ ! "$PERMS" =~ "rw" ]]; then
    echo "⚠️  Port izinleri yetersiz görünüyor"
    echo "   Çözüm: sudo chmod 666 /dev/px4_telem2"
else
    echo "✓ Port izinleri OK"
fi
echo ""

# 3. Port'u kullanan process'ler
echo "[3/6] Port'u kullanan process'ler kontrol ediliyor..."
PORT_USERS=$(sudo lsof /dev/px4_telem2 2>/dev/null)
if [ -n "$PORT_USERS" ]; then
    echo "⚠️  Port kullanılıyor:"
    echo "$PORT_USERS"
    echo ""
    echo "   Çözüm: Bu process'leri durdurun"
    read -p "   Process'leri durdurmak istiyor musunuz? (y/n): " KILL
    if [ "$KILL" == "y" ]; then
        sudo fuser -k /dev/px4_telem2 2>/dev/null
        echo "✓ Port temizlendi"
    fi
else
    echo "✓ Port boş"
fi
echo ""

# 4. MicroXRCEAgent kontrolü
echo "[4/6] MicroXRCEAgent kontrol ediliyor..."
if ! command -v MicroXRCEAgent &> /dev/null; then
    echo "✗ HATA: MicroXRCEAgent bulunamadı!"
    exit 1
fi
echo "✓ MicroXRCEAgent bulundu"

AGENT_RUNNING=$(ps aux | grep -E "MicroXRCEAgent.*px4_telem2" | grep -v grep)
if [ -n "$AGENT_RUNNING" ]; then
    echo "⚠️  MicroXRCEAgent zaten çalışıyor:"
    echo "$AGENT_RUNNING"
    echo ""
    read -p "   Yeniden başlatmak istiyor musunuz? (y/n): " RESTART
    if [ "$RESTART" == "y" ]; then
        sudo pkill -f "MicroXRCEAgent.*px4_telem2"
        sleep 2
        echo "✓ Eski process durduruldu"
    fi
else
    echo "✓ MicroXRCEAgent çalışmıyor"
fi
echo ""

# 5. QGroundControl kontrolü
echo "[5/6] QGroundControl kontrol ediliyor..."
QGC_RUNNING=$(ps aux | grep -i "qgroundcontrol\|qgc" | grep -v grep)
if [ -n "$QGC_RUNNING" ]; then
    echo "⚠️  QGroundControl çalışıyor"
    echo "   NOT: QGC TELEM2'yi kullanmamalı (MAV_1_CONFIG = 0 olmalı)"
    echo "   QGC USB veya başka bir porttan bağlanmalı"
else
    echo "✓ QGroundControl çalışmıyor"
fi
echo ""

# 6. PX4 Parametre Kontrolü (QGC'den manuel kontrol gerekli)
echo "[6/6] PX4 Parametre Kontrolü"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "QGroundControl'de NSH shell'de şu komutları çalıştırın:"
echo ""
echo "   param show UXRCE_DDS_CFG"
echo "   param show SER_TEL2_BAUD"
echo "   param show MAV_1_CONFIG"
echo "   param show UXRCE_DDS_DOM_ID"
echo ""
echo "Beklenen değerler:"
echo "   UXRCE_DDS_CFG = 102"
echo "   SER_TEL2_BAUD = 921600"
echo "   MAV_1_CONFIG = 0"
echo "   UXRCE_DDS_DOM_ID = 0"
echo ""
echo "Eğer yanlışsa:"
echo "   param set UXRCE_DDS_CFG 102"
echo "   param set SER_TEL2_BAUD 921600"
echo "   param set MAV_1_CONFIG 0"
echo "   param set UXRCE_DDS_DOM_ID 0"
echo "   reboot"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""

# 7. MicroXRCEAgent'ı başlat
echo "=========================================="
echo "MicroXRCEAgent Başlatılıyor"
echo "=========================================="
echo ""

# LD_LIBRARY_PATH ayarla
if [ -d "/usr/local/lib" ]; then
    export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
fi

# Port'u temizle
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 1

echo "Komut: sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6"
echo ""
echo "⚠️  NOT: Ctrl+C ile durdurun"
echo ""

# MicroXRCEAgent'ı başlat
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6

echo ""
echo "=========================================="
echo "MicroXRCEAgent durduruldu"
echo "=========================================="

