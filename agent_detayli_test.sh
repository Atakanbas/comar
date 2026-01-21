#!/bin/bash
# Agent Detaylı Test - Foreground'da çalıştırıp tüm log'ları gösterir

echo "=========================================="
echo "Agent Detaylı Test (Foreground)"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# Eski agent'ları durdur
echo "[1/3] Eski agent'ları durduruyorum..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sudo fuser -k /dev/ttyUSB2 2>/dev/null || true
sleep 3
echo "✓ Temizlik tamamlandı"
echo ""

# Port kontrolü
echo "[2/3] Port kontrolü..."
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

# Port erişim testi
echo "Port erişim testi..."
if [ ! -r "$REAL_PORT" ]; then
    echo "⚠️  UYARI: Port okunabilir değil!"
    ls -la "$REAL_PORT"
fi

# Port'u kullanan process var mı?
PORT_USERS=$(sudo fuser "$REAL_PORT" 2>&1 | grep -v "cannot" | wc -l)
if [ "$PORT_USERS" -gt 0 ]; then
    echo "⚠️  UYARI: Port kullanımda!"
    sudo fuser "$REAL_PORT" 2>&1 | grep -v "cannot"
    echo "Temizleniyor..."
    sudo fuser -k "$REAL_PORT" 2>/dev/null || true
    sleep 2
fi

echo "✓ Port hazır"
echo ""

# QGC kontrolü
echo "[3/3] QGC Durumu Kontrolü"
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "ÖNEMLİ: QGC'de şunu kontrol edin:"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo "QGC → MAVLink Console → nsh"
echo ""
echo "1. Durum kontrolü:"
echo "   uxrce_dds_client status"
echo ""
echo "   Beklenen:"
echo "   - Using transport: serial  ✅"
echo "   - Running, connected  ✅ (veya en azından 'Running')"
echo ""
echo "2. Eğer 'disconnected' ise, durdur ve yeniden başlat:"
echo "   uxrce_dds_client stop"
echo "   uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600"
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
read -t 5 -p "QGC'de kontrol ettiniz mi? (Enter: devam, Ctrl+C: iptal): " || true
echo ""

# Agent'ı foreground'da başlat
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "Agent'ı FOREGROUND'da başlatıyorum..."
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""
echo "Komut: sudo MicroXRCEAgent serial --dev $PX4_PORT -b 921600 -v 6"
echo "Port: $PX4_PORT → $REAL_PORT"
echo ""
echo "NOT: Tüm log'lar burada görünecek"
echo "     Ctrl+C ile durdurabilirsiniz"
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""

export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"

# Foreground'da çalıştır (tüm output'u görmek için)
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "$PX4_PORT" -b 921600 -v 6


