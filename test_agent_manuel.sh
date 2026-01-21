#!/bin/bash
# MicroXRCEAgent Manuel Test Scripti
# Komutu doğru şekilde çalıştırır ve hataları gösterir

echo "=========================================="
echo "MicroXRCEAgent Manuel Test"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# 1. Eski process'leri temizle
echo "[1/5] Eski process'leri temizliyorum..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sudo fuser -k /dev/ttyUSB2 2>/dev/null || true
sleep 2
echo "✓ Temizlik tamamlandı"
echo ""

# 2. Port kontrolü
echo "[2/5] Port kontrolü..."
if [ ! -e "/dev/px4_telem2" ]; then
    echo "✗ HATA: /dev/px4_telem2 bulunamadı!"
    exit 1
fi
REAL_PORT=$(readlink -f /dev/px4_telem2)
echo "✓ Port: /dev/px4_telem2 → $REAL_PORT"
echo ""

# 3. Port erişim testi
echo "[3/5] Port erişim testi..."
if sudo stty -F "$REAL_PORT" 921600 >/dev/null 2>&1; then
    echo "✓ Port erişilebilir, baudrate ayarlandı: 921600"
else
    echo "✗ HATA: Port'a erişilemiyor!"
    exit 1
fi
echo ""

# 4. MicroXRCEAgent kontrolü
echo "[4/5] MicroXRCEAgent kontrolü..."
if ! command -v MicroXRCEAgent &> /dev/null; then
    echo "✗ HATA: MicroXRCEAgent bulunamadı!"
    exit 1
fi
echo "✓ MicroXRCEAgent bulundu"
echo ""

# 5. Agent'ı başlat (foreground - hataları görmek için)
echo "[5/5] MicroXRCEAgent başlatılıyor..."
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "Komut: sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6"
echo "Port: /dev/px4_telem2 → $REAL_PORT"
echo "Baudrate: 921600"
echo ""
echo "NOT: Ctrl+C ile durdurabilirsiniz"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""

# LD_LIBRARY_PATH ayarla
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"

# Agent'ı foreground'da başlat (hataları görmek için)
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6

echo ""
echo "=========================================="
echo "MicroXRCEAgent durduruldu"
echo "=========================================="


