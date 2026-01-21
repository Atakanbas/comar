#!/bin/bash
# MicroXRCEAgent Test Scripti
# Sadece MicroXRCEAgent'ı başlatır ve test eder

echo "=========================================="
echo "MicroXRCEAgent Test"
echo "=========================================="
echo ""

# Port kontrolü
echo "[1/3] Port kontrolü..."
if [ ! -e "/dev/px4_telem2" ]; then
    echo "✗ HATA: /dev/px4_telem2 bulunamadı!"
    echo "   Pixhawk TELEM2 adaptörü bağlı mı kontrol edin."
    exit 1
fi
echo "✓ /dev/px4_telem2 bulundu"
echo ""

# MicroXRCEAgent kontrolü
echo "[2/3] MicroXRCEAgent kontrolü..."
if ! command -v MicroXRCEAgent &> /dev/null; then
    echo "✗ HATA: MicroXRCEAgent bulunamadı!"
    echo "   Kurulum gerekli."
    exit 1
fi
echo "✓ MicroXRCEAgent bulundu"
echo ""

# Eski process'leri temizle
echo "[3/3] Eski process'ler temizleniyor..."
pkill -f "MicroXRCEAgent" 2>/dev/null || true
fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 1
echo "✓ Temizlik tamamlandı"
echo ""

# LD_LIBRARY_PATH ayarla
if [ -d "/usr/local/lib" ]; then
    export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
fi

# MicroXRCEAgent'ı başlat
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "MicroXRCEAgent başlatılıyor..."
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "   Port: /dev/px4_telem2"
echo "   Baudrate: 921600"
echo "   Komut: sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6"
echo "   NOT: --discovery flag'i SERIAL transport'ta desteklenmiyor"
echo ""
echo "   NOT: sudo şifresi istenecek"
echo "   Durdurmak için: Ctrl+C"
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo ""

# MicroXRCEAgent'ı foreground'da başlat
# NOT: --discovery flag'i SERIAL transport'ta desteklenmiyor
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6

echo ""
echo "=========================================="
echo "MicroXRCEAgent durduruldu"
echo "=========================================="

