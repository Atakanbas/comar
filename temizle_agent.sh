#!/bin/bash
# Tüm Agent process'lerini temizleme scripti

echo "=========================================="
echo "MicroXRCEAgent TEMİZLEME"
echo "=========================================="
echo ""

echo "[1/3] Tüm Agent process'leri durduruluyor..."
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sleep 2

echo "[2/3] Port'lar temizleniyor..."
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
REAL_PORT=$(readlink -f /dev/px4_telem2 2>/dev/null || echo "/dev/ttyUSB1")
sudo fuser -k "$REAL_PORT" 2>/dev/null || true
sleep 2

echo "[3/3] Kontrol..."
REMAINING=$(ps aux | grep "MicroXRCEAgent" | grep -v grep | wc -l)
if [ "$REMAINING" -eq 0 ]; then
    echo "✓ Tüm Agent process'leri temizlendi"
else
    echo "⚠️  Hala $REMAINING Agent process çalışıyor"
    echo "   Manuel temizlik gerekebilir:"
    echo "   sudo killall -9 MicroXRCEAgent"
fi
echo ""

echo "=========================================="
echo "Temizlik tamamlandı!"
echo "=========================================="
echo ""
echo "Şimdi Agent'ı yeniden başlat:"
echo "  bash baslat_sistem.sh"
