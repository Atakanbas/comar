#!/bin/bash
# MicroXRCEAgent - PX4 Bağlantı Son Adım (SERIAL modunda ama disconnected)

echo "=========================================="
echo "MicroXRCEAgent - PX4 Bağlantı Son Adım"
echo "=========================================="
echo ""

# ROS2 ortamı
source /opt/ros/humble/setup.bash 2>/dev/null || {
    echo "⚠️  ROS2 ortamı bulunamadı, devam ediliyor..."
}

echo "[1/3] MicroXRCEAgent kontrolü..."
AGENT_PID=$(pgrep -f "MicroXRCEAgent.*px4_telem2")
if [ -n "$AGENT_PID" ]; then
    echo "✓ MicroXRCEAgent çalışıyor (PID: $AGENT_PID)"
else
    echo "✗ MicroXRCEAgent çalışmıyor!"
    echo "   Başlatın: bash test_microxrce_agent.sh"
    exit 1
fi
echo ""

echo "[2/3] ROS2 Topic kontrolü (10 saniye bekleniyor)..."
echo "   (Eğer topic'ler geliyorsa bağlantı çalışıyor demektir!)"
sleep 10

FMU_TOPICS=$(ros2 topic list 2>/dev/null | grep -E "fmu" | head -10)

if [ -n "$FMU_TOPICS" ]; then
    echo ""
    echo "✅✅✅ BAĞLANTI ÇALIŞIYOR! ✅✅✅"
    echo ""
    echo "   Bulunan topic'ler:"
    echo "$FMU_TOPICS" | sed 's/^/   - /'
    echo ""
    echo "   QGC'de 'disconnected' görünse bile, topic'ler geliyorsa bağlantı çalışıyor!"
    echo ""
    echo "   Örnek topic verisi:"
    FIRST_TOPIC=$(echo "$FMU_TOPICS" | head -1)
    if [ -n "$FIRST_TOPIC" ]; then
        echo "   ros2 topic echo $FIRST_TOPIC --once"
    fi
else
    echo ""
    echo "❌ Topic'ler henüz gelmiyor"
    echo ""
    echo "[3/3] Yeniden senkronizasyon denemesi..."
    echo ""
    echo "   QGC'de şu komutları çalıştırın:"
    echo "   nsh → uxrce_dds_client stop"
    echo "   (2 saniye bekle)"
    echo "   nsh → uxrce_dds_client start"
    echo ""
    echo "   VEYA"
    echo ""
    echo "   MicroXRCEAgent'ı yeniden başlatın:"
    echo "   1. Ctrl+C ile durdurun"
    echo "   2. bash test_microxrce_agent.sh"
    echo "   3. 10 saniye bekle"
    echo "   4. QGC'de: uxrce_dds_client status"
fi
echo ""

echo "=========================================="
echo "Test tamamlandı"
echo "=========================================="

