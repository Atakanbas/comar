#!/bin/bash
# MicroXRCEAgent - PX4 Bağlantı Test Scripti

echo "=========================================="
echo "MicroXRCEAgent - PX4 Bağlantı Testi"
echo "=========================================="
echo ""

# ROS2 ortamı
source /opt/ros/humble/setup.bash 2>/dev/null || {
    echo "✗ HATA: ROS2 ortamı bulunamadı!"
    exit 1
}

# 1. MicroXRCEAgent kontrolü
echo "[1/4] MicroXRCEAgent kontrolü..."
AGENT_PID=$(pgrep -f "MicroXRCEAgent.*px4_telem2")
if [ -n "$AGENT_PID" ]; then
    echo "✓ MicroXRCEAgent çalışıyor (PID: $AGENT_PID)"
else
    echo "✗ MicroXRCEAgent çalışmıyor!"
    echo "   Başlatın: bash test_microxrce_agent.sh"
    exit 1
fi
echo ""

# 2. Port kontrolü
echo "[2/4] Port kontrolü..."
if [ ! -e "/dev/px4_telem2" ]; then
    echo "✗ HATA: /dev/px4_telem2 bulunamadı!"
    exit 1
fi

PORT_USER=$(sudo lsof /dev/px4_telem2 2>/dev/null | grep -v "COMMAND" | awk '{print $1}')
if [ -n "$PORT_USER" ]; then
    echo "✓ Port kullanılıyor: $PORT_USER"
    if [[ "$PORT_USER" == *"MicroXRCE"* ]]; then
        echo "  ✅ Doğru process (MicroXRCEAgent)"
    else
        echo "  ⚠️  Farklı process kullanıyor: $PORT_USER"
    fi
else
    echo "⚠️  Port kullanılmıyor görünüyor"
fi
echo ""

# 3. ROS2 Topic kontrolü
echo "[3/4] ROS2 Topic kontrolü..."
echo "   Bekleniyor (5 saniye)..."
sleep 5

FMU_TOPICS=$(ros2 topic list 2>/dev/null | grep -E "fmu|imu" | head -10)

if [ -n "$FMU_TOPICS" ]; then
    echo "✅ BAĞLANTI ÇALIŞIYOR!"
    echo ""
    echo "   Bulunan topic'ler:"
    echo "$FMU_TOPICS" | sed 's/^/   - /'
    echo ""
    echo "   Örnek topic verisi:"
    echo "   ros2 topic echo /fmu/out/vehicle_attitude --once"
else
    echo "❌ BAĞLANTI YOK - Topic'ler gelmiyor"
    echo ""
    echo "   Kontrol edilmesi gerekenler:"
    echo "   1. PX4 parametreleri doğru mu?"
    echo "      - UXRCE_DDS_CFG = 102"
    echo "      - SER_TEL2_BAUD = 921600"
    echo "      - MAV_1_CONFIG = 0"
    echo "   2. Pixhawk reboot edildi mi?"
    echo "   3. QGC'de uxrce_dds_client durumu:"
    echo "      nsh → uxrce_dds_client status"
fi
echo ""

# 4. Topic örneği (eğer varsa)
if [ -n "$FMU_TOPICS" ]; then
    echo "[4/4] Topic verisi örneği..."
    FIRST_TOPIC=$(echo "$FMU_TOPICS" | head -1)
    if [ -n "$FIRST_TOPIC" ]; then
        echo "   Topic: $FIRST_TOPIC"
        echo "   (İlk mesaj bekleniyor...)"
        timeout 3 ros2 topic echo "$FIRST_TOPIC" --once 2>/dev/null | head -5 || echo "   (Veri gelmedi veya timeout)"
    fi
else
    echo "[4/4] Topic verisi kontrol edilemedi (topic yok)"
fi
echo ""

echo "=========================================="
echo "Test tamamlandı"
echo "=========================================="

