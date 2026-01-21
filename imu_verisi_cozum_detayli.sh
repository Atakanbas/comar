#!/bin/bash
# IMU Verisi Sorunu - Detaylı Çözüm Scripti

echo "=========================================="
echo "IMU VERİSİ SORUNU - DETAYLI ÇÖZÜM"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$WS_DIR/install/setup.bash" 2>/dev/null || true

echo "=== 1. MEVCUT DURUM ==="
echo ""

echo "1.1 PX4 topic'leri:"
PX4_TOPICS=$(timeout 3 ros2 topic list 2>&1 | grep "fmu/out" | wc -l)
echo "   Topic sayısı: $PX4_TOPICS"
if [ "$PX4_TOPICS" -gt 0 ]; then
    echo "   ✓ PX4 topic'leri bulundu"
else
    echo "   ✗ PX4 topic'leri YOK!"
fi
echo ""

echo "1.2 sensor_combined publisher:"
PUB_COUNT=$(timeout 2 ros2 topic info /fmu/out/sensor_combined 2>&1 | grep "Publisher count" | awk '{print $3}' || echo "0")
echo "   Publisher count: $PUB_COUNT"
if [ "$PUB_COUNT" != "0" ] && [ "$PUB_COUNT" != "" ]; then
    echo "   ✓ Publisher var"
else
    echo "   ✗ Publisher YOK! (SORUN BURADA!)"
fi
echo ""

echo "1.3 sensor_combined verisi:"
SENSOR_HZ=$(timeout 3 ros2 topic hz /fmu/out/sensor_combined 2>&1 | grep "average rate" | awk '{print $3}' || echo "0")
if [ "$SENSOR_HZ" != "0" ] && [ ! -z "$SENSOR_HZ" ]; then
    echo "   ✓ Veri geliyor: $SENSOR_HZ Hz"
else
    echo "   ✗ Veri gelmiyor"
fi
echo ""

echo "1.4 IMU bridge node:"
if ros2 node list 2>&1 | grep -q px4_to_imu_bridge; then
    echo "   ✓ IMU bridge çalışıyor"
else
    echo "   ✗ IMU bridge çalışmıyor!"
fi
echo ""

echo "1.5 /imu/data verisi:"
IMU_HZ=$(timeout 3 ros2 topic hz /imu/data 2>&1 | grep "average rate" | awk '{print $3}' || echo "0")
if [ "$IMU_HZ" != "0" ] && [ ! -z "$IMU_HZ" ]; then
    echo "   ✓ IMU verisi geliyor: $IMU_HZ Hz"
else
    echo "   ✗ IMU verisi gelmiyor"
fi
echo ""

echo "=== 2. SORUN TESPİTİ ==="
echo ""

if [ "$PUB_COUNT" = "0" ] || [ -z "$PUB_COUNT" ]; then
    echo "❌ KRİTİK SORUN: PX4 topic'lerinde Publisher count: 0"
    echo ""
    echo "Bu, MicroXRCEAgent'ın PX4'ten veri aldığı ama ROS2 DDS domain'ine"
    echo "yayınlamadığı anlamına geliyor."
    echo ""
    echo "Olası nedenler:"
    echo "  1. Agent-PX4 handshake tamamlanmamış"
    echo "  2. Agent ROS2 DDS domain'ine bağlanamıyor"
    echo "  3. Agent topic discovery çalışmıyor"
    echo "  4. PX4 tarafında topic'ler yayınlanmıyor"
    echo ""
    
    echo "=== 3. ÇÖZÜM ADIMLARI ==="
    echo ""
    
    echo "Adım 1: Agent'ı durdur"
    echo "  sudo pkill -9 -f MicroXRCEAgent"
    echo "  sudo fuser -k /dev/px4_telem2"
    echo ""
    
    echo "Adım 2: PX4'ü reboot et (QGC'de)"
    echo "  QGC → MAVLink Console → nsh:"
    echo "    reboot"
    echo ""
    echo "  30-60 saniye bekle (reboot tamamlanana kadar)"
    echo ""
    
    echo "Adım 3: PX4 uxrce_dds_client durumunu kontrol et"
    echo "  QGC → MAVLink Console → nsh:"
    echo "    uxrce_dds_client status"
    echo ""
    echo "  Beklenen:"
    echo "    Status: connected"
    echo "    Publications: 13 (outgoing)"
    echo "    TX: >0 B/s"
    echo ""
    
    echo "Adım 4: Agent'ı yeniden başlat"
    echo "  bash baslat_sistem.sh"
    echo ""
    
    echo "Adım 5: 30 saniye bekle (handshake için)"
    echo ""
    
    echo "Adım 6: Publisher kontrolü"
    echo "  ros2 topic info /fmu/out/sensor_combined"
    echo "  Beklenen: Publisher count > 0"
    echo ""
    
else
    echo "✓ Publisher var, sorun başka bir yerde olabilir"
    echo ""
    echo "Kontrol edilecekler:"
    echo "  1. sensor_combined verisi geliyor mu? ($SENSOR_HZ Hz)"
    echo "  2. IMU bridge çalışıyor mu?"
    echo "  3. /imu/data verisi geliyor mu? ($IMU_HZ Hz)"
fi

echo ""
echo "=========================================="
echo "Kontrol tamamlandı!"
echo "=========================================="

