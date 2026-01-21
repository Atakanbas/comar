#!/bin/bash
# QGC Çakışma Kontrol Scripti

echo "=========================================="
echo "QGC ÇAKIŞMA KONTROLÜ"
echo "=========================================="
echo ""

# 1. QGC process kontrolü
echo "[1/4] QGC Process Kontrolü"
QGC_PROCESS=$(ps aux | grep -E "qgroundcontrol|QGroundControl" | grep -v grep)
if [ -n "$QGC_PROCESS" ]; then
    echo "⚠️  QGC çalışıyor:"
    echo "$QGC_PROCESS" | head -1
    echo ""
    echo "   ÖNERİ: Haritalama sırasında QGC'yi kapat veya veri hızını düşür"
else
    echo "✓ QGC çalışmıyor"
fi
echo ""

# 2. Port kullanımı kontrolü
echo "[2/4] Port Kullanımı Kontrolü"
if command -v lsof &> /dev/null; then
    echo "QGC portları:"
    lsof /dev/ttyACM0 2>&1 | grep -v "COMMAND" | head -3 || echo "  ttyACM0 kullanılmıyor"
    echo ""
    echo "MicroXRCEAgent portu:"
    lsof /dev/px4_telem2 2>&1 | grep -v "COMMAND" | head -3 || echo "  px4_telem2 kullanılmıyor"
else
    echo "⚠️  lsof bulunamadı, port kontrolü yapılamıyor"
fi
echo ""

# 3. IMU verisi kontrolü
echo "[3/4] IMU Verisi Kontrolü"
source /opt/ros/humble/setup.bash 2>/dev/null
[ -f "/home/ati/px4_lidar_slam_ws/install/setup.bash" ] && source /home/ati/px4_lidar_slam_ws/install/setup.bash 2>/dev/null

IMU_HZ=$(timeout 3 ros2 topic hz /imu/data_cov 2>&1 | grep "average rate" | awk '{print $3}' || echo "0")
if [ "$IMU_HZ" != "0" ] && [ ! -z "$IMU_HZ" ]; then
    IMU_HZ_NUM=$(echo "$IMU_HZ" | sed 's/[^0-9.]//g')
    if (( $(echo "$IMU_HZ_NUM >= 50" | bc -l 2>/dev/null || echo "0") )); then
        echo "✓ IMU verisi düzgün: $IMU_HZ Hz (beklenen: ≥50 Hz)"
    else
        echo "⚠️  IMU verisi düşük: $IMU_HZ Hz (beklenen: ≥50 Hz)"
        echo "   QGC çakışması olabilir!"
    fi
else
    echo "✗ IMU verisi gelmiyor (sistem çalışmıyor olabilir)"
fi
echo ""

# 4. MicroXRCEAgent kontrolü
echo "[4/4] MicroXRCEAgent Kontrolü"
AGENT_PROCESS=$(ps aux | grep "MicroXRCEAgent.*px4_telem2" | grep -v grep)
if [ -n "$AGENT_PROCESS" ]; then
    echo "✓ MicroXRCEAgent çalışıyor"
    NICE_LEVEL=$(echo "$AGENT_PROCESS" | awk '{print $6}')
    if [ "$NICE_LEVEL" = "-10" ] || [ "$NICE_LEVEL" = "-" ]; then
        echo "  ✓ Yüksek öncelik (nice -10) aktif"
    else
        echo "  ⚠️  Normal öncelik (yüksek öncelik önerilir)"
    fi
else
    echo "✗ MicroXRCEAgent çalışmıyor"
fi
echo ""

echo "=========================================="
echo "ÖNERİLER"
echo "=========================================="
echo ""
echo "1. QGC'yi haritalama sırasında kapat"
echo "2. VEYA QGC'de veri hızını düşür (57600 veya 115200)"
echo "3. VEYA QGC'de MAV_1_CONFIG = 0 (TELEM2'de MAVLink kapalı)"
echo "4. MicroXRCEAgent yüksek öncelikle çalışıyor (nice -10)"
echo ""




