#!/bin/bash
# Production Kalitesi Validation Script
# RF2O + IMU + EKF + slam_toolbox sistem kalitesini test eder

set -e

WS_DIR="/home/ati/px4_lidar_slam_ws"
cd "$WS_DIR"

source /opt/ros/humble/setup.bash
[ -f "$WS_DIR/install/setup.bash" ] && source "$WS_DIR/install/setup.bash"

echo "=========================================="
echo "PRODUCTION KALİTE VALİDASYON"
echo "=========================================="
echo ""

# ============================================
# 1. TOPIC RATE KONTROLÜ
# ============================================
echo "=== 1. Topic Rate Kontrolü ==="
echo ""

echo "[1.1] /scan Hz (beklenen: ≥10 Hz, ideal: ≥12 Hz)"
SCAN_HZ=$(timeout 5 ros2 topic hz /scan 2>&1 | grep "average rate" | head -1 | awk '{print $3}' || echo "0")
if [ "$SCAN_HZ" != "0" ] && [ ! -z "$SCAN_HZ" ]; then
    echo "  ✓ /scan Hz: $SCAN_HZ"
else
    echo "  ✗ /scan yayınlanmıyor (sistem çalışmıyor olabilir)"
fi
echo ""

echo "[1.2] /scan_raw Hz (ham scan)"
timeout 5 ros2 topic hz /scan_raw 2>&1 | head -8 || echo "  ⚠ /scan_raw yok (normal, preprocessing kapalı olabilir)"
echo ""

echo "[1.3] /imu/data_cov Hz (beklenen: ≥50 Hz)"
IMU_HZ=$(timeout 5 ros2 topic hz /imu/data_cov 2>&1 | grep "average rate" | head -1 | awk '{print $3}' || echo "0")
if [ "$IMU_HZ" != "0" ] && [ ! -z "$IMU_HZ" ]; then
    echo "  ✓ /imu/data_cov Hz: $IMU_HZ"
else
    echo "  ✗ /imu/data_cov yayınlanmıyor (IMU bridge çalışmıyor - px4_msgs build edilmeli)"
fi
echo ""

echo "[1.4] /rf2o/odom_cov Hz (beklenen: ≥8 Hz)"
timeout 5 ros2 topic hz /rf2o/odom_cov 2>&1 | head -8 || echo "  ✗ /rf2o/odom_cov yayınlanmıyor"
echo ""

echo "[1.5] /odometry/filtered Hz (beklenen: ≥50 Hz)"
timeout 5 ros2 topic hz /odometry/filtered 2>&1 | head -8 || echo "  ✗ /odometry/filtered yayınlanmıyor"
echo ""

# ============================================
# 2. TF RATE KONTROLÜ
# ============================================
echo "=== 2. TF Rate Kontrolü ==="
echo ""

echo "[2.1] odom -> base_link TF (beklenen: ≥50 Hz)"
timeout 5 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | head -5 || echo "  ✗ TF yok"
echo ""

echo "[2.2] map -> odom TF (beklenen: ≥8 Hz)"
timeout 5 ros2 run tf2_ros tf2_echo map odom 2>&1 | head -5 || echo "  ✗ TF yok"
echo ""

# ============================================
# 3. IMU EKSEN KONTROLÜ
# ============================================
echo "=== 3. IMU Eksen Kontrolü ==="
echo ""
echo "Robotu YAVAŞÇA sağa-sola çevir (yaw ekseni)"
echo "5 saniye sonra ölçümler gösterilecek..."
sleep 5

echo ""
echo "[3.1] IMU Angular Velocity (3 ölçüm)"
IMU_AVAILABLE=$(timeout 2 ros2 topic echo /imu/data_cov --once 2>&1 | grep -c "angular_velocity" || echo "0")
if [ "$IMU_AVAILABLE" -gt 0 ]; then
    for i in {1..3}; do
        echo "  Ölçüm $i:"
        timeout 2 ros2 topic echo /imu/data_cov --once 2>&1 | grep -A 3 "angular_velocity:" | head -4 || echo "    ✗ Veri yok"
        sleep 1
    done
    echo ""
    echo "  BEKLENEN: angular_velocity.z değişmeli, x/y küçük kalmalı"
else
    echo "  ✗ /imu/data_cov veri yok (IMU bridge çalışmıyor)"
    echo "  ÇÖZÜM: bash fix_imu_now.sh (px4_msgs build et)"
fi
echo ""

echo "[3.2] IMU Covariance (-1 kontrolü)"
timeout 2 ros2 topic echo /imu/data_cov --once 2>&1 | grep -A 10 "angular_velocity_covariance:" | head -12 | grep -E "(-1|0\.0)" || echo "  ✓ Covariance dolu"
echo ""

# ============================================
# 4. EKF DURUMU
# ============================================
echo "=== 4. EKF Durumu ==="
echo ""

echo "[4.1] EKF Node Subscriptions"
ros2 node info /ekf_filter_node 2>&1 | grep -A 5 "Subscribers" || echo "  ✗ EKF node yok"
echo ""

echo "[4.2] EKF Filtered Odometry Orientation"
timeout 2 ros2 topic echo /odometry/filtered --once 2>&1 | grep -A 4 "orientation:" | head -5 || echo "  ✗ Odometry yok"
echo ""

# ============================================
# 5. SCAN KALİTE KONTROLÜ
# ============================================
echo "=== 5. Scan Kalite Kontrolü ==="
echo ""

echo "[5.1] Scan Range Limits"
timeout 2 ros2 topic echo /scan --once 2>&1 | grep -E "range_min|range_max" | head -2 || echo "  ✗ Scan yok"
echo ""

echo "[5.2] Scan Point Count"
timeout 2 ros2 topic echo /scan --once 2>&1 | grep "ranges:" | head -1 | awk '{print "  Point sayısı: " NF-1}' || echo "  ✗ Scan yok"
echo ""

# ============================================
# 6. SLAM TOOLBOX DURUMU
# ============================================
echo "=== 6. SLAM Toolbox Durumu ==="
echo ""

echo "[6.1] SLAM Toolbox Node"
ros2 node list | grep slam_toolbox && echo "  ✓ SLAM Toolbox çalışıyor" || echo "  ✗ SLAM Toolbox çalışmıyor"
echo ""

echo "[6.2] /map Topic"
timeout 2 ros2 topic echo /map --once 2>&1 | grep -E "width|height|resolution" | head -3 || echo "  ⚠ Map henüz oluşmamış (normal, robot hareket etmeli)"
echo ""

# ============================================
# 7. TEST SENARYOLARI (Manuel)
# ============================================
echo "=== 7. Test Senaryoları (Manuel) ==="
echo ""
echo "Aşağıdaki testleri manuel olarak yapın:"
echo ""
echo "[7.1] Standstill Test:"
echo "  - Robotu 60 saniye yerinde bırakın"
echo "  - x/y drift minimal olmalı (<5cm)"
echo ""
echo "[7.2] Pure Yaw Test:"
echo "  - Robotu yerinde 360° döndürün"
echo "  - x/y drift minimal olmalı (<10cm)"
echo "  - Yaw düzgün olmalı"
echo ""
echo "[7.3] Square Path Test:"
echo "  - 3x3m kare çizin"
echo "  - Başlangıca dönün"
echo "  - Map 'çift duvar' yapmamalı"
echo ""
echo "[7.4] Loop Closure Test:"
echo "  - Aynı koridoru 2 kez dolaşın"
echo "  - Loop closure düzgün olmalı"
echo ""

echo "=========================================="
echo "VALIDASYON TAMAMLANDI"
echo "=========================================="





