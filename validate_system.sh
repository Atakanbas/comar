#!/bin/bash
# ============================================
# System Validation Script
# Pipeline'ın her adımını doğrular
# ============================================

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"
source install/setup.bash

echo "=========================================="
echo "SYSTEM VALIDATION"
echo "=========================================="
echo ""

ERRORS=0

# ============================================
# 1. TOPIC HZ CHECK
# ============================================
echo "[1/8] Topic Hz kontrolü..."
echo ""

echo "  /scan:"
if timeout 3 ros2 topic hz /scan 2>&1 | grep -q "average rate"; then
    HZ=$(timeout 3 ros2 topic hz /scan 2>&1 | grep "average rate" | awk '{print $3}')
    echo "    ✓ /scan yayınlanıyor (~${HZ} Hz)"
    if (( $(echo "$HZ < 8.0" | bc -l) )); then
        echo "    ⚠️  UYARI: /scan Hz çok düşük (< 8 Hz), RF2O dönüşte sorun yaşayabilir"
    fi
else
    echo "    ✗ /scan yayınlanmıyor!"
    ((ERRORS++))
fi

echo "  /rf2o/odom_cov:"
if timeout 3 ros2 topic hz /rf2o/odom_cov 2>&1 | grep -q "average rate"; then
    HZ=$(timeout 3 ros2 topic hz /rf2o/odom_cov 2>&1 | grep "average rate" | awk '{print $3}')
    echo "    ✓ /rf2o/odom_cov yayınlanıyor (~${HZ} Hz)"
else
    echo "    ✗ /rf2o/odom_cov yayınlanmıyor!"
    ((ERRORS++))
fi

echo "  /imu/data_cov:"
if timeout 3 ros2 topic hz /imu/data_cov 2>&1 | grep -q "average rate"; then
    HZ=$(timeout 3 ros2 topic hz /imu/data_cov 2>&1 | grep "average rate" | awk '{print $3}')
    echo "    ✓ /imu/data_cov yayınlanıyor (~${HZ} Hz)"
else
    echo "    ✗ /imu/data_cov yayınlanmıyor!"
    ((ERRORS++))
fi

echo "  /odometry/filtered:"
if timeout 3 ros2 topic hz /odometry/filtered 2>&1 | grep -q "average rate"; then
    HZ=$(timeout 3 ros2 topic hz /odometry/filtered 2>&1 | grep "average rate" | awk '{print $3}')
    echo "    ✓ /odometry/filtered yayınlanıyor (~${HZ} Hz)"
else
    echo "    ✗ /odometry/filtered yayınlanmıyor! (EKF çalışmıyor)"
    ((ERRORS++))
fi

echo "  /map:"
if timeout 3 ros2 topic hz /map 2>&1 | grep -q "average rate"; then
    echo "    ✓ /map yayınlanıyor"
else
    echo "    ⚠️  /map henüz yayınlanmıyor (SLAM Toolbox başlatılıyor olabilir)"
fi

echo ""

# ============================================
# 2. NODE CHECK
# ============================================
echo "[2/8] Node kontrolü..."
REQUIRED_NODES=("cov_fixer" "px4_to_imu_bridge" "rf2o_laser_odometry" "ekf_filter_node" "slam_toolbox")
for NODE in "${REQUIRED_NODES[@]}"; do
    if ros2 node list 2>/dev/null | grep -q "$NODE"; then
        echo "  ✓ $NODE çalışıyor"
    else
        echo "  ✗ $NODE çalışmıyor!"
        ((ERRORS++))
    fi
done
echo ""

# ============================================
# 3. TF CHECK
# ============================================
echo "[3/8] TF kontrolü..."
echo "  odom -> base_link:"
if timeout 2 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -q "At time"; then
    echo "    ✓ odom -> base_link TF yayınlanıyor (EKF)"
else
    echo "    ✗ odom -> base_link TF yok! (EKF çalışmıyor)"
    ((ERRORS++))
fi

echo "  map -> odom:"
if timeout 2 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -q "At time"; then
    echo "    ✓ map -> odom TF yayınlanıyor (SLAM Toolbox)"
else
    echo "    ⚠️  map -> odom TF henüz yok (SLAM Toolbox başlatılıyor olabilir)"
fi

echo "  base_link -> laser_frame:"
if timeout 1 ros2 run tf2_ros tf2_echo base_link laser_frame 2>&1 | grep -q "At time"; then
    echo "    ✓ base_link -> laser_frame TF yayınlanıyor (robot_state_publisher)"
else
    echo "    ✗ base_link -> laser_frame TF yok!"
    ((ERRORS++))
fi

echo "  base_link -> imu_link:"
if timeout 1 ros2 run tf2_ros tf2_echo base_link imu_link 2>&1 | grep -q "At time"; then
    echo "    ✓ base_link -> imu_link TF yayınlanıyor (robot_state_publisher)"
else
    echo "    ✗ base_link -> imu_link TF yok!"
    ((ERRORS++))
fi
echo ""

# ============================================
# 4. FRAME ID CHECK
# ============================================
echo "[4/8] Frame ID kontrolü..."
SCAN_FRAME=$(timeout 2 ros2 topic echo /scan --once 2>&1 | grep "frame_id:" | head -1 | awk '{print $2}')
if [ "$SCAN_FRAME" == "laser_frame" ]; then
    echo "  ✓ /scan frame_id: $SCAN_FRAME (doğru)"
else
    echo "  ✗ /scan frame_id: $SCAN_FRAME (laser_frame olmalı!)"
    ((ERRORS++))
fi

ODOM_FRAME=$(timeout 2 ros2 topic echo /rf2o/odom_cov --once 2>&1 | grep "frame_id:" | head -1 | awk '{print $2}')
if [ "$ODOM_FRAME" == "odom" ]; then
    echo "  ✓ /rf2o/odom_cov frame_id: $ODOM_FRAME (doğru)"
else
    echo "  ✗ /rf2o/odom_cov frame_id: $ODOM_FRAME (odom olmalı!)"
    ((ERRORS++))
fi

IMU_FRAME=$(timeout 2 ros2 topic echo /imu/data_cov --once 2>&1 | grep "frame_id:" | head -1 | awk '{print $2}')
if [ "$IMU_FRAME" == "imu_link" ]; then
    echo "  ✓ /imu/data_cov frame_id: $IMU_FRAME (doğru)"
else
    echo "  ✗ /imu/data_cov frame_id: $IMU_FRAME (imu_link olmalı!)"
    ((ERRORS++))
fi
echo ""

# ============================================
# 5. COVARIANCE CHECK
# ============================================
echo "[5/8] Covariance kontrolü..."
ODOM_COV=$(timeout 2 ros2 topic echo /rf2o/odom_cov --once 2>&1 | grep -A 36 "covariance:" | grep -E "^  - [0-9]" | head -1 | awk '{print $2}')
if [ "$ODOM_COV" != "0.0" ] && [ "$ODOM_COV" != "0" ]; then
    echo "  ✓ /rf2o/odom_cov covariance dolu (ilk eleman: $ODOM_COV)"
else
    echo "  ✗ /rf2o/odom_cov covariance 0! (covariance fixer çalışmıyor)"
    ((ERRORS++))
fi

IMU_COV=$(timeout 2 ros2 topic echo /imu/data_cov --once 2>&1 | grep -A 9 "angular_velocity_covariance:" | tail -1 | awk '{print $2}')
if [ "$IMU_COV" != "0.0" ] && [ "$IMU_COV" != "0" ]; then
    echo "  ✓ /imu/data_cov angular_velocity_covariance dolu (son eleman: $IMU_COV)"
else
    echo "  ✗ /imu/data_cov angular_velocity_covariance 0! (covariance fixer çalışmıyor)"
    ((ERRORS++))
fi
echo ""

# ============================================
# 6. EKF CONFIG CHECK
# ============================================
echo "[6/8] EKF config kontrolü..."
EKF_WORLD=$(ros2 param get /ekf_filter_node world_frame 2>&1 | grep "String value is:" | awk '{print $4}')
if [ "$EKF_WORLD" == "odom" ]; then
    echo "  ✓ EKF world_frame: $EKF_WORLD (doğru)"
else
    echo "  ✗ EKF world_frame: $EKF_WORLD (odom olmalı!)"
    ((ERRORS++))
fi

EKF_TWO_D=$(ros2 param get /ekf_filter_node two_d_mode 2>&1 | grep "Bool value is:" | awk '{print $4}')
if [ "$EKF_TWO_D" == "True" ]; then
    echo "  ✓ EKF two_d_mode: $EKF_TWO_D (doğru)"
else
    echo "  ✗ EKF two_d_mode: $EKF_TWO_D (True olmalı!)"
    ((ERRORS++))
fi
echo ""

# ============================================
# 7. SLAM TOOLBOX CHECK
# ============================================
echo "[7/8] SLAM Toolbox config kontrolü..."
SLAM_ODOM=$(ros2 param get /slam_toolbox odom_frame 2>&1 | grep "String value is:" | awk '{print $4}')
if [ "$SLAM_ODOM" == "odom" ]; then
    echo "  ✓ SLAM Toolbox odom_frame: $SLAM_ODOM (doğru)"
else
    echo "  ✗ SLAM Toolbox odom_frame: $SLAM_ODOM (odom olmalı!)"
    ((ERRORS++))
fi

SLAM_BASE=$(ros2 param get /slam_toolbox base_frame 2>&1 | grep "String value is:" | awk '{print $4}')
if [ "$SLAM_BASE" == "base_link" ]; then
    echo "  ✓ SLAM Toolbox base_frame: $SLAM_BASE (doğru)"
else
    echo "  ✗ SLAM Toolbox base_frame: $SLAM_BASE (base_link olmalı!)"
    ((ERRORS++))
fi
echo ""

# ============================================
# 8. SUMMARY
# ============================================
echo "[8/8] Özet..."
echo "=========================================="
if [ $ERRORS -eq 0 ]; then
    echo "✅ TÜM KONTROLLER BAŞARILI!"
    echo ""
    echo "Sistem hazır. Test senaryoları:"
    echo "  1. Robot yerinde dururken drift kontrolü"
    echo "  2. Yerinde yaw döndürme testi"
    echo "  3. Düz ileri sürme testi"
    echo "  4. Kare çizme testi (map overlap kontrolü)"
    exit 0
else
    echo "❌ $ERRORS HATA BULUNDU!"
    echo ""
    echo "Lütfen yukarıdaki hataları düzeltin ve tekrar çalıştırın."
    exit 1
fi






