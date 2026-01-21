#!/bin/bash
# Map sorunu çözüm scripti

echo "=========================================="
echo "MAP SORUNU ÇÖZÜM SCRIPTİ"
echo "=========================================="
echo ""

cd ~/px4_lidar_slam_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

echo "🔍 1. TÜM TOPIC'LER:"
echo "----------------------------------------"
ros2 topic list 2>&1 | grep -E "scan|odom|map|imu" | head -20
echo ""

echo "🔍 2. SCAN KONTROLÜ:"
echo "----------------------------------------"
if timeout 2 ros2 topic hz /scan 2>&1 | grep -q "average rate"; then
    echo "   ✅ /scan yayınlanıyor"
    ros2 topic hz /scan 2>&1 | head -3
else
    echo "   ❌ /scan YAYINLANMIYOR!"
    echo "   → YDLIDAR driver çalışmıyor veya lidar ile iletişim kuramıyor"
fi
echo ""

echo "🔍 3. RF2O ODOM KONTROLÜ:"
echo "----------------------------------------"
if timeout 2 ros2 topic hz /rf2o/odom 2>&1 | grep -q "average rate"; then
    echo "   ✅ /rf2o/odom yayınlanıyor"
    ros2 topic hz /rf2o/odom 2>&1 | head -3
else
    echo "   ❌ /rf2o/odom YAYINLANMIYOR!"
    echo "   → RF2O scan beklemiyor (scan gelmediği için)"
fi
echo ""

echo "🔍 4. EKF FILTERED KONTROLÜ:"
echo "----------------------------------------"
if timeout 2 ros2 topic hz /odometry/filtered 2>&1 | grep -q "average rate"; then
    echo "   ✅ /odometry/filtered yayınlanıyor"
    ros2 topic hz /odometry/filtered 2>&1 | head -3
else
    echo "   ❌ /odometry/filtered YAYINLANMIYOR!"
    echo "   → EKF odometry beklemiyor (RF2O + IMU gelmediği için)"
fi
echo ""

echo "🔍 5. MAP KONTROLÜ:"
echo "----------------------------------------"
if timeout 2 ros2 topic hz /map 2>&1 | grep -q "average rate"; then
    echo "   ✅ /map yayınlanıyor"
    ros2 topic hz /map 2>&1 | head -3
else
    echo "   ❌ /map YAYINLANMIYOR!"
    echo "   → SLAM Toolbox map üretemiyor (scan veya odometry gelmediği için)"
fi
echo ""

echo "🔍 6. TF KONTROLÜ:"
echo "----------------------------------------"
if timeout 2 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -q "At time"; then
    echo "   ✅ odom -> base_link TF var"
else
    echo "   ❌ odom -> base_link TF YOK!"
    echo "   → EKF TF yayınlamıyor (odometry gelmediği için)"
fi

if timeout 2 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -q "At time"; then
    echo "   ✅ map -> odom TF var"
else
    echo "   ❌ map -> odom TF YOK!"
    echo "   → SLAM Toolbox TF yayınlamıyor (scan veya odometry gelmediği için)"
fi
echo ""

echo "🔍 7. YDLIDAR DRIVER KONTROLÜ:"
echo "----------------------------------------"
if ps aux | grep -q "[y]dlidar_ros2_driver_node"; then
    echo "   ✅ YDLIDAR driver process çalışıyor"
    ps aux | grep "[y]dlidar_ros2_driver_node" | head -1
else
    echo "   ❌ YDLIDAR driver process ÇALIŞMIYOR!"
fi
echo ""

echo "🔍 8. LIDAR PORT KONTROLÜ:"
echo "----------------------------------------"
if [ -e /dev/ydlidar_g2 ]; then
    echo "   ✅ /dev/ydlidar_g2 mevcut"
    ls -la /dev/ydlidar_g2
else
    echo "   ❌ /dev/ydlidar_g2 MEVCUT DEĞİL!"
fi
echo ""

echo "=========================================="
echo "ÖZET:"
echo "=========================================="
echo ""
echo "SORUN: /scan topic'i yayınlanmıyor"
echo "NEDEN: YDLIDAR driver lidar ile iletişim kuramıyor"
echo ""
echo "ÇÖZÜM ADIMLARI:"
echo "1. YDLIDAR driver terminal çıktısını kontrol edin (hata mesajları)"
echo "2. Lidar'ın çalıştığından emin olun (motor dönüyor mu?)"
echo "3. Port'u temizleyin: sudo fuser -k /dev/ydlidar_g2"
echo "4. YDLIDAR config'i kontrol edin:"
echo "   ~/px4_lidar_slam_ws/src/enelsis_bringup/config/ydlidar_g2.yaml"
echo "5. YDLIDAR driver'ı manuel test edin:"
echo "   bash ~/px4_lidar_slam_ws/test_ydlidar.sh"
echo "6. Sistemi yeniden başlatın:"
echo "   bash ~/px4_lidar_slam_ws/temizle_ve_baslat.sh"
echo ""

