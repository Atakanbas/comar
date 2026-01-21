#!/bin/bash
# Transform Test Scripti
# TF tree'yi kontrol eder ve eksik transform'ları tespit eder

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"

echo "=========================================="
echo "Transform Tree Test"
echo "=========================================="
echo ""

# Transform kontrolü
echo "[1/4] Transform kontrolü..."
echo ""

# map -> odom
echo "map -> odom:"
if timeout 2 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -q "At time"; then
    echo "✓ OK"
else
    echo "✗ EKSİK - SLAM Toolbox çalışmıyor olabilir"
fi

# odom -> base_link
echo ""
echo "odom -> base_link:"
if timeout 2 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -q "At time"; then
    echo "✓ OK"
else
    echo "✗ EKSİK - EKF çalışmıyor olabilir"
fi

# base_footprint -> base_link
echo ""
echo "base_footprint -> base_link:"
if timeout 2 ros2 run tf2_ros tf2_echo base_footprint base_link 2>&1 | grep -q "At time"; then
    echo "✓ OK"
else
    echo "✗ EKSİK - robot_state_publisher çalışmıyor olabilir"
fi

# base_footprint -> map (zincir)
echo ""
echo "base_footprint -> map (zincir):"
if timeout 2 ros2 run tf2_ros tf2_echo base_footprint map 2>&1 | grep -q "At time"; then
    echo "✓ OK"
else
    echo "✗ EKSİK - Transform zinciri kopuk!"
fi

# TF tree görselleştirme
echo ""
echo "[2/4] TF tree görselleştirme..."
ros2 run tf2_tools view_frames 2>&1 | tail -5
if [ -f frames.pdf ]; then
    echo "✓ frames.pdf oluşturuldu"
else
    echo "⚠️  frames.pdf oluşturulamadı"
fi

# Yaw drift testi (robot döndürülürken)
echo ""
echo "[3/4] YAW DRIFT TESTİ"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "Robotu yerinde döndürürken şu komutu çalıştır:"
echo "  ros2 run tf2_ros tf2_echo odom base_link"
echo ""
echo "Beklenen davranış:"
echo "  - Yaw (z rotation) akıcı artmalı/azalmalı"
echo "  - X, Y neredeyse sabit kalmalı (0.0 civarı)"
echo "  - Eğer X, Y değişiyorsa: EKF/IMU yaw bozuk!"
echo ""

# LaserScan -> Map hizalama testi
echo ""
echo "[4/4] LASERSCAN -> MAP HİZALAMA TESTİ"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "RViz'de kontrol et:"
echo "  1. Map display ekli mi? (Add → Map → Topic: /map)"
echo "  2. LaserScan Decay Time = 0.1 mi? (0 değil!)"
echo "  3. LaserScan Size (m) = 0.02 mi? (0.1 değil!)"
echo "  4. Robot döndürülürken:"
echo "     - Map SABİT kalmalı"
echo "     - LaserScan map üstüne OTURMALI"
echo "     - Robot model HAREKET etmeli"
echo ""

echo "=========================================="
echo "Test tamamlandı"
echo "=========================================="

