#!/bin/bash
# Jitter/Titreme Test Script
echo "=========================================="
echo "JITTER/TITREME TEST"
echo "=========================================="
echo ""

source /opt/ros/humble/setup.bash
[ -f "/home/ati/px4_lidar_slam_ws/install/setup.bash" ] && source /home/ati/px4_lidar_slam_ws/install/setup.bash

echo "=== 1. IMU Angular Velocity Test ==="
echo "Robotu YAVAŞÇA sağa-sola çevir (yaw ekseni)"
echo "5 saniye sonra ölçümler gösterilecek..."
sleep 5

for i in {1..3}; do
    echo ""
    echo "Ölçüm $i:"
    timeout 2 ros2 topic echo /imu/data_cov --once 2>&1 | grep -A 3 "angular_velocity:" | head -4
    sleep 1
done

echo ""
echo "=== 2. IMU Angular Velocity Covariance ==="
timeout 2 ros2 topic echo /imu/data_cov --once 2>&1 | grep -A 10 "angular_velocity_covariance:" | head -12

echo ""
echo "=== 3. /scan Hz Test ==="
timeout 12 ros2 topic hz /scan 2>&1 | head -15





