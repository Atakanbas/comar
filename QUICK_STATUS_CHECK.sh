#!/bin/bash
source /opt/ros/humble/setup.bash
[ -f "/home/ati/px4_lidar_slam_ws/install/setup.bash" ] && source /home/ati/px4_lidar_slam_ws/install/setup.bash

echo "=== Node'lar ==="
ros2 node list 2>&1 | grep -E "(ydlidar|rf2o|cov_fixer|scan_preprocessor|px4|ekf|slam)" | head -10
echo ""
echo "=== Topic'ler ==="
ros2 topic list | grep -E "(scan|imu|rf2o|odom)" | head -10
echo ""
echo "=== /scan_raw Hz ==="
timeout 6 ros2 topic hz /scan_raw 2>&1 | grep "average rate" | head -1 || echo "✗ Yayınlanmıyor"
echo ""
echo "=== /scan Hz ==="
timeout 6 ros2 topic hz /scan 2>&1 | grep "average rate" | head -1 || echo "✗ Yayınlanmıyor (scan_preprocessor çalışmıyor olabilir)"





