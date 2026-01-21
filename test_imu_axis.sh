#!/bin/bash
# IMU Eksen Test Script
# Robotu sağa-sola çevirirken angular_velocity değerlerini gösterir

echo "=========================================="
echo "IMU EKSEN TEST"
echo "=========================================="
echo ""
echo "Robotu YAVAŞÇA sağa-sola çevir (yaw ekseni)"
echo "5 saniye sonra ölçümler gösterilecek..."
echo ""

sleep 5

echo "=== IMU Angular Velocity (3 ölçüm) ==="
for i in {1..3}; do
    echo ""
    echo "--- Ölçüm $i ---"
    timeout 2 ros2 topic echo /imu/data_cov --once 2>&1 | grep -A 3 "angular_velocity:" | head -4
    sleep 1
done

echo ""
echo "=========================================="
echo "BEKLENEN SONUÇ:"
echo "  - angular_velocity.z değişmeli (ör. 0.2, 0.6, -0.4 rad/s)"
echo "  - angular_velocity.x ve y küçük kalmalı (~0)"
echo ""
echo "EĞER:"
echo "  - angular_velocity.z ~0 ama x/y değişiyorsa → IMU ekseni yanlış"
echo "  - angular_velocity.z değişiyorsa → IMU ekseni DOĞRU ✓"
echo "=========================================="
