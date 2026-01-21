#!/bin/bash
# Map Drift Fix - Test ve Doğrulama Scripti
# Robot yerinde döndüğünde map sabit kalmalı, scan map'e oturmalı

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"

echo "=========================================="
echo "MAP DRIFT FIX - TEST VE DOĞRULAMA"
echo "=========================================="
echo ""

# B1) Frame'ler var mı?
echo "[B1] Transform Kontrolü..."
echo ""

echo "map -> odom:"
if timeout 2 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -q "At time"; then
    echo "✓ OK - SLAM Toolbox yayınlıyor"
else
    echo "✗ EKSİK - SLAM Toolbox çalışmıyor olabilir"
fi

echo ""
echo "odom -> base_link:"
if timeout 2 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -q "At time"; then
    echo "✓ OK - EKF yayınlıyor"
else
    echo "✗ EKSİK - EKF çalışmıyor olabilir"
fi

echo ""
echo "base_link -> laser_frame:"
if timeout 2 ros2 run tf2_ros tf2_echo base_link laser_frame 2>&1 | grep -q "At time"; then
    echo "✓ OK - robot_state_publisher yayınlıyor (SABİT olmalı)"
    TRANSFORM=$(timeout 2 ros2 run tf2_ros tf2_echo base_link laser_frame 2>&1 | grep -A5 "At time" | head -10)
    echo "   Transform: $TRANSFORM"
else
    echo "✗ EKSİK - robot_state_publisher çalışmıyor olabilir"
fi

# B2) TF'de çift publisher var mı?
echo ""
echo "[B2] TF Çift Publisher Kontrolü..."
echo "   TF tree görselleştiriliyor..."
ros2 run tf2_tools view_frames 2>&1 | tail -5
if [ -f frames.pdf ]; then
    echo "✓ frames.pdf oluşturuldu"
    echo "   NOT: PDF'de odom->base_link veya map->odom için birden fazla authority var mı kontrol et!"
else
    echo "⚠️  frames.pdf oluşturulamadı"
fi

# C1) /scan timestamp kontrol
echo ""
echo "[C1] /scan Timestamp Kontrolü..."
SCAN_STAMP=$(timeout 3 ros2 topic echo -n 1 /scan 2>&1 | grep -A2 "stamp:" | head -5)
if echo "$SCAN_STAMP" | grep -q "sec:" && ! echo "$SCAN_STAMP" | grep -q "sec: 0"; then
    echo "✓ Timestamp var ve 0 değil"
    echo "   $SCAN_STAMP"
else
    echo "✗ HATA: Timestamp 0 veya eksik!"
    echo "   $SCAN_STAMP"
fi

# C2) use_sim_time tutarlı mı?
echo ""
echo "[C2] use_sim_time Tutarlılık Kontrolü..."
SLAM_SIM_TIME=$(ros2 param get /slam_toolbox use_sim_time 2>&1 | grep "value:" | awk '{print $2}' || echo "unknown")
EKF_SIM_TIME=$(ros2 param get /ekf_filter_node use_sim_time 2>&1 | grep "value:" | awk '{print $2}' || echo "unknown")
LIDAR_SIM_TIME=$(ros2 param get /ydlidar_ros2_driver_node use_sim_time 2>&1 | grep "value:" | awk '{print $2}' || echo "unknown")

echo "   slam_toolbox: $SLAM_SIM_TIME"
echo "   ekf_filter_node: $EKF_SIM_TIME"
echo "   ydlidar_ros2_driver_node: $LIDAR_SIM_TIME"

if [ "$SLAM_SIM_TIME" = "$EKF_SIM_TIME" ] && [ "$EKF_SIM_TIME" = "$LIDAR_SIM_TIME" ] && [ "$SLAM_SIM_TIME" != "unknown" ]; then
    echo "✓ Tüm node'lar tutarlı (hepsi: $SLAM_SIM_TIME)"
else
    echo "⚠️  UYARI: use_sim_time tutarsız! Hepsi aynı olmalı (genelde false)"
fi

# D1) IMU gyro eksen kontrolü
echo ""
echo "[D1] IMU Gyro Eksen Kontrolü..."
echo "   Robotu saat yönünün tersine (CCW) döndürürken şu komutu çalıştır:"
echo "   ros2 topic echo /imu/data_cov --once | grep angular_velocity -A3"
echo ""
echo "   Beklenti: CCW dönüşte angular_velocity.z POZİTİF olmalı"
echo "   Eğer NEGATİF ise: PX4 IMU bridge eksen dönüşümü yanlış!"

# E1) Yerinde dönüş testi
echo ""
echo "[E1] Yerinde Dönüş Testi (YAW DRIFT)"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "Robotu yerinde döndürürken şu komutu çalıştır:"
echo "  ros2 run tf2_ros tf2_echo odom base_link"
echo ""
echo "Beklenen davranış:"
echo "  - Yaw (z rotation) akıcı artmalı/azalmalı"
echo "  - X, Y neredeyse sabit kalmalı (0.0 civarı, çok az oynamalı)"
echo "  - Eğer X, Y çok zıplıyorsa: EKF/IMU yaw bozuk veya timestamp sorunu var!"

# G) Harita sabit mi?
echo ""
echo "[G] Harita Sabitlik Kontrolü"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "RViz'de kontrol et:"
echo "  1. Map display açık mı? (Add → Map → Topic: /map)"
echo "  2. Robot yerinde döndürülürken:"
echo "     - Map (occupancy) SABİT kalmalı ✓"
echo "     - Robot model DÖNMELİ ✓"
echo "     - LaserScan noktaları duvarlara OTURMALI (saçak/starburst minimal) ✓"
echo ""
echo "Map frame_id kontrolü:"
MAP_FRAME=$(timeout 3 ros2 topic echo -n 1 /map 2>&1 | grep "frame_id:" | head -1)
if echo "$MAP_FRAME" | grep -q "map"; then
    echo "✓ Map frame_id doğru: $MAP_FRAME"
else
    echo "✗ HATA: Map frame_id yanlış: $MAP_FRAME (map olmalı!)"
fi

echo ""
echo "=========================================="
echo "Test tamamlandı"
echo "=========================================="
echo ""
echo "Yapılan Düzeltmeler:"
echo "  1. ✓ PX4 IMU Bridge: FRD → FLU eksen dönüşümü eklendi (y=-y, z=-z)"
echo "  2. ✓ SLAM Toolbox: transform_timeout ve tf_buffer_duration eklendi"
echo "  3. ✓ RViz: LaserScan ayarları optimize edildi (Decay Time: 0.1, Size: 0.02)"
echo ""
echo "Sonraki Adımlar:"
echo "  1. Sistemi başlat: bash baslat_sistem.sh"
echo "  2. Robotu yerinde döndür"
echo "  3. RViz'de map sabit mi kontrol et"
echo "  4. Yaw drift testi yap: ros2 run tf2_ros tf2_echo odom base_link"
