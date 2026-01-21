#!/bin/bash
# ODOMETRY DERİN ANALİZ SCRIPTİ

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[0;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

echo -e "${BLUE}==========================================${NC}"
echo -e "${BLUE}ODOMETRY DERİN ANALİZ${NC}"
echo -e "${BLUE}==========================================${NC}"
echo ""

cd ~/px4_lidar_slam_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# 1. TÜM TOPIC'LERİ LİSTELE
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo -e "${YELLOW}1. TÜM TOPIC'LER${NC}"
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo ""
ros2 topic list | grep -E "scan|rf2o|imu|odom|map|tf" | sort
echo ""

# 2. /scan TOPIC DETAYLI ANALİZ
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo -e "${YELLOW}2. /scan TOPIC ANALİZİ${NC}"
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo ""

if timeout 3 ros2 topic hz /scan 2>&1 | grep -q "average rate"; then
    echo -e "${GREEN}✅ /scan YAYINLANIYOR!${NC}"
    timeout 3 ros2 topic hz /scan 2>&1 | grep "average rate"
    echo ""
    echo "📊 /scan Topic Info:"
    ros2 topic info /scan
    echo ""
    echo "📊 /scan Mesaj Örneği (ilk 30 satır):"
    timeout 2 ros2 topic echo /scan -n 1 2>&1 | head -30
else
    echo -e "${RED}❌ /scan YAYINLANMIYOR!${NC}"
    echo ""
    echo "🔍 YDLIDAR Driver Kontrolü:"
    YDLIDAR_PID=$(pgrep -f ydlidar_ros2_driver_node)
    if [ -n "$YDLIDAR_PID" ]; then
        echo -e "   ${GREEN}✅ YDLIDAR driver çalışıyor (PID: $YDLIDAR_PID)${NC}"
        ps aux | grep ydlidar_ros2_driver_node | grep -v grep
    else
        echo -e "   ${RED}❌ YDLIDAR driver çalışmıyor!${NC}"
    fi
fi
echo ""

# 3. RF2O SUBSCRIBE KONTROLÜ
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo -e "${YELLOW}3. RF2O SUBSCRIBE KONTROLÜ${NC}"
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo ""

RF2O_PID=$(pgrep -f rf2o_laser_odometry)
if [ -n "$RF2O_PID" ]; then
    echo -e "${GREEN}✅ RF2O node çalışıyor (PID: $RF2O_PID)${NC}"
    echo ""
    echo "📊 RF2O Parametreleri:"
    ros2 param list /rf2o_laser_odometry 2>/dev/null | grep -E "laser_scan_topic|odom_topic|publish_tf" || echo "   ❌ Parametreler alınamadı!"
    echo ""
    echo "📊 RF2O Topic Subscriptions:"
    ros2 node info /rf2o_laser_odometry 2>/dev/null | grep -A 5 "Subscribers:" || echo "   ❌ Node info alınamadı!"
    echo ""
    echo "📊 RF2O Topic Publications:"
    ros2 node info /rf2o_laser_odometry 2>/dev/null | grep -A 5 "Publishers:" || echo "   ❌ Node info alınamadı!"
else
    echo -e "${RED}❌ RF2O node çalışmıyor!${NC}"
fi
echo ""

# 4. RF2O ODOMETRY KONTROLÜ
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo -e "${YELLOW}4. RF2O ODOMETRY KONTROLÜ${NC}"
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo ""

if timeout 3 ros2 topic hz /rf2o/odom 2>&1 | grep -q "average rate"; then
    echo -e "${GREEN}✅ /rf2o/odom YAYINLANIYOR!${NC}"
    timeout 3 ros2 topic hz /rf2o/odom 2>&1 | grep "average rate"
    echo ""
    echo "📊 /rf2o/odom Mesaj Örneği:"
    timeout 2 ros2 topic echo /rf2o/odom -n 1 2>&1 | head -40
else
    echo -e "${RED}❌ /rf2o/odom YAYINLANMIYOR!${NC}"
    echo ""
    echo "🔍 Olası Nedenler:"
    echo "   1. RF2O scan almıyor (Waiting for laser_scans...)"
    echo "   2. RF2O yanlış topic'e subscribe oluyor"
    echo "   3. RF2O config dosyası yüklenmemiş"
fi
echo ""

# 5. COVARIANCE FIXER KONTROLÜ
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo -e "${YELLOW}5. COVARIANCE FIXER KONTROLÜ${NC}"
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo ""

COV_PID=$(pgrep -f cov_fixer)
if [ -n "$COV_PID" ]; then
    echo -e "${GREEN}✅ Covariance fixer çalışıyor (PID: $COV_PID)${NC}"
else
    echo -e "${RED}❌ Covariance fixer çalışmıyor!${NC}"
fi

if timeout 3 ros2 topic hz /rf2o/odom_cov 2>&1 | grep -q "average rate"; then
    echo -e "${GREEN}✅ /rf2o/odom_cov YAYINLANIYOR!${NC}"
    timeout 3 ros2 topic hz /rf2o/odom_cov 2>&1 | grep "average rate"
else
    echo -e "${RED}❌ /rf2o/odom_cov YAYINLANMIYOR!${NC}"
fi

if timeout 3 ros2 topic hz /imu/data_cov 2>&1 | grep -q "average rate"; then
    echo -e "${GREEN}✅ /imu/data_cov YAYINLANIYOR!${NC}"
    timeout 3 ros2 topic hz /imu/data_cov 2>&1 | grep "average rate"
else
    echo -e "${RED}❌ /imu/data_cov YAYINLANMIYOR!${NC}"
fi
echo ""

# 6. EKF KONTROLÜ
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo -e "${YELLOW}6. EKF KONTROLÜ${NC}"
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo ""

EKF_PID=$(pgrep -f ekf_filter_node)
if [ -n "$EKF_PID" ]; then
    echo -e "${GREEN}✅ EKF node çalışıyor (PID: $EKF_PID)${NC}"
    echo ""
    echo "📊 EKF Parametreleri:"
    ros2 param list /ekf_filter_node 2>/dev/null | grep -E "odom0|imu0|publish_tf" | head -10 || echo "   ❌ Parametreler alınamadı!"
    echo ""
    echo "📊 EKF Topic Subscriptions:"
    ros2 node info /ekf_filter_node 2>/dev/null | grep -A 10 "Subscribers:" || echo "   ❌ Node info alınamadı!"
else
    echo -e "${RED}❌ EKF node çalışmıyor!${NC}"
fi

if timeout 3 ros2 topic hz /odometry/filtered 2>&1 | grep -q "average rate"; then
    echo -e "${GREEN}✅ /odometry/filtered YAYINLANIYOR!${NC}"
    timeout 3 ros2 topic hz /odometry/filtered 2>&1 | grep "average rate"
else
    echo -e "${RED}❌ /odometry/filtered YAYINLANMIYOR!${NC}"
fi
echo ""

# 7. TF TREE ANALİZİ
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo -e "${YELLOW}7. TF TREE ANALİZİ${NC}"
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo ""

echo "📊 TF Frames:"
timeout 2 ros2 run tf2_ros tf2_echo map base_link 2>&1 | head -5 || echo "   ❌ map -> base_link TF yok!"
echo ""

echo "📊 odom -> base_link TF:"
if timeout 2 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -q "At time"; then
    echo -e "${GREEN}✅ odom -> base_link TF MEVCUT!${NC}"
    timeout 2 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | head -10
else
    echo -e "${RED}❌ odom -> base_link TF YOK!${NC}"
fi
echo ""

echo "📊 map -> odom TF:"
if timeout 2 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -q "At time"; then
    echo -e "${GREEN}✅ map -> odom TF MEVCUT!${NC}"
    timeout 2 ros2 run tf2_ros tf2_echo map odom 2>&1 | head -10
else
    echo -e "${RED}❌ map -> odom TF YOK!${NC}"
fi
echo ""

echo "📊 base_link -> laser_frame TF:"
if timeout 2 ros2 run tf2_ros tf2_echo base_link laser_frame 2>&1 | grep -q "At time"; then
    echo -e "${GREEN}✅ base_link -> laser_frame TF MEVCUT!${NC}"
else
    echo -e "${RED}❌ base_link -> laser_frame TF YOK!${NC}"
fi
echo ""

# 8. TIMESTAMP ANALİZİ
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo -e "${YELLOW}8. TIMESTAMP ANALİZİ${NC}"
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo ""

echo "📊 /scan Timestamp:"
SCAN_TIME=$(timeout 2 ros2 topic echo /scan -n 1 2>&1 | grep -E "sec:|nanosec:" | head -2)
if [ -n "$SCAN_TIME" ]; then
    echo "$SCAN_TIME"
else
    echo "   ❌ /scan timestamp alınamadı!"
fi
echo ""

echo "📊 System Time:"
date +%s.%N
echo ""

# 9. SLAM TOOLBOX KONTROLÜ
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo -e "${YELLOW}9. SLAM TOOLBOX KONTROLÜ${NC}"
echo -e "${YELLOW}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
echo ""

SLAM_PID=$(pgrep -f slam_toolbox)
if [ -n "$SLAM_PID" ]; then
    echo -e "${GREEN}✅ SLAM Toolbox çalışıyor (PID: $SLAM_PID)${NC}"
    echo ""
    echo "📊 SLAM Toolbox Parametreleri:"
    ros2 param list /slam_toolbox 2>/dev/null | grep -E "odom_frame|base_frame|scan_topic" || echo "   ❌ Parametreler alınamadı!"
else
    echo -e "${RED}❌ SLAM Toolbox çalışmıyor!${NC}"
fi

if timeout 3 ros2 topic hz /map 2>&1 | grep -q "average rate"; then
    echo -e "${GREEN}✅ /map YAYINLANIYOR!${NC}"
    timeout 3 ros2 topic hz /map 2>&1 | grep "average rate"
else
    echo -e "${RED}❌ /map YAYINLANMIYOR!${NC}"
fi
echo ""

# 10. ÖZET VE ÇÖZÜM ÖNERİLERİ
echo -e "${BLUE}==========================================${NC}"
echo -e "${BLUE}ÖZET VE ÇÖZÜM ÖNERİLERİ${NC}"
echo -e "${BLUE}==========================================${NC}"
echo ""

# Sorun tespiti
ISSUES=0

if ! timeout 3 ros2 topic hz /scan 2>&1 | grep -q "average rate"; then
    echo -e "${RED}❌ SORUN 1: /scan yayınlanmıyor${NC}"
    echo "   → YDLIDAR driver çalışmıyor veya lidar ile iletişim kuramıyor"
    ISSUES=$((ISSUES + 1))
fi

if ! timeout 3 ros2 topic hz /rf2o/odom 2>&1 | grep -q "average rate"; then
    echo -e "${RED}❌ SORUN 2: /rf2o/odom yayınlanmıyor${NC}"
    echo "   → RF2O scan almıyor (Waiting for laser_scans...)"
    echo "   → RF2O yanlış topic'e subscribe oluyor olabilir"
    ISSUES=$((ISSUES + 1))
fi

if ! timeout 3 ros2 topic hz /rf2o/odom_cov 2>&1 | grep -q "average rate"; then
    echo -e "${RED}❌ SORUN 3: /rf2o/odom_cov yayınlanmıyor${NC}"
    echo "   → Covariance fixer çalışmıyor veya RF2O odometry gelmiyor"
    ISSUES=$((ISSUES + 1))
fi

if ! timeout 3 ros2 topic hz /odometry/filtered 2>&1 | grep -q "average rate"; then
    echo -e "${RED}❌ SORUN 4: /odometry/filtered yayınlanmıyor${NC}"
    echo "   → EKF çalışmıyor veya input gelmiyor"
    ISSUES=$((ISSUES + 1))
fi

if ! timeout 2 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -q "At time"; then
    echo -e "${RED}❌ SORUN 5: odom -> base_link TF yok${NC}"
    echo "   → EKF TF yayınlamıyor (odometry gelmediği için)"
    ISSUES=$((ISSUES + 1))
fi

if ! timeout 3 ros2 topic hz /map 2>&1 | grep -q "average rate"; then
    echo -e "${RED}❌ SORUN 6: /map yayınlanmıyor${NC}"
    echo "   → SLAM Toolbox map üretemiyor (scan veya odometry gelmediği için)"
    ISSUES=$((ISSUES + 1))
fi

if [ $ISSUES -eq 0 ]; then
    echo -e "${GREEN}✅ TÜM SİSTEM ÇALIŞIYOR!${NC}"
else
    echo ""
    echo -e "${YELLOW}🔧 ÇÖZÜM ADIMLARI:${NC}"
    echo ""
    echo "1. RF2O Config Kontrolü:"
    echo "   cat ~/px4_lidar_slam_ws/src/enelsis_bringup/config/rf2o.yaml"
    echo ""
    echo "2. RF2O Launch Kontrolü:"
    echo "   grep -A 10 'rf2o' ~/px4_lidar_slam_ws/src/enelsis_bringup/launch/full_mapping.launch.py"
    echo ""
    echo "3. RF2O Node Info:"
    echo "   ros2 node info /rf2o_laser_odometry"
    echo ""
    echo "4. RF2O Parametreleri:"
    echo "   ros2 param list /rf2o_laser_odometry"
    echo "   ros2 param get /rf2o_laser_odometry laser_scan_topic"
    echo ""
    echo "5. Sistemi Yeniden Başlat:"
    echo "   bash ~/px4_lidar_slam_ws/temizle_ve_baslat.sh"
fi
echo ""

