#!/bin/bash
# MAP HIZLI ÇÖZÜM SCRIPTİ

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[0;33m'
NC='\033[0m' # No Color

echo -e "${YELLOW}==========================================${NC}"
echo -e "${YELLOW}MAP HIZLI ÇÖZÜM SCRIPTİ${NC}"
echo -e "${YELLOW}==========================================${NC}"
echo ""

cd ~/px4_lidar_slam_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# 1. Tüm topic'leri listele
echo -e "${YELLOW}🔍 1. TÜM TOPIC'LER:${NC}"
echo -e "${YELLOW}----------------------------------------${NC}"
ros2 topic list | grep -E "scan|rf2o|imu|odom|map|tf" | head -20
echo ""

# 2. /scan kontrolü
echo -e "${YELLOW}🔍 2. SCAN KONTROLÜ:${NC}"
echo -e "${YELLOW}----------------------------------------${NC}"
if timeout 2 ros2 topic hz /scan 2>&1 | grep -q "average rate"; then
    echo -e "   ${GREEN}✅ /scan YAYINLANIYOR!${NC}"
    timeout 2 ros2 topic hz /scan 2>&1 | grep "average rate"
else
    echo -e "   ${RED}❌ /scan YAYINLANMIYOR!${NC}"
fi
echo ""

# 3. RF2O kontrolü
echo -e "${YELLOW}🔍 3. RF2O ODOM KONTROLÜ:${NC}"
echo -e "${YELLOW}----------------------------------------${NC}"
if timeout 2 ros2 topic hz /rf2o/odom 2>&1 | grep -q "average rate"; then
    echo -e "   ${GREEN}✅ /rf2o/odom YAYINLANIYOR!${NC}"
    timeout 2 ros2 topic hz /rf2o/odom 2>&1 | grep "average rate"
else
    echo -e "   ${RED}❌ /rf2o/odom YAYINLANMIYOR!${NC}"
fi
echo ""

# 4. Covariance fixer kontrolü
echo -e "${YELLOW}🔍 4. COVARIANCE FIXER KONTROLÜ:${NC}"
echo -e "${YELLOW}----------------------------------------${NC}"
if timeout 2 ros2 topic hz /rf2o/odom_cov 2>&1 | grep -q "average rate"; then
    echo -e "   ${GREEN}✅ /rf2o/odom_cov YAYINLANIYOR!${NC}"
    timeout 2 ros2 topic hz /rf2o/odom_cov 2>&1 | grep "average rate"
else
    echo -e "   ${RED}❌ /rf2o/odom_cov YAYINLANMIYOR!${NC}"
fi

if timeout 2 ros2 topic hz /imu/data_cov 2>&1 | grep -q "average rate"; then
    echo -e "   ${GREEN}✅ /imu/data_cov YAYINLANIYOR!${NC}"
    timeout 2 ros2 topic hz /imu/data_cov 2>&1 | grep "average rate"
else
    echo -e "   ${RED}❌ /imu/data_cov YAYINLANMIYOR!${NC}"
fi
echo ""

# 5. EKF filtered odometry kontrolü
echo -e "${YELLOW}🔍 5. EKF FILTERED ODOMETRY KONTROLÜ:${NC}"
echo -e "${YELLOW}----------------------------------------${NC}"
if timeout 2 ros2 topic hz /odometry/filtered 2>&1 | grep -q "average rate"; then
    echo -e "   ${GREEN}✅ /odometry/filtered YAYINLANIYOR!${NC}"
    timeout 2 ros2 topic hz /odometry/filtered 2>&1 | grep "average rate"
else
    echo -e "   ${RED}❌ /odometry/filtered YAYINLANMIYOR!${NC}"
fi
echo ""

# 6. TF kontrolü
echo -e "${YELLOW}🔍 6. TF KONTROLÜ:${NC}"
echo -e "${YELLOW}----------------------------------------${NC}"
if timeout 1 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -q "At time"; then
    echo -e "   ${GREEN}✅ odom -> base_link TF MEVCUT!${NC}"
    timeout 1 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | head -5
else
    echo -e "   ${RED}❌ odom -> base_link TF YOK!${NC}"
fi

if timeout 1 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -q "At time"; then
    echo -e "   ${GREEN}✅ map -> odom TF MEVCUT!${NC}"
    timeout 1 ros2 run tf2_ros tf2_echo map odom 2>&1 | head -5
else
    echo -e "   ${RED}❌ map -> odom TF YOK!${NC}"
fi
echo ""

# 7. Map kontrolü
echo -e "${YELLOW}🔍 7. MAP KONTROLÜ:${NC}"
echo -e "${YELLOW}----------------------------------------${NC}"
if timeout 2 ros2 topic hz /map 2>&1 | grep -q "average rate"; then
    echo -e "   ${GREEN}✅ /map YAYINLANIYOR!${NC}"
    timeout 2 ros2 topic hz /map 2>&1 | grep "average rate"
else
    echo -e "   ${RED}❌ /map YAYINLANMIYOR!${NC}"
fi
echo ""

# 8. Node listesi
echo -e "${YELLOW}🔍 8. ÇALIŞAN NODE'LAR:${NC}"
echo -e "${YELLOW}----------------------------------------${NC}"
ros2 node list | grep -E "rf2o|ekf|slam|cov|imu|ydlidar" || echo "   ❌ İlgili node'lar bulunamadı!"
echo ""

echo -e "${YELLOW}==========================================${NC}"
echo -e "${YELLOW}ÖZET:${NC}"
echo -e "${YELLOW}==========================================${NC}"
echo ""

# Sorun tespiti
if ! timeout 2 ros2 topic hz /scan 2>&1 | grep -q "average rate"; then
    echo -e "${RED}❌ SORUN: /scan yayınlanmıyor${NC}"
    echo -e "${RED}   → YDLIDAR driver çalışmıyor veya lidar ile iletişim kuramıyor${NC}"
elif ! timeout 2 ros2 topic hz /rf2o/odom 2>&1 | grep -q "average rate"; then
    echo -e "${RED}❌ SORUN: /rf2o/odom yayınlanmıyor${NC}"
    echo -e "${RED}   → RF2O scan beklemiyor veya config sorunu var${NC}"
elif ! timeout 2 ros2 topic hz /rf2o/odom_cov 2>&1 | grep -q "average rate"; then
    echo -e "${RED}❌ SORUN: /rf2o/odom_cov yayınlanmıyor${NC}"
    echo -e "${RED}   → Covariance fixer çalışmıyor${NC}"
elif ! timeout 2 ros2 topic hz /odometry/filtered 2>&1 | grep -q "average rate"; then
    echo -e "${RED}❌ SORUN: /odometry/filtered yayınlanmıyor${NC}"
    echo -e "${RED}   → EKF çalışmıyor veya input gelmiyor${NC}"
elif ! timeout 1 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -q "At time"; then
    echo -e "${RED}❌ SORUN: odom -> base_link TF yok${NC}"
    echo -e "${RED}   → EKF TF yayınlamıyor${NC}"
elif ! timeout 2 ros2 topic hz /map 2>&1 | grep -q "average rate"; then
    echo -e "${RED}❌ SORUN: /map yayınlanmıyor${NC}"
    echo -e "${RED}   → SLAM Toolbox map üretemiyor (scan veya odometry gelmiyor)${NC}"
else
    echo -e "${GREEN}✅ TÜM SİSTEM ÇALIŞIYOR!${NC}"
fi
echo ""

echo -e "${YELLOW}ÇÖZÜM ADIMLARI:${NC}"
echo -e "1. Sistemi yeniden başlatın: ${GREEN}bash ~/px4_lidar_slam_ws/temizle_ve_baslat.sh${NC}"
echo -e "2. Bu script'i tekrar çalıştırın: ${GREEN}bash ~/px4_lidar_slam_ws/map_hizli_cozum.sh${NC}"
echo -e "3. SLAM Toolbox log'larını kontrol edin (minimum travel thresholds düşürüldü)"
echo ""

