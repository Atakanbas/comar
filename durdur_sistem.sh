#!/bin/bash
# MicroXRCEAgent, ROS2 Launch ve TÜM Node'ları Durdurma Scripti
# AGRESİF: Tüm process'leri -9 ile öldürür

# Renkli çıktılar için
YELLOW='\033[0;33m'
GREEN='\033[0;32m'
RED='\033[0;31m'
NC='\033[0m' # No Color

echo "=========================================="
echo "🛑 SİSTEM DURDURULUYOR (AGRESİF MOD)"
echo "=========================================="
echo ""

# Tüm ROS2 node'larını agresif şekilde durdur
echo -e "${YELLOW}[1/5] ROS2 node'ları durduruluyor...${NC}"
pkill -9 -f "ros2 launch" 2>/dev/null || true
pkill -9 -f "slam_toolbox" 2>/dev/null || true
pkill -9 -f "ekf_filter_node" 2>/dev/null || true
pkill -9 -f "rf2o_laser_odometry" 2>/dev/null || true
pkill -9 -f "px4_to_imu_bridge" 2>/dev/null || true
pkill -9 -f "px4_to_obstacle_bridge" 2>/dev/null || true
pkill -9 -f "ydlidar_ros2_driver_node" 2>/dev/null || true
pkill -9 -f "robot_state_publisher" 2>/dev/null || true
pkill -9 -f "rviz2" 2>/dev/null || true
pkill -9 -f "cov_fixer" 2>/dev/null || true
pkill -9 -f "px4_obstacle_publisher" 2>/dev/null || true
pkill -9 -f "ros2" 2>/dev/null || true
sleep 2
echo -e "${GREEN}✓ ROS2 node'ları durduruldu${NC}"
echo ""

# MicroXRCEAgent process'lerini öldür
echo -e "${YELLOW}[2/5] MicroXRCEAgent process'leri durduruluyor...${NC}"
sudo pkill -9 -f "MicroXRCEAgent" 2>/dev/null || true
sudo killall -9 MicroXRCEAgent 2>/dev/null || true
sleep 1
echo -e "${GREEN}✓ MicroXRCEAgent durduruldu${NC}"
echo ""

# Port'ları temizle
echo -e "${YELLOW}[3/5] Port'lar temizleniyor...${NC}"
sudo fuser -k /dev/ydlidar_g2 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sudo fuser -k /dev/ttyUSB2 2>/dev/null || true
sudo fuser -k /dev/ttyUSB0 2>/dev/null || true
sleep 1
echo -e "${GREEN}✓ Port'lar temizlendi${NC}"
echo ""

# Kalan process'leri kontrol et
echo -e "${YELLOW}[4/5] Kalan process'ler kontrol ediliyor...${NC}"
REMAINING=$(ps aux | grep -E "ros2|slam|ekf|rf2o|ydlidar|MicroXRCE" | grep -v grep | wc -l)
if [ "$REMAINING" -gt 0 ]; then
    echo -e "${RED}⚠️  Hala $REMAINING process kaldı, tekrar temizleniyor...${NC}"
    pkill -9 -f "ros2" 2>/dev/null || true
    sudo killall -9 MicroXRCEAgent 2>/dev/null || true
    sleep 1
    REMAINING2=$(ps aux | grep -E "ros2|slam|ekf|rf2o|ydlidar|MicroXRCE" | grep -v grep | wc -l)
    if [ "$REMAINING2" -gt 0 ]; then
        echo -e "${RED}⚠️  Hala $REMAINING2 process kaldı!${NC}"
    else
        echo -e "${GREEN}✓ Tüm process'ler temizlendi${NC}"
    fi
else
    echo -e "${GREEN}✓ Tüm process'ler temizlendi${NC}"
fi
echo ""

# Son kontrol
echo -e "${YELLOW}[5/5] Son kontrol...${NC}"
sleep 1
FINAL=$(ps aux | grep -E "ros2|slam|ekf|rf2o|ydlidar|MicroXRCE" | grep -v grep | wc -l)
if [ "$FINAL" -eq 0 ]; then
    echo -e "${GREEN}✅ Sistem tamamen durduruldu!${NC}"
else
    echo -e "${RED}⚠️  Hala $FINAL process çalışıyor olabilir${NC}"
    echo "   Manuel kontrol: ps aux | grep -E 'ros2|slam|ekf|rf2o|ydlidar|MicroXRCE'"
fi
echo "=========================================="
