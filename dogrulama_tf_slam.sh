#!/bin/bash
# TF ve SLAM Doğrulama Scripti
# Bu script tüm TF zincirini ve SLAM/EKF konfiglerini doğrular

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash" 2>/dev/null || true

echo "=========================================="
echo "TF ve SLAM Doğrulama Scripti"
echo "=========================================="
echo ""

# Renk kodları
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Hata sayacı
ERRORS=0

# ============================================
# 1. TF ZİNCİRİ KONTROLÜ
# ============================================
echo "[1/6] TF Zinciri Kontrolü..."
echo ""

# map → odom
echo "  map → odom:"
if timeout 3 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -q "At time"; then
    echo -e "  ${GREEN}✓ map → odom TF var${NC}"
    TIMESTAMP=$(timeout 2 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep "At time" | head -1 | awk '{print $3}')
    echo "    Timestamp: $TIMESTAMP"
else
    echo -e "  ${RED}✗ map → odom TF YOK${NC}"
    echo "    Beklenen: slam_toolbox yayınlamalı (publish_tf: true)"
    ((ERRORS++))
fi

# odom → base_link
echo ""
echo "  odom → base_link:"
if timeout 3 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -q "At time"; then
    echo -e "  ${GREEN}✓ odom → base_link TF var${NC}"
    TIMESTAMP=$(timeout 2 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep "At time" | head -1 | awk '{print $3}')
    echo "    Timestamp: $TIMESTAMP"
else
    echo -e "  ${RED}✗ odom → base_link TF YOK${NC}"
    echo "    Beklenen: EKF yayınlamalı (publish_tf: true)"
    ((ERRORS++))
fi

# base_link → laser_frame
echo ""
echo "  base_link → laser_frame:"
if timeout 3 ros2 run tf2_ros tf2_echo base_link laser_frame 2>&1 | grep -q "At time"; then
    echo -e "  ${GREEN}✓ base_link → laser_frame TF var${NC}"
    TIMESTAMP=$(timeout 2 ros2 run tf2_ros tf2_echo base_link laser_frame 2>&1 | grep "At time" | head -1 | awk '{print $3}')
    echo "    Timestamp: $TIMESTAMP"
else
    echo -e "  ${RED}✗ base_link → laser_frame TF YOK${NC}"
    echo "    Beklenen: static TF publisher (robot_state_publisher)"
    ((ERRORS++))
fi

# ============================================
# 2. TOPIC FREKANSLARI
# ============================================
echo ""
echo "[2/6] Topic Frekansları..."
echo ""

# /scan
echo "  /scan:"
FREQ=$(timeout 5 ros2 topic hz /scan 2>&1 | grep "average rate" | awk '{print $3}' || echo "0")
if [ "$FREQ" != "0" ] && [ $(echo "$FREQ > 5.0" | bc 2>/dev/null || echo "0") -eq 1 ]; then
    echo -e "  ${GREEN}✓ /scan: ~${FREQ} Hz${NC}"
else
    echo -e "  ${YELLOW}⚠ /scan: ${FREQ} Hz (beklenen: >5 Hz)${NC}"
fi

# /map
echo ""
echo "  /map:"
FREQ=$(timeout 5 ros2 topic hz /map 2>&1 | grep "average rate" | awk '{print $3}' || echo "0")
if [ "$FREQ" != "0" ] && [ $(echo "$FREQ > 0.1" | bc 2>/dev/null || echo "0") -eq 1 ]; then
    echo -e "  ${GREEN}✓ /map: ~${FREQ} Hz${NC}"
else
    echo -e "  ${YELLOW}⚠ /map: ${FREQ} Hz (beklenen: >0.1 Hz)${NC}"
fi

# /tf
echo ""
echo "  /tf:"
FREQ=$(timeout 5 ros2 topic hz /tf 2>&1 | grep "average rate" | awk '{print $3}' || echo "0")
if [ "$FREQ" != "0" ] && [ $(echo "$FREQ > 10.0" | bc 2>/dev/null || echo "0") -eq 1 ]; then
    echo -e "  ${GREEN}✓ /tf: ~${FREQ} Hz${NC}"
else
    echo -e "  ${YELLOW}⚠ /tf: ${FREQ} Hz (beklenen: >10 Hz)${NC}"
fi

# /odometry/filtered
echo ""
echo "  /odometry/filtered:"
FREQ=$(timeout 5 ros2 topic hz /odometry/filtered 2>&1 | grep "average rate" | awk '{print $3}' || echo "0")
if [ "$FREQ" != "0" ] && [ $(echo "$FREQ > 10.0" | bc 2>/dev/null || echo "0") -eq 1 ]; then
    echo -e "  ${GREEN}✓ /odometry/filtered: ~${FREQ} Hz${NC}"
else
    echo -e "  ${YELLOW}⚠ /odometry/filtered: ${FREQ} Hz (beklenen: >10 Hz)${NC}"
fi

# ============================================
# 3. FRAME_ID KONTROLÜ
# ============================================
echo ""
echo "[3/6] Frame ID Kontrolü..."
echo ""

# /scan frame_id
echo "  /scan.frame_id:"
FRAME_ID=$(timeout 3 ros2 topic echo -n 1 /scan 2>&1 | grep "frame_id:" | head -1 | awk '{print $2}' | tr -d '"' || echo "")
if [ "$FRAME_ID" = "laser_frame" ]; then
    echo -e "  ${GREEN}✓ /scan.frame_id = laser_frame${NC}"
elif [ -z "$FRAME_ID" ]; then
    echo -e "  ${RED}✗ /scan.frame_id bulunamadı${NC}"
    ((ERRORS++))
else
    echo -e "  ${YELLOW}⚠ /scan.frame_id = ${FRAME_ID} (beklenen: laser_frame)${NC}"
fi

# /map frame_id
echo ""
echo "  /map.frame_id:"
FRAME_ID=$(timeout 3 ros2 topic echo -n 1 /map 2>&1 | grep "frame_id:" | head -1 | awk '{print $2}' | tr -d '"' || echo "")
if [ "$FRAME_ID" = "map" ]; then
    echo -e "  ${GREEN}✓ /map.frame_id = map${NC}"
elif [ -z "$FRAME_ID" ]; then
    echo -e "  ${YELLOW}⚠ /map.frame_id bulunamadı (topic yayınlanmıyor olabilir)${NC}"
else
    echo -e "  ${YELLOW}⚠ /map.frame_id = ${FRAME_ID} (beklenen: map)${NC}"
fi

# ============================================
# 4. NODE KONTROLÜ
# ============================================
echo ""
echo "[4/6] Node Kontrolü..."
echo ""

# slam_toolbox
echo "  slam_toolbox:"
if ros2 node list 2>/dev/null | grep -q "slam_toolbox"; then
    echo -e "  ${GREEN}✓ slam_toolbox çalışıyor${NC}"
    
    # publish_tf parametresi kontrolü
    PUB_TF=$(ros2 param get /slam_toolbox publish_tf 2>&1 | grep "value:" | awk '{print $2}' || echo "")
    if [ "$PUB_TF" = "true" ]; then
        echo -e "    ${GREEN}✓ publish_tf = true${NC}"
    else
        echo -e "    ${RED}✗ publish_tf = ${PUB_TF} (beklenen: true)${NC}"
        ((ERRORS++))
    fi
else
    echo -e "  ${RED}✗ slam_toolbox çalışmıyor${NC}"
    ((ERRORS++))
fi

# ekf_filter_node
echo ""
echo "  ekf_filter_node:"
if ros2 node list 2>/dev/null | grep -q "ekf_filter_node"; then
    echo -e "  ${GREEN}✓ ekf_filter_node çalışıyor${NC}"
    
    # publish_tf parametresi kontrolü
    PUB_TF=$(ros2 param get /ekf_filter_node publish_tf 2>&1 | grep "value:" | awk '{print $2}' || echo "")
    if [ "$PUB_TF" = "true" ]; then
        echo -e "    ${GREEN}✓ publish_tf = true${NC}"
    else
        echo -e "    ${RED}✗ publish_tf = ${PUB_TF} (beklenen: true)${NC}"
        ((ERRORS++))
    fi
    
    # world_frame parametresi kontrolü
    WORLD_FRAME=$(ros2 param get /ekf_filter_node world_frame 2>&1 | grep "value:" | awk '{print $2}' | tr -d '"' || echo "")
    if [ "$WORLD_FRAME" = "odom" ]; then
        echo -e "    ${GREEN}✓ world_frame = odom${NC}"
    else
        echo -e "    ${RED}✗ world_frame = ${WORLD_FRAME} (beklenen: odom)${NC}"
        ((ERRORS++))
    fi
else
    echo -e "  ${RED}✗ ekf_filter_node çalışmıyor${NC}"
    ((ERRORS++))
fi

# ============================================
# 5. OBSTACLE DISTANCE KONTROLÜ
# ============================================
echo ""
echo "[5/6] Obstacle Distance Kontrolü..."
echo ""

# Topic var mı?
echo "  /fmu/in/obstacle_distance:"
if timeout 3 ros2 topic list 2>&1 | grep -q "/fmu/in/obstacle_distance"; then
    echo -e "  ${GREEN}✓ Topic var${NC}"
    
    # Frekans kontrolü
    FREQ=$(timeout 5 ros2 topic hz /fmu/in/obstacle_distance 2>&1 | grep "average rate" | awk '{print $3}' || echo "0")
    if [ "$FREQ" != "0" ] && [ $(echo "$FREQ > 5.0" | bc 2>/dev/null || echo "0") -eq 1 ]; then
        echo -e "    ${GREEN}✓ Frekans: ~${FREQ} Hz${NC}"
    else
        echo -e "    ${YELLOW}⚠ Frekans: ${FREQ} Hz (beklenen: >5 Hz)${NC}"
    fi
    
    # Mesaj formatı kontrolü
    INCREMENT=$(timeout 3 ros2 topic echo -n 1 /fmu/in/obstacle_distance 2>&1 | grep "increment:" | awk '{print $2}' || echo "")
    ANGLE_OFFSET=$(timeout 3 ros2 topic echo -n 1 /fmu/in/obstacle_distance 2>&1 | grep "angle_offset:" | awk '{print $2}' || echo "")
    
    if [ "$INCREMENT" = "5.0" ] && [ "$ANGLE_OFFSET" = "-90.0" ]; then
        echo -e "    ${GREEN}✓ Format: increment=5.0, angle_offset=-90.0${NC}"
    else
        echo -e "    ${YELLOW}⚠ Format: increment=${INCREMENT}, angle_offset=${ANGLE_OFFSET}${NC}"
    fi
else
    echo -e "  ${YELLOW}⚠ Topic yok (obstacle distance publisher çalışmıyor olabilir)${NC}"
fi

# ============================================
# 6. TF ÇAKIŞMA KONTROLÜ
# ============================================
echo ""
echo "[6/6] TF Çakışma Kontrolü..."
echo ""

# map → odom publisher sayısı
MAP_ODOM_COUNT=$(timeout 3 ros2 topic info /tf 2>&1 | grep -A 20 "map.*odom" | grep "Publisher count" | awk '{print $3}' || echo "0")
if [ "$MAP_ODOM_COUNT" = "1" ]; then
    echo -e "  ${GREEN}✓ map → odom: 1 publisher (çakışma yok)${NC}"
elif [ "$MAP_ODOM_COUNT" = "0" ]; then
    echo -e "  ${RED}✗ map → odom: 0 publisher (TF yok)${NC}"
    ((ERRORS++))
else
    echo -e "  ${RED}✗ map → odom: ${MAP_ODOM_COUNT} publisher (ÇAKIŞMA VAR!)${NC}"
    ((ERRORS++))
fi

# odom → base_link publisher sayısı
ODOM_BASE_COUNT=$(timeout 3 ros2 topic info /tf 2>&1 | grep -A 20 "odom.*base_link" | grep "Publisher count" | awk '{print $3}' || echo "0")
if [ "$ODOM_BASE_COUNT" = "1" ]; then
    echo -e "  ${GREEN}✓ odom → base_link: 1 publisher (çakışma yok)${NC}"
elif [ "$ODOM_BASE_COUNT" = "0" ]; then
    echo -e "  ${RED}✗ odom → base_link: 0 publisher (TF yok)${NC}"
    ((ERRORS++))
else
    echo -e "  ${RED}✗ odom → base_link: ${ODOM_BASE_COUNT} publisher (ÇAKIŞMA VAR!)${NC}"
    ((ERRORS++))
fi

# ============================================
# ÖZET
# ============================================
echo ""
echo "=========================================="
echo "ÖZET"
echo "=========================================="

if [ $ERRORS -eq 0 ]; then
    echo -e "${GREEN}✓ Tüm kontroller başarılı!${NC}"
    echo ""
    echo "Beklenen davranış:"
    echo "  - RViz Fixed Frame = map: map sabit, robot dönünce robot + laser_frame döner"
    echo "  - Scan çevreye oturur (duvarlar aynı yerde kalır)"
    echo "  - /fmu/in/obstacle_distance 10 Hz yayınlanıyor"
    exit 0
else
    echo -e "${RED}✗ ${ERRORS} hata bulundu!${NC}"
    echo ""
    echo "Düzeltme adımları:"
    echo "  1. SLAM Toolbox: publish_tf: true olmalı"
    echo "  2. EKF: publish_tf: true, world_frame: odom olmalı"
    echo "  3. TF çakışmaları: Sadece bir node TF yayınlamalı"
    exit 1
fi
