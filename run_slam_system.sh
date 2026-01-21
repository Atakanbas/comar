#!/bin/bash
# ============================================
# ROS2 RF2O + IMU Fusion + SLAM Toolbox
# Production Runbook - Tek Komutla Başlatma
# ============================================

set -e

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

echo "=========================================="
echo "RF2O + IMU Fusion + SLAM Toolbox"
echo "Production System Başlatılıyor..."
echo "=========================================="
echo ""

# ============================================
# 1. ENVIRONMENT SETUP
# ============================================
echo "[1/6] Environment setup..."
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"
echo "✓ Environment hazır"
echo ""

# ============================================
# 2. DEVICE CHECK
# ============================================
echo "[2/6] Cihazlar kontrol ediliyor..."
if [ ! -e "/dev/ydlidar_g2" ]; then
    echo "✗ HATA: /dev/ydlidar_g2 bulunamadı!"
    exit 1
fi
echo "✓ /dev/ydlidar_g2 bulundu"

if [ ! -e "/dev/px4_telem2" ]; then
    echo "✗ HATA: /dev/px4_telem2 bulunamadı!"
    exit 1
fi
echo "✓ /dev/px4_telem2 bulundu"
echo ""

# ============================================
# 3. CLEANUP
# ============================================
echo "[3/6] Eski process'ler temizleniyor..."
pkill -f "MicroXRCEAgent" 2>/dev/null || true
pkill -f "ros2 launch" 2>/dev/null || true
fuser -k /dev/ydlidar_g2 2>/dev/null || true
fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2
echo "✓ Temizlik tamamlandı"
echo ""

# ============================================
# 4. BUILD (if needed)
# ============================================
echo "[4/6] Workspace build ediliyor..."
colcon build --packages-select enelsis_bringup --symlink-install > /dev/null 2>&1
if [ $? -eq 0 ]; then
    echo "✓ Build başarılı"
else
    echo "⚠️  Build uyarıları var (devam ediliyor...)"
fi
source "$WS_DIR/install/setup.bash"
echo ""

# ============================================
# 5. MICROXRCEAGENT
# ============================================
echo "[5/6] MicroXRCEAgent başlatılıyor..."
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent.log"

if [ -d "/usr/local/lib" ]; then
    export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
fi

# DDS Topics configuration file for wheel_encoders bridge
CONFIG_FILE="$WS_DIR/src/enelsis_px4_bridge/config/dds_topics.yaml"

if [ -f "$CONFIG_FILE" ]; then
    echo "   DDS Config: $CONFIG_FILE"
    sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -r "$CONFIG_FILE" -v 6 > "$AGENT_LOG" 2>&1 &
else
    echo "   WARNING: DDS config file not found, starting without -r flag"
    sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
fi

AGENT_PID=$!
sleep 3

if ! ps -p $AGENT_PID > /dev/null 2>&1; then
    echo "✗ HATA: MicroXRCEAgent başlatılamadı!"
    echo "   Log: $AGENT_LOG"
    exit 1
fi
echo "✓ MicroXRCEAgent başlatıldı (PID: $AGENT_PID)"
echo ""

# ============================================
# 6. ROS2 LAUNCH
# ============================================
echo "[6/6] ROS2 Launch başlatılıyor..."
echo "   Launch: ros2 launch enelsis_bringup full_mapping.launch.py"
echo ""

# Cleanup function
cleanup() {
    echo ""
    echo "=========================================="
    echo "Sistem durduruluyor..."
    echo "=========================================="
    pkill -f "ros2 launch enelsis_bringup" 2>/dev/null || true
    pkill -f "ydlidar_ros2_driver_node" 2>/dev/null || true
    sudo pkill -f "MicroXRCEAgent.*px4_telem2" 2>/dev/null || true
    sudo fuser -k /dev/ydlidar_g2 2>/dev/null || true
    sudo fuser -k /dev/px4_telem2 2>/dev/null || true
    sleep 1
    echo "✓ Tüm process'ler durduruldu"
    exit 0
}

trap cleanup INT TERM

# Launch
ros2 launch enelsis_bringup full_mapping.launch.py

# Cleanup on exit
cleanup






