#!/bin/bash
# Navigation2 Stack Kurulum Scripti

echo "=========================================="
echo "NAVIGATION2 STACK KURULUMU"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# ROS2 Humble setup
source /opt/ros/humble/setup.bash

echo "[1/3] Navigation2 paketleri kontrol ediliyor..."

# Eksik paketleri kontrol et
MISSING_PKGS=()

if ! ros2 pkg list | grep -q "nav2_controller"; then
    MISSING_PKGS+=("nav2_controller")
fi

if ! ros2 pkg list | grep -q "nav2_planner"; then
    MISSING_PKGS+=("nav2_planner")
fi

if ! ros2 pkg list | grep -q "nav2_recoveries"; then
    MISSING_PKGS+=("nav2_recoveries")
fi

if ! ros2 pkg list | grep -q "nav2_bt_navigator"; then
    MISSING_PKGS+=("nav2_bt_navigator")
fi

if ! ros2 pkg list | grep -q "nav2_costmap_2d"; then
    MISSING_PKGS+=("nav2_costmap_2d")
fi

if ! ros2 pkg list | grep -q "nav2_lifecycle_manager"; then
    MISSING_PKGS+=("nav2_lifecycle_manager")
fi

if [ ${#MISSING_PKGS[@]} -eq 0 ]; then
    echo "✓ Tüm Navigation2 paketleri kurulu"
else
    echo "⚠️  Eksik paketler: ${MISSING_PKGS[*]}"
    echo ""
    echo "[2/3] Navigation2 paketleri kuruluyor..."
    
    # Navigation2 source build
    cd "$WS_DIR/src"
    
    if [ ! -d "navigation2" ]; then
        echo "  Navigation2 repository clone ediliyor..."
        git clone https://github.com/ros-planning/navigation2.git -b humble
    else
        echo "  Navigation2 repository mevcut, güncelleniyor..."
        cd navigation2
        git pull
        cd ..
    fi
    
    echo ""
    echo "[3/3] Navigation2 build ediliyor..."
    cd "$WS_DIR"
    colcon build --packages-select ${MISSING_PKGS[@]} --symlink-install
    
    if [ $? -eq 0 ]; then
        echo "✓ Navigation2 build başarılı"
        echo ""
        echo "Workspace'i source et:"
        echo "  source $WS_DIR/install/setup.bash"
    else
        echo "✗ Navigation2 build başarısız"
        echo "  Bağımlılıkları kontrol et:"
        echo "  rosdep update && rosdep install --from-paths src --ignore-src -r -y"
    fi
fi

echo ""
echo "=========================================="
echo "KURULUM TAMAMLANDI"
echo "=========================================="




