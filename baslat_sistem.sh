#!/bin/bash
# ROS2 + PX4 + YDLIDAR + SLAM Sistemini Başlatma Scripti
# Doğru sırayla: MicroXRCEAgent → ROS2 Launch

# set -e kaldırıldı - hata kontrolü manuel yapılıyor

echo "=========================================="
echo "ROS2 + PX4 + YDLIDAR + SLAM Sistemi"
echo "Başlatılıyor..."
echo "=========================================="
echo ""

# Workspace dizini
WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# ROS2 environment
source /opt/ros/humble/setup.bash

# Workspace'i build et (değişikliklerin aktif olması için)
echo "[0/4] Workspace build ediliyor..."
cd "$WS_DIR"
colcon build --packages-select px4_obstacle_publisher enelsis_bringup --symlink-install > /dev/null 2>&1
if [ $? -eq 0 ]; then
    echo "✓ Build başarılı"
    # Obstacle publisher libexec düzeltmesi (Python paketleri için)
    if [ -f "$WS_DIR/fix_obstacle_publisher.sh" ]; then
        bash "$WS_DIR/fix_obstacle_publisher.sh" > /dev/null 2>&1
    fi
else
    echo "⚠️  Build uyarıları var (devam ediliyor...)"
fi
echo ""

# Workspace'i source et
source "$WS_DIR/install/setup.bash"

# Cihaz kontrolü
echo "[1/4] Cihazlar kontrol ediliyor..."
if [ ! -e "/dev/ydlidar_g2" ]; then
    echo "✗ HATA: /dev/ydlidar_g2 bulunamadı!"
    echo "   YDLIDAR G2 bağlı mı ve UDEV kuralları doğru mu kontrol edin."
    echo "   Çözüm: bash udev_olustur_manuel.sh"
    exit 1
else
    echo "✓ /dev/ydlidar_g2 bulundu"
    # Port'un kullanılabilir olduğunu kontrol et
    if ! stty -F /dev/ydlidar_g2 >/dev/null 2>&1; then
        echo "⚠️  UYARI: /dev/ydlidar_g2 port'una erişilemiyor!"
        echo "   Port'u temizliyorum..."
        fuser -k /dev/ydlidar_g2 2>/dev/null || true
        sleep 1
    fi
fi

# PX4 port kontrolü - önce symlink, sonra direkt port (ttyUSB2 veya ttyUSB0)
PX4_PORT=""
if [ -e "/dev/px4_telem2" ]; then
    PX4_PORT="/dev/px4_telem2"
    REAL_PORT=$(readlink -f /dev/px4_telem2)
    echo "✓ /dev/px4_telem2 bulundu (PX4 TELEM2 port - symlink → $REAL_PORT)"
elif [ -e "/dev/ttyUSB2" ]; then
    PX4_PORT="/dev/ttyUSB2"
    echo "✓ /dev/ttyUSB2 bulundu (PX4 TELEM2 port - direkt)"
elif [ -e "/dev/ttyUSB0" ]; then
    PX4_PORT="/dev/ttyUSB0"
    echo "✓ /dev/ttyUSB0 bulundu (PX4 TELEM2 port - direkt, fallback)"
else
    echo "✗ HATA: PX4 port bulunamadı!"
    echo "   /dev/px4_telem2, /dev/ttyUSB2 veya /dev/ttyUSB0 bulunamadı"
    echo "   Pixhawk TELEM2 TTL adaptörü bağlı mı kontrol edin."
    exit 1
fi

# Port'un kullanılabilir olduğunu kontrol et
if ! stty -F "$PX4_PORT" >/dev/null 2>&1; then
    echo "⚠️  UYARI: $PX4_PORT port'una erişilemiyor!"
    echo "   Port'u temizliyorum..."
    fuser -k "$PX4_PORT" 2>/dev/null || true
    sleep 1
fi

echo ""

# MicroXRCEAgent kontrolü
echo "[2/4] MicroXRCEAgent kontrol ediliyor..."
if ! command -v MicroXRCEAgent &> /dev/null; then
    echo "✗ HATA: MicroXRCEAgent bulunamadı!"
    echo "   Kurulum: cd $WS_DIR/src/Micro-XRCE-DDS-Agent && mkdir -p build && cd build && cmake .. && make && sudo make install"
    exit 1
fi
echo "✓ MicroXRCEAgent bulundu"

# Library path kontrolü ve ayarlama
if [ -d "/usr/local/lib" ]; then
    export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
    # ldconfig kontrolü (opsiyonel - sudo gerektirir)
    if ! ldconfig -p 2>/dev/null | grep -q "libmicroxrcedds_agent"; then
        echo "⚠️  UYARI: libmicroxrcedds_agent.so ldconfig'de yok"
        echo "   LD_LIBRARY_PATH ayarlandı, ama kalıcı olması için:"
        echo "   sudo ldconfig"
    fi
fi

echo ""

# Eski process'leri temizle
echo "[3/4] Eski process'ler temizleniyor..."
# Tüm Agent process'lerini agresif şekilde temizle (çok sayıda stopped process olabilir)
echo "   Agent process'leri temizleniyor..."
sudo pkill -9 -f "MicroXRCEAgent" 2>/dev/null || true
pkill -9 -f "ros2 launch" 2>/dev/null || true
# Port'ları kullanan process'leri kapat
sudo fuser -k /dev/ydlidar_g2 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
REAL_PORT=$(readlink -f /dev/px4_telem2 2>/dev/null || echo "")
if [ -n "$REAL_PORT" ] && [ "$REAL_PORT" != "/dev/px4_telem2" ]; then
    sudo fuser -k "$REAL_PORT" 2>/dev/null || true
fi
sleep 3
# Kontrol: Kalan process var mı?
REMAINING=$(ps aux | grep "MicroXRCEAgent" | grep -v grep | wc -l)
if [ "$REMAINING" -gt 0 ]; then
    echo "   ⚠️  Hala $REMAINING Agent process kaldı, tekrar temizleniyor..."
    sudo killall -9 MicroXRCEAgent 2>/dev/null || true
    sleep 2
fi
echo "✓ Temizlik tamamlandı"

echo ""

# MicroXRCEAgent'ı başlat (arka planda)
echo "[4/4] Sistem başlatılıyor..."
echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "1️⃣  MicroXRCEAgent başlatılıyor..."
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

# Log dosyası
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent.log"
LAUNCH_LOG="$LOG_DIR/ros2_launch.log"

# MicroXRCEAgent'ı arka planda başlat (yüksek öncelik ile - QGC çakışmasını önlemek için)
echo "   Komut: sudo nice -n -10 MicroXRCEAgent serial --dev $PX4_PORT -b 921600 -v 6"
echo "   NOT: --discovery flag'i SERIAL transport'ta desteklenmiyor, kullanılmıyor"
echo "   Log: $AGENT_LOG"
echo "   NOT: sudo şifresi istenecek"
echo "   NOT: nice -n -10 ile yüksek öncelik verildi (QGC çakışmasını önlemek için)"
echo ""

# LD_LIBRARY_PATH'i sudo'ya aktar, yüksek öncelik ile başlat
# NOT: --discovery flag'i SERIAL transport'ta desteklenmiyor, kaldırıldı
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "$PX4_PORT" -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!

# Agent'ın başlamasını bekle (PX4 ile handshake için daha uzun süre)
echo "   Agent başlatılıyor (20 saniye bekleniyor - PX4 handshake için)..."
echo "   NOT: PX4 tarafında uxrce_dds_client çalışıyor olmalı!"
echo "   QGC'de kontrol: uxrce_dds_client status"
echo ""
echo "   ⚠️  QGC ÇAKIŞMASI ÖNLEME:"
echo "   - QGC → Parameters → MAV_1_CONFIG = 0 (TELEM2'de MAVLink kapalı)"
echo "   - QGC → Settings → Comm Links → Data Rate: 57600 (düşük)"
echo "   - QGC sadece USB (/dev/ttyACM0) kullanmalı, TELEM2 kullanmamalı"
echo ""
sleep 20

# PX4 topic'lerini kontrol et (handshake tamamlanması için daha uzun bekle)
echo "   PX4 topic'leri kontrol ediliyor (handshake için 5 saniye daha bekleniyor)..."
sleep 5
source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$WS_DIR/install/setup.bash" 2>/dev/null || true
PX4_TOPICS=$(timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | wc -l)
if [ "$PX4_TOPICS" -gt 0 ]; then
    echo "   ✓ PX4 topic'leri bulundu ($PX4_TOPICS adet)"
    echo "   ✓ Bağlantı başarılı!"
else
    echo "   ⚠️  UYARI: PX4 topic'leri henüz gelmedi"
    echo "   Kontrol edilecekler:"
    echo "   1. PX4 tarafında: uxrce_dds_client status (connected olmalı)"
    echo "   2. QGC → Parameters → MAV_1_CONFIG = 0 (TELEM2'de MAVLink kapalı)"
    echo "   3. QGC → Parameters → UXRCE_DDS_CFG = 102 (TELEM2)"
    echo "   4. QGC → Parameters → SER_TEL2_BAUD = 921600"
    echo "   Devam ediliyor (topic'ler gelebilir)..."
fi

# Agent çalışıyor mu kontrol et
if ! ps -p $AGENT_PID > /dev/null 2>&1; then
    echo "✗ HATA: MicroXRCEAgent başlatılamadı!"
    echo "   Log dosyasını kontrol edin: $AGENT_LOG"
    if [ -f "$AGENT_LOG" ]; then
        echo ""
        echo "   Son 20 satır:"
        tail -20 "$AGENT_LOG"
    fi
    echo ""
    echo "🔧 ÇÖZÜM:"
    echo "   1. ldconfig çalıştırın: sudo ldconfig"
    echo "   2. Veya LD_LIBRARY_PATH ayarlayın:"
    echo "      export LD_LIBRARY_PATH=/usr/local/lib:\$LD_LIBRARY_PATH"
    echo "   3. Script'i tekrar çalıştırın"
    exit 1
fi

echo "✓ MicroXRCEAgent başlatıldı (PID: $AGENT_PID)"
echo ""
echo "⚠️  ÖNEMLİ: PX4 parametrelerini kontrol edin!"
echo "   QGroundControl'de:"
echo "   - UXRCE_DDS_CFG = 102 (TELEM2)"
echo "   - SER_TEL2_BAUD = 921600"
echo "   - MAV_1_CONFIG = 0 (Disable)"
echo "   - UXRCE_DDS_DOM_ID = 0"
echo "   Parametreleri ayarladıktan sonra Pixhawk'ı REBOOT edin!"
echo ""

# ROS2 Launch'ı başlat
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "2️⃣  ROS2 Launch başlatılıyor..."
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "   Komut: ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py"
echo "   (Full Mapping + SLAM + IMU Bridge + Obstacle Distance Publisher)"
echo "   Log: $LAUNCH_LOG"
echo ""

# ROS2 launch'ı başlat (arka planda veya foreground)
if [ "$1" == "--background" ]; then
    ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py > "$LAUNCH_LOG" 2>&1 &
    LAUNCH_PID=$!
    echo "✓ ROS2 Launch başlatıldı (PID: $LAUNCH_PID, arka planda)"
    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo "✅ Sistem başlatıldı!"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo ""
    echo "Process ID'ler:"
    echo "  MicroXRCEAgent: $AGENT_PID"
    echo "  ROS2 Launch: $LAUNCH_PID"
    echo ""
    echo "Log dosyaları:"
    echo "  Agent: $AGENT_LOG"
    echo "  Launch: $LAUNCH_LOG"
    echo ""
    echo "Durdurmak için:"
    echo "  kill $AGENT_PID $LAUNCH_PID"
    echo "  veya: pkill -f MicroXRCEAgent && pkill -f 'ros2 launch'"
else
    # Foreground modu (interaktif)
    echo "   ROS2 Launch başlatılıyor (foreground modu)..."
    echo "   Durdurmak için: Ctrl+C"
    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo ""
    
    # Trap ile temizlik (Ctrl+C, Ctrl+Z, SIGTERM ile durdurulduğunda)
    cleanup() {
        # Signal'ı tekrar yakalama (çift cleanup önleme)
        trap '' INT TERM QUIT HUP
        
        echo ""
        echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
        echo "🛑 DURDURULUYOR..."
        echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
        
        # Tüm ROS2 node'larını agresif şekilde durdur
        echo "   ROS2 node'ları durduruluyor..."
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
        
        # MicroXRCEAgent'ı durdur
        echo "   MicroXRCEAgent durduruluyor..."
        sudo pkill -9 -f "MicroXRCEAgent" 2>/dev/null || true
        
        # Port'ları temizle
        echo "   Port'lar temizleniyor..."
        sudo fuser -k /dev/ydlidar_g2 2>/dev/null || true
        sudo fuser -k /dev/px4_telem2 2>/dev/null || true
        sudo fuser -k /dev/ttyUSB2 2>/dev/null || true
        sudo fuser -k /dev/ttyUSB0 2>/dev/null || true
        
        # Kalan process'leri kontrol et ve temizle
        sleep 2
        REMAINING=$(ps aux | grep -E "ros2|slam|ekf|rf2o|ydlidar|MicroXRCE" | grep -v grep | wc -l)
        if [ "$REMAINING" -gt 0 ]; then
            echo "   ⚠️  Hala $REMAINING process kaldı, tekrar temizleniyor..."
            pkill -9 -f "ros2" 2>/dev/null || true
            sudo killall -9 MicroXRCEAgent 2>/dev/null || true
            sleep 1
        fi
        
        echo "✓ Tüm process'ler durduruldu"
        echo "✓ Port'lar temizlendi"
        echo ""
        exit 0
    }
    
    # Tüm signal'ları yakala (INT=Ctrl+C, TERM=kill, QUIT=Ctrl+\, HUP=hangup)
    trap cleanup INT TERM QUIT HUP
    
    # ROS2 launch'ı foreground'da başlat
    echo "   ⚠️  DURDURMAK İÇİN: Ctrl+C (veya başka terminal'de: bash durdur_sistem.sh)"
    echo ""
    
    # ros2 launch'ı direkt foreground'da çalıştır
    # Ctrl+C basıldığında trap cleanup'ı çalıştıracak
    if ! ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py; then
        # Eğer launch hata ile biterse de temizlik yap
        cleanup
    fi
    
    # Eğer launch normal şekilde biterse de temizlik yap
    cleanup
fi

