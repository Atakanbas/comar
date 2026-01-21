#!/bin/bash
# Bağlantı son kontrol - her iki tarafı da kontrol eder

echo "=========================================="
echo "Bağlantı Son Kontrol"
echo "=========================================="
echo ""

WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"

# 1. Agent durumu
echo "[1/4] Agent Durumu"
echo ""
AGENT_PID=$(ps aux | grep -E "MicroXRCEAgent" | grep -v grep | grep -E "px4_telem2|ttyUSB" | awk '{print $2}' | head -1)
if [ -z "$AGENT_PID" ]; then
    # Daha geniş arama
    AGENT_PID=$(ps aux | grep -E "MicroXRCEAgent.*serial" | grep -v grep | awk '{print $2}' | head -1)
fi
if [ -n "$AGENT_PID" ]; then
    AGENT_STATE=$(ps -o state= -p $AGENT_PID 2>/dev/null | tr -d ' ')
    echo "✓ Agent çalışıyor (PID: $AGENT_PID, State: $AGENT_STATE)"
    if [ "$AGENT_STATE" = "T" ]; then
        echo "  ⚠️  UYARI: Agent durdurulmuş (T state)!"
    fi
else
    echo "✗ Agent çalışmıyor!"
fi
echo ""

# 2. Port durumu
echo "[2/4] Port Durumu"
echo ""
if [ -e "/dev/px4_telem2" ]; then
    REAL_PORT=$(readlink -f /dev/px4_telem2)
    echo "✓ Symlink: /dev/px4_telem2 → $REAL_PORT"
    ls -la /dev/px4_telem2 | head -1
else
    echo "✗ /dev/px4_telem2 bulunamadı!"
fi
echo ""

# 3. Agent log kontrolü
echo "[3/4] Agent Log Kontrolü"
echo ""
LATEST_LOG=$(ls -t "$WS_DIR/logs/microxrce_agent_"*.log 2>/dev/null | head -1)
if [ -n "$LATEST_LOG" ]; then
    LOG_LINES=$(wc -l < "$LATEST_LOG" 2>/dev/null || echo 0)
    echo "Log: $LATEST_LOG"
    echo "Satır sayısı: $LOG_LINES"
    echo ""
    if [ "$LOG_LINES" -lt 5 ]; then
        echo "⚠️  UYARI: Log çok kısa - bağlantı kurulmuyor!"
        echo ""
        echo "Mevcut log:"
        cat "$LATEST_LOG" 2>/dev/null || echo "Log okunamadı"
    else
        echo "Log içeriği (son 30 satır):"
        tail -30 "$LATEST_LOG" 2>/dev/null || echo "Log okunamadı"
    fi
else
    echo "⚠️  Log dosyası bulunamadı!"
fi
echo ""

# 4. ROS2 topic kontrolü
echo "[4/4] ROS2 Topic Kontrolü"
echo ""
source /opt/ros/humble/setup.bash 2>/dev/null || true
source "$WS_DIR/install/setup.bash" 2>/dev/null || true

PX4_TOPICS=$(timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | wc -l)
if [ "$PX4_TOPICS" -gt 0 ]; then
    echo "✓✓✓ BAĞLANTI BAŞARILI! ✓✓✓"
    echo "   PX4 topic'leri: $PX4_TOPICS adet"
    echo ""
    echo "   Örnek topic'ler:"
    timeout 3 ros2 topic list 2>&1 | grep -E "fmu/out" | head -5
else
    echo "⚠️  PX4 topic'leri gelmiyor"
    echo ""
    echo "Kontrol edin:"
    echo "1. QGC'de: uxrce_dds_client status"
    echo "   → 'Running, connected' görünmeli"
    echo "   → 'Using transport: serial' görünmeli"
    echo ""
    echo "2. PX4 port kontrolü:"
    echo "   QGC → dmesg | grep UXRCE-DDS"
    echo "   → 'Starting UXRCE-DDS Client on /dev/ttyS4' görünmeli"
    echo ""
    echo "3. PC port kontrolü:"
    echo "   readlink -f /dev/px4_telem2"
    echo "   → /dev/ttyUSB2 olmalı"
fi

echo ""
echo "=========================================="
echo "Tamamlandı"
echo "=========================================="
echo ""
echo "QGC'de kontrol:"
echo "  uxrce_dds_client status"
echo ""
echo "PC'de log takibi:"
if [ -n "$LATEST_LOG" ]; then
    echo "  tail -f $LATEST_LOG"
fi


