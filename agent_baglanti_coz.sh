#!/bin/bash
# MicroXRCEAgent Bağlantı Sorunu Çözüm Scripti
WS_DIR="$HOME/px4_lidar_slam_ws"
cd "$WS_DIR"
sudo pkill -9 -f MicroXRCEAgent 2>/dev/null || true
sleep 2
PX4_PORT="/dev/px4_telem2"
REAL_PORT=$(readlink -f /dev/px4_telem2)
sudo fuser -k "$PX4_PORT" 2>/dev/null || true
sleep 2
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
LOG_DIR="$WS_DIR/logs"
mkdir -p "$LOG_DIR"
AGENT_LOG="$LOG_DIR/microxrce_agent_test.log"
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev "$PX4_PORT" -b 921600 -v 6 > "$AGENT_LOG" 2>&1 &
AGENT_PID=$!
sleep 5
if ps -p $AGENT_PID > /dev/null 2>&1; then
    echo "✓ Agent başlatıldı (PID: $AGENT_PID)"
    echo "Log: $AGENT_LOG"
    tail -20 "$AGENT_LOG"
else
    echo "✗ Agent başlatılamadı!"
    cat "$AGENT_LOG" 2>/dev/null || echo "Log bulunamadı"
fi


