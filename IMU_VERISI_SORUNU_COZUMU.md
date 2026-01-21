# 🔧 IMU VERİSİ SORUNU ÇÖZÜMÜ

**Tarih:** 2025-12-25  
**Sorun:** IMU verisi gelmiyor, RViz'de araç hareket etmiyor, QGC'de IMU kilitlenmiş

---

## 🔍 SORUN ANALİZİ

### PX4 Tarafı (QGC'de):
```
✅ uxrce_dds_client: connected
✅ TX: 2358 B/s
✅ RX: 1508 B/s
✅ Publications: 13 (outgoing)
✅ Subscriptions: 13 (incoming)
```

**PX4 tarafı çalışıyor!** ✅

---

### PC Tarafı:
```
❌ Agent process'leri: T (stopped) - ÇALIŞMIYOR!
❌ ROS2 topic'leri: YOK
❌ IMU verisi: GELMİYOR
❌ RViz'de hareket: YOK
```

**Sorun:** Agent process'leri durmuş (T durumunda) → ROS2 topic'leri gelmiyor → IMU verisi yok

---

## ✅ ÇÖZÜM

### Adım 1: Agent Process'lerini Temizle

```bash
cd ~/px4_lidar_slam_ws

# Tüm agent process'lerini durdur
sudo pkill -9 -f MicroXRCEAgent

# Port'u temizle
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
REAL_PORT=$(readlink -f /dev/px4_telem2 2>/dev/null || echo "/dev/ttyUSB1")
sudo fuser -k "$REAL_PORT" 2>/dev/null || true

sleep 2
```

---

### Adım 2: Agent'ı Yeniden Başlat

**Otomatik (Önerilen):**
```bash
cd ~/px4_lidar_slam_ws
bash temizle_ve_agent_baslat.sh
```

**VEYA Manuel:**
```bash
cd ~/px4_lidar_slam_ws

# LD_LIBRARY_PATH ayarla
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
export LD_LIBRARY_PATH="$HOME/px4_lidar_slam_ws/install/px4_msgs/lib:$LD_LIBRARY_PATH"
export LD_LIBRARY_PATH="$HOME/px4_lidar_slam_ws/install/microxrcedds_agent/lib:$LD_LIBRARY_PATH"
export LD_LIBRARY_PATH="/opt/ros/humble/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export LD_LIBRARY_PATH="/opt/ros/humble/lib:$LD_LIBRARY_PATH"

# Log dizini
mkdir -p logs

# Agent'ı başlat
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > logs/microxrce_agent.log 2>&1 &

# Handshake için 30 saniye bekle
sleep 30
```

---

### Adım 3: ROS2 Topic'lerini Kontrol Et

```bash
source /opt/ros/humble/setup.bash
source ~/px4_lidar_slam_ws/install/setup.bash

# PX4 topic'leri geliyor mu?
ros2 topic list | grep fmu/out

# Beklenen topic'ler:
# /fmu/out/vehicle_attitude
# /fmu/out/sensor_combined
# /fmu/out/vehicle_odometry
# vb. (en az 5-10 topic)

# IMU verisi geliyor mu?
ros2 topic hz /imu/data

# Beklenen: ≥50 Hz
```

---

### Adım 4: Sistem Başlat

```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

Bu script:
- Agent'ı kontrol eder (zaten çalışıyor olmalı)
- ROS2 launch'ı başlatır
- Tüm node'ları başlatır

---

## 🧪 KONTROL

### 1. Agent Durumu
```bash
ps aux | grep MicroXRCEAgent | grep -v grep
```

**Beklenen:** Agent process'i görünmeli, durum "S" veya "R" olmalı (T değil!)

---

### 2. ROS2 Topic'leri
```bash
ros2 topic list | grep fmu/out | wc -l
```

**Beklenen:** ≥5 topic

---

### 3. IMU Verisi
```bash
ros2 topic hz /imu/data
```

**Beklenen:** ≥50 Hz

---

### 4. TF'ler
```bash
ros2 run tf2_ros tf2_echo odom base_link
```

**Beklenen:** TF değerleri görünmeli

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Agent Process Durumu:**
   - **T (stopped):** Process durmuş, çalışmıyor ❌
   - **S (sleeping):** Process çalışıyor ✅
   - **R (running):** Process çalışıyor ✅

2. **Agent Temizleme:**
   - Tüm duplicate process'leri temizle
   - Port'u temizle
   - Agent'ı yeniden başlat

3. **Handshake Süresi:**
   - Agent başlatıldıktan sonra 30 saniye bekle
   - Bu süre içinde PX4 ile handshake tamamlanır

---

## 🎯 SONUÇ

**Sorun:** Agent process'leri durmuş (T durumunda) → ROS2 topic'leri gelmiyor

**Çözüm:**
1. Agent process'lerini temizle
2. Agent'ı yeniden başlat
3. 30 saniye bekle (handshake)
4. ROS2 topic'lerini kontrol et
5. Sistem başlat

---

**Son Güncelleme:** 2025-12-25  
**Durum:** IMU verisi sorunu çözüm rehberi hazır
