# 🚀 baslat_sistem.sh Kullanım Kılavuzu

**Tarih:** 2025-12-19  
**Workspace:** `/home/ati/px4_lidar_slam_ws`

---

## ✅ Güncelleme: Obstacle Distance Publisher Eklendi

`baslat_sistem.sh` artık **otomatik olarak** obstacle distance publisher'ı da başlatıyor!

**Değişiklikler:**
- ✅ Build: `px4_obstacle_publisher` paketi de build ediliyor
- ✅ Launch: `full_mapping_with_obstacle.launch.py` kullanılıyor (mapping + obstacle)

---

## 🚀 Kullanım

### Basit Kullanım (Foreground - Önerilen)

```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

**Ne yapar:**
1. Workspace build eder (`px4_obstacle_publisher` + `enelsis_bringup`)
2. Cihazları kontrol eder (`/dev/ydlidar_g2`, `/dev/px4_telem2`)
3. MicroXRCEAgent'ı başlatır (arka planda)
4. ROS2 launch'ı başlatır (`full_mapping_with_obstacle.launch.py`)
   - Mapping sistemi (YDLIDAR + RF2O + EKF + SLAM)
   - **Obstacle Distance Publisher** (yeni!)

**Durdurmak için:** `Ctrl+C`

---

### Arka Planda Çalıştırma

```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh --background
```

**Ne yapar:**
- Tüm sistem arka planda çalışır
- Process ID'ler gösterilir
- Log dosyaları: `logs/microxrce_agent.log`, `logs/ros2_launch.log`

**Durdurmak için:**
```bash
pkill -f MicroXRCEAgent
pkill -f "ros2 launch"
```

---

## 📋 Başlatılan Sistemler

### 1. MicroXRCEAgent
- **Port:** `/dev/px4_telem2`
- **Baudrate:** 921600
- **Priority:** High (nice -10)
- **Log:** `logs/microxrce_agent.log`

### 2. ROS2 Launch: `full_mapping_with_obstacle.launch.py`

**Mapping Sistemi:**
- YDLIDAR G2 Driver → `/scan`
- RF2O Laser Odometry → `/rf2o/odom`
- EKF (robot_localization) → `/odometry/filtered`
- SLAM Toolbox → `/map`

**Obstacle Distance Publisher (YENİ):**
- `scan_to_obstacle_distance` node
- `/scan` → `/fmu/in/obstacle_distance` (PX4 için)

---

## ✅ Doğrulama

### 1. Scan Topic Var mı?
```bash
ros2 topic hz /scan
```

**Beklenen:** ~10 Hz (YDLIDAR G2)

### 2. Obstacle Distance Topic Var mı?
```bash
ros2 topic hz /fmu/in/obstacle_distance
```

**Beklenen:** ~10 Hz (her scan'de publish)

### 3. Node'lar Çalışıyor mu?
```bash
ros2 node list | grep -E "scan_to_obstacle|ydlidar|rf2o|ekf|slam"
```

**Beklenen:**
- `scan_to_obstacle_distance`
- `ydlidar_ros2_driver_node`
- `rf2o_laser_odometry_node`
- `ekf_filter_node`
- `slam_toolbox`

### 4. Map Geliyor mu?
```bash
ros2 topic echo /map --once | head -5
```

---

## 🔧 Eski Versiyon (Sadece Mapping)

Eğer sadece mapping sistemi istiyorsanız (obstacle distance olmadan):

```bash
ros2 launch enelsis_bringup full_mapping.launch.py
```

**Not:** `baslat_sistem.sh` artık otomatik olarak obstacle distance publisher'ı da başlatıyor.

---

## ⚠️ Sorun Giderme

### Build Hatası

**Hata:** `px4_obstacle_publisher` build edilemiyor

**Çözüm:**
```bash
cd ~/px4_lidar_slam_ws
colcon build --packages-select px4_obstacle_publisher --symlink-install
source install/setup.bash
```

### Port Hatası

**Hata:** `/dev/ydlidar_g2` veya `/dev/px4_telem2` bulunamıyor

**Çözüm:**
```bash
bash udev_olustur_manuel.sh
# Cihazları çıkarıp tekrar takın
```

### Obstacle Distance Topic Yok

**Hata:** `/fmu/in/obstacle_distance` yayınlanmıyor

**Kontrol:**
```bash
# Node çalışıyor mu?
ros2 node list | grep scan_to_obstacle

# Scan topic var mı?
ros2 topic hz /scan

# Node log'ları
ros2 node info /scan_to_obstacle_distance
```

---

## 📝 Log Dosyaları

**Konum:** `~/px4_lidar_slam_ws/logs/`

- `microxrce_agent.log` - MicroXRCEAgent log'ları
- `ros2_launch.log` - ROS2 launch log'ları (sadece `--background` modunda)

**Log Kontrol:**
```bash
tail -f ~/px4_lidar_slam_ws/logs/microxrce_agent.log
tail -f ~/px4_lidar_slam_ws/logs/ros2_launch.log
```

---

## 🎯 Özet

**Basit Kullanım:**
```bash
bash baslat_sistem.sh
```

**Ne başlatır:**
- ✅ MicroXRCEAgent (PX4 bağlantısı)
- ✅ Mapping sistemi (YDLIDAR + RF2O + EKF + SLAM)
- ✅ **Obstacle Distance Publisher** (yeni!)

**Durdurmak:** `Ctrl+C`

**Sistem hazır!** 🚀



