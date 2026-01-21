# 🔧 PC/ROS2 Tarafı Düzeltmeleri

**Tarih:** 2025-12-25  
**Amaç:** IMU verisi almak ve Obstacle Distance göndermek

---

## ✅ YAPILAN DÜZELTMELER

### 1. Launch Dosyası Düzeltildi
**Dosya:** `src/enelsis_bringup/launch/px4_imu_obstacle_only.launch.py`

**Değişiklikler:**
- ✅ IMU bridge executable düzeltildi: `px4_imu_bridge` → `px4_to_imu_bridge`
- ✅ IMU bridge parametreleri eklendi (att_topic, sc_topic, imu_frame, imu_topic)
- ✅ RViz opsiyonel yapıldı (launch arg ile kontrol: `use_rviz:=true/false`)
- ✅ QGC çakışmasını önlemek için RViz varsayılan olarak kapalı

**Kullanım:**
```bash
# RViz kapalı (QGC ile çakışmaz)
ros2 launch enelsis_bringup px4_imu_obstacle_only.launch.py

# RViz açık (QGC kapalıyken)
ros2 launch enelsis_bringup px4_imu_obstacle_only.launch.py use_rviz:=true
```

---

### 2. baslat_sistem.sh Güncellendi
**Dosya:** `baslat_sistem.sh`

**Değişiklikler:**
- ✅ Launch dosyası değiştirildi: `full_mapping_with_obstacle.launch.py` → `px4_imu_obstacle_only.launch.py`
- ✅ RViz varsayılan olarak kapalı: `use_rviz:=false`
- ✅ Açıklama eklendi: "IMU Bridge + Obstacle Distance Publisher - Haritalama YOK"

---

## 📋 SİSTEM MİMARİSİ

### Topic Akışı

#### 1. IMU Verisi (PX4 → ROS2)
```
PX4 (/fmu/out/sensor_combined, /fmu/out/vehicle_attitude)
  ↓
px4_to_imu_bridge
  ↓
ROS2 (/imu/data)
```

**Node:** `px4_to_imu_bridge`  
**Package:** `enelsis_px4_bridge`  
**Input Topics:**
- `/fmu/out/sensor_combined` (px4_msgs/SensorCombined)
- `/fmu/out/vehicle_attitude` (px4_msgs/VehicleAttitude)

**Output Topic:**
- `/imu/data` (sensor_msgs/Imu, frame_id: `imu_link`)

---

#### 2. Obstacle Distance (ROS2 → PX4)
```
ROS2 (/scan - sensor_msgs/LaserScan)
  ↓
scan_to_obstacle_distance
  ↓
PX4 (/fmu/in/obstacle_distance - px4_msgs/ObstacleDistance)
```

**Node:** `scan_to_obstacle_distance`  
**Package:** `px4_obstacle_publisher`  
**Input Topic:**
- `/scan` (sensor_msgs/LaserScan, frame_id: `laser_frame`)

**Output Topic:**
- `/fmu/in/obstacle_distance` (px4_msgs/ObstacleDistance)

**Parametreler:**
- `fov_deg`: 180.0 (Field of view)
- `bin_deg`: 5.0 (Bin size)
- `invert_angle`: true (LaserScan CCW → PX4 CW)
- `yaw_offset_deg`: 0.0

---

## 🚀 KULLANIM

### Sistem Başlatma

```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

Bu script:
1. ✅ MicroXRCEAgent'ı başlatır
2. ✅ ROS2 launch'ı başlatır (`px4_imu_obstacle_only.launch.py`)
3. ✅ IMU bridge'i başlatır
4. ✅ Obstacle bridge'i başlatır
5. ✅ YDLIDAR driver'ı başlatır
6. ✅ RViz'i başlatmaz (QGC çakışmasını önlemek için)

---

### Kontrol Komutları

#### 1. IMU Verisi Kontrol
```bash
source /opt/ros/humble/setup.bash
source ~/px4_lidar_slam_ws/install/setup.bash

# IMU topic'i geliyor mu?
ros2 topic hz /imu/data

# IMU verisi içeriği
ros2 topic echo /imu/data
```

**Beklenen:** ≥50 Hz

---

#### 2. Obstacle Distance Kontrol
```bash
# Obstacle distance topic'i geliyor mu?
ros2 topic hz /fmu/in/obstacle_distance

# Obstacle distance verisi içeriği
ros2 topic echo /fmu/in/obstacle_distance
```

**Beklenen:** ~5-10 Hz (LiDAR scan rate'e bağlı)

---

#### 3. PX4 Topic'leri Kontrol
```bash
# PX4'ten topic'ler geliyor mu?
ros2 topic list | grep fmu/out

# Sensor combined kontrol
ros2 topic hz /fmu/out/sensor_combined
```

**Beklenen:** En az 5-10 PX4 topic'i görünmeli

---

#### 4. Node Durumu Kontrol
```bash
# Tüm node'lar çalışıyor mu?
ros2 node list

# Beklenen node'lar:
# - /px4_to_imu_bridge
# - /scan_to_obstacle_distance
# - /ydlidar_ros2_driver_node
# - /robot_state_publisher
```

---

## ⚠️ ÖNEMLİ NOTLAR

### 1. QGC Çakışması
- **RViz varsayılan olarak kapalı** (QGC çakışmasını önlemek için)
- QGC açıkken RViz başlatma (QGC kapanabilir)
- QGC kapalıyken RViz başlatmak için: `use_rviz:=true`

### 2. IMU Verisi QGC'de Görünmüyor
**Neden:** PX4 tarafında parametre sorunu olabilir.

**Kontrol:**
- QGC → Parameters → `UXRCE_DDS_CFG = 102` (TELEM2)
- QGC → Parameters → `SER_TEL2_BAUD = 921600`
- QGC → Parameters → `MAV_1_CONFIG = 0` (TELEM2'de MAVLink kapalı)

**Çözüm:** PX4'ü reboot et ve QGC tarafını düzelt.

### 3. Haritalama YOK
**Bu launch dosyası sadece IMU + Obstacle için!**
- SLAM yok
- RF2O yok
- EKF yok
- Haritalama yok

**Haritalama için:** `full_mapping.launch.py` kullan (ama QGC çakışması olabilir)

---

## 🔍 SORUN GİDERME

### Sorun 1: IMU Verisi Gelmiyor

**Kontrol:**
```bash
# PX4 topic'leri geliyor mu?
ros2 topic list | grep fmu/out

# Sensor combined geliyor mu?
ros2 topic hz /fmu/out/sensor_combined
```

**Çözüm:**
1. PX4 tarafında `uxrce_dds_client` çalışıyor mu? (QGC'de kontrol)
2. MicroXRCEAgent çalışıyor mu? (`ps aux | grep MicroXRCEAgent`)
3. PX4 parametreleri doğru mu? (QGC'de kontrol)

---

### Sorun 2: Obstacle Distance Gönderilmiyor

**Kontrol:**
```bash
# /scan geliyor mu?
ros2 topic hz /scan

# Obstacle bridge çalışıyor mu?
ros2 node list | grep scan_to_obstacle_distance
```

**Çözüm:**
1. YDLIDAR çalışıyor mu? (`ros2 node list | grep ydlidar`)
2. `/scan` topic'i geliyor mu?
3. Obstacle bridge node'u çalışıyor mu?

---

### Sorun 3: QGC Kapanıyor

**Çözüm:**
1. RViz'i kapat: `use_rviz:=false` (varsayılan)
2. QGC → Settings → Comm Links → Auto Reconnect: Açık
3. QGC → Parameters → `MAV_1_CONFIG = 0` (TELEM2'de MAVLink kapalı)

---

## 📝 SONUÇ

✅ **IMU Bridge:** PX4'ten IMU verisi alıyor → `/imu/data`  
✅ **Obstacle Bridge:** `/scan` → `/fmu/in/obstacle_distance`  
✅ **RViz:** Opsiyonel (QGC çakışmasını önlemek için)  
✅ **Haritalama:** YOK (sadece IMU + Obstacle)

**Sistem hazır!** QGC tarafını düzeltince IMU verileri QGC'de görünecek.

---

**Son Güncelleme:** 2025-12-25  
**Durum:** PC/ROS2 tarafı düzeltildi, QGC tarafı bekleniyor

