# 🔧 TF Tree ve SLAM Düzeltme

**Tarih:** 2025-12-17  
**Sorunlar:**
1. "No transform from [base_footprint] to [map]" - TF tree eksik
2. Harita tek frame geliyor, devamı gelmiyor
3. Robot haritada hareket etmiyor

---

## ✅ TF TREE YAPISI

**Doğru TF Tree:**
```
map (SLAM Toolbox yayınlar)
  └── odom (EKF yayınlar: RF2O + IMU fusion)
        └── base_link (EKF yayınlar)
              ├── base_footprint (robot_state_publisher yayınlar - URDF'den)
              ├── laser_frame (robot_state_publisher yayınlar - URDF'den)
              └── imu_link (robot_state_publisher yayınlar - URDF'den)
```

**Veri Akışı:**
1. **RF2O** → `/rf2o/odom` (x, y position)
2. **IMU** → `/imu/data` (yaw orientation)
3. **EKF** → RF2O + IMU fusion → `odom -> base_link` TF yayınlar
4. **SLAM Toolbox** → `/scan` + `odom -> base_link` TF → `map -> odom` TF yayınlar
5. **robot_state_publisher** → URDF → `base_footprint -> base_link`, `base_link -> laser_frame`, `base_link -> imu_link` TF yayınlar

---

## ✅ YAPILAN DÜZELTMELER

### 1. SLAM Toolbox Config (slam_toolbox.yaml)

**Harita Güncelleme Parametreleri:**
```yaml
map_update_interval: 0.5  # Her 0.5 saniyede bir harita güncelle (sürekli büyüsün)
minimum_travel_distance: 0.05  # 5cm hareket yeterli
minimum_travel_heading: 0.1  # 0.1 rad (yaklaşık 6 derece) dönüş yeterli
minimum_time_interval: 0.1  # Her 100ms'de bir kontrol
```

**Neden:**
- Önceki değerler çok düşüktü (0.01, 0.01) - bu SLAM Toolbox'ı aşırı yükleyebilir
- 0.5 saniye interval harita sürekli büyümesi için yeterli
- 5cm minimum hareket makul bir değer

---

## 🔍 SORUN GİDERME

### 1. TF Tree Kontrolü

```bash
# TF tree'yi görselleştir
ros2 run tf2_tools view_frames
evince frames.pdf

# TF'leri kontrol et
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_footprint base_link
```

**Beklenen Çıktı:**
- `map -> odom`: SLAM Toolbox yayınlar (robot hareket ettikçe değişir)
- `odom -> base_link`: EKF yayınlar (RF2O + IMU fusion)
- `base_footprint -> base_link`: robot_state_publisher yayınlar (sabit, URDF'den)

### 2. Odometry Kontrolü

```bash
# RF2O odometry
ros2 topic echo /rf2o/odom --once

# EKF filtered odometry
ros2 topic echo /odometry/filtered --once

# IMU
ros2 topic echo /imu/data --once
```

**Beklenen:**
- `/rf2o/odom`: x, y position (yaw yok - IMU'dan gelecek)
- `/imu/data`: yaw orientation, yaw angular velocity
- `/odometry/filtered`: RF2O + IMU fusion (x, y, yaw)

### 3. SLAM Toolbox Kontrolü

```bash
# SLAM Toolbox node'u çalışıyor mu?
ros2 node list | grep slam

# Map topic'i geliyor mu?
ros2 topic echo /map --once

# Map info
ros2 topic info /map
```

**Beklenen:**
- `/map` topic'i gelmeli (nav_msgs/OccupancyGrid)
- Map sürekli güncellenmeli (robot hareket ettikçe)

### 4. Scan Kontrolü

```bash
# Scan geliyor mu?
ros2 topic echo /scan --once

# Scan frequency
ros2 topic hz /scan
```

**Beklenen:**
- `/scan` topic'i gelmeli (sensor_msgs/LaserScan)
- Frequency: ~10 Hz (YDLIDAR G2 için)

---

## ⚠️ YAYGIN SORUNLAR

### 1. "No transform from [base_footprint] to [map]"

**Neden:**
- SLAM Toolbox `map -> odom` yayınlamıyor
- EKF `odom -> base_link` yayınlamıyor
- robot_state_publisher `base_footprint -> base_link` yayınlamıyor

**Çözüm:**
```bash
# Tüm node'ları kontrol et
ros2 node list

# TF tree'yi kontrol et
ros2 run tf2_tools view_frames

# EKF çalışıyor mu?
ros2 topic echo /odometry/filtered --once

# SLAM Toolbox çalışıyor mu?
ros2 topic echo /map --once
```

### 2. Harita Tek Frame Geliyor

**Neden:**
- Odometry gelmiyor (RF2O veya IMU çalışmıyor)
- Scan gelmiyor (YDLIDAR çalışmıyor)
- SLAM Toolbox config yanlış

**Çözüm:**
```bash
# Odometry kontrolü
ros2 topic hz /rf2o/odom
ros2 topic hz /imu/data
ros2 topic hz /odometry/filtered

# Scan kontrolü
ros2 topic hz /scan

# SLAM Toolbox log'larını kontrol et
ros2 topic echo /map --once
```

### 3. Robot Haritada Hareket Etmiyor

**Neden:**
- TF tree eksik (`map -> odom` veya `odom -> base_link` yok)
- Odometry gelmiyor
- RViz'de fixed frame yanlış

**Çözüm:**
```bash
# TF tree kontrolü
ros2 run tf2_ros tf2_echo map base_link

# RViz'de Fixed Frame: map olmalı
# Robot modeli görünmeli
```

---

## 🚀 TEST ETME

### 1. Sistemi Başlat
```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

### 2. TF Tree Kontrolü
```bash
ros2 run tf2_tools view_frames
evince frames.pdf
```

### 3. Odometry Kontrolü
```bash
ros2 topic echo /odometry/filtered --once
```

### 4. Harita Kontrolü
```bash
ros2 topic echo /map --once
```

### 5. Robot Hareket Ettirme
- Robot'u hareket ettirin
- RViz'de harita büyümeli
- Robot modeli haritada hareket etmeli

---

**Son Güncelleme:** 2025-12-17  
**Durum:** ✅ Düzeltmeler yapıldı, test edilmeyi bekliyor

