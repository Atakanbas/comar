# 🔧 TF Ağacı ve Sistem Düzeltmeleri

**Tarih:** 2025-12-17  
**Durum:** ✅ Covariance Fixer eklendi, EKF config güncellendi

---

## ✅ YAPILAN DÜZELTMELER

### 1. Covariance Fixer Node
**Dosya:** `src/enelsis_bringup/scripts/cov_fixer.py`

**Görev:**
- RF2O odometry covariance'larını düzeltir (0 olanları makul değerlerle doldurur)
- IMU covariance'larını düzeltir

**Input:**
- `/rf2o/odom` (nav_msgs/Odometry)
- `/imu/data` (sensor_msgs/Imu)

**Output:**
- `/rf2o/odom_cov` (nav_msgs/Odometry, covariance düzeltilmiş)
- `/imu/data_cov` (sensor_msgs/Imu, covariance düzeltilmiş)

**Covariance Değerleri:**
- RF2O pose: x, y = 0.02² m², yaw = 0.05² rad²
- RF2O twist: vx, vy = 0.05² (m/s)², vyaw = 0.05² (rad/s)²
- IMU gyro z: 0.02² (rad/s)²

### 2. EKF Config Güncellendi
**Dosya:** `src/enelsis_bringup/config/ekf.yaml`

**Değişiklikler:**
- `odom0: /rf2o/odom_cov` (covariance fixer'dan gelen topic)
- `imu0: /imu/data_cov` (covariance fixer'dan gelen topic)
- `imu0_config`: Sadece vyaw (gyro z) kullanılıyor (en az riskli kombinasyon)
- `imu0_remove_gravitational_acceleration: false` (accel kullanmıyoruz)
- `process_noise_covariance` eklendi (kaba stabilite desteği)

**EKF Sensor Fusion:**
- RF2O'dan: x, y, yaw, vx, vy, vyaw
- IMU'dan: SADECE vyaw (gyro z)

### 3. Launch Dosyası Güncellendi
**Dosya:** `src/enelsis_bringup/launch/full_mapping.launch.py`

**Eklenen:**
- Covariance fixer node eklendi
- Tüm node'lar için detaylı açıklamalar eklendi

---

## 📋 TF AĞACI (Hedef)

```
map (SLAM Toolbox)
  └── odom (EKF)
        └── base_link (EKF)
              ├── base_footprint (robot_state_publisher - static)
              ├── laser_frame (robot_state_publisher - static)
              └── imu_link (robot_state_publisher - static)
```

**TF Yayınlayan Node'lar:**
1. **SLAM Toolbox**: `map -> odom` (odometry'yi TF'den okur: `odom -> base_link`)
2. **EKF (robot_localization)**: `odom -> base_link` (RF2O + IMU fusion)
3. **robot_state_publisher**: `base_footprint -> base_link -> laser_frame, imu_link` (static TF)

**RF2O TF Yayınlamaz:**
- `publish_tf: false` (EKF ile çakışmayı önlemek için)

---

## 🔍 KONTROL KOMUTLARI

### Topic Kontrolü
```bash
# RF2O odometry
ros2 topic hz /rf2o/odom
ros2 topic echo /rf2o/odom -n 1

# RF2O odometry (covariance düzeltilmiş)
ros2 topic hz /rf2o/odom_cov
ros2 topic echo /rf2o/odom_cov -n 1

# IMU
ros2 topic hz /imu/data
ros2 topic echo /imu/data -n 1

# IMU (covariance düzeltilmiş)
ros2 topic hz /imu/data_cov
ros2 topic echo /imu/data_cov -n 1

# EKF filtered odometry
ros2 topic hz /odometry/filtered
ros2 topic echo /odometry/filtered -n 1

# Map
ros2 topic hz /map
ros2 topic echo /map -n 1
```

### TF Kontrolü
```bash
# map -> odom (SLAM Toolbox)
ros2 run tf2_ros tf2_echo map odom

# odom -> base_link (EKF)
ros2 run tf2_ros tf2_echo odom base_link

# base_link -> laser_frame (static)
ros2 run tf2_ros tf2_echo base_link laser_frame

# base_link -> imu_link (static)
ros2 run tf2_ros tf2_echo base_link imu_link

# TF tree görselleştirme
ros2 run tf2_tools view_frames
evince frames.pdf
```

### Node Kontrolü
```bash
# Tüm node'lar
ros2 node list

# Covariance fixer
ros2 node info /cov_fixer

# EKF
ros2 node info /ekf_filter_node

# SLAM Toolbox
ros2 node info /slam_toolbox
```

---

## 🚀 TEST ADIMLARI

### 1. Sistemi Başlat
```bash
cd ~/px4_lidar_slam_ws
bash temizle_ve_baslat.sh
```

### 2. Topic'leri Kontrol Et
```bash
# RF2O odometry geliyor mu?
ros2 topic hz /rf2o/odom

# Covariance fixer çalışıyor mu?
ros2 topic hz /rf2o/odom_cov
ros2 topic hz /imu/data_cov

# EKF filtered odometry geliyor mu?
ros2 topic hz /odometry/filtered
```

### 3. TF'leri Kontrol Et
```bash
# EKF TF yayınlıyor mu?
ros2 run tf2_ros tf2_echo odom base_link

# SLAM Toolbox TF yayınlıyor mu?
ros2 run tf2_ros tf2_echo map odom
```

### 4. RViz'de Kontrol
- Fixed Frame: `map`
- RobotModel görünüyor mu?
- LaserScan görünüyor mu?
- Map görünüyor mu?
- Robot hareket ediyor mu?

---

## ⚠️ YAYGIN SORUNLAR

### 1. Covariance Fixer Çalışmıyor
**Neden:** Node başlamadı veya topic'ler gelmiyor  
**Çözüm:**
```bash
# Node çalışıyor mu?
ros2 node list | grep cov_fixer

# Topic'ler geliyor mu?
ros2 topic list | grep cov
```

### 2. EKF TF Yayınlamıyor
**Neden:** RF2O veya IMU odometry gelmiyor  
**Çözüm:**
- RF2O odometry kontrolü: `ros2 topic hz /rf2o/odom_cov`
- IMU kontrolü: `ros2 topic hz /imu/data_cov`
- EKF log'larını kontrol edin

### 3. SLAM Toolbox Harita Üretmiyor
**Neden:** Odometry gelmiyor veya TF eksik  
**Çözüm:**
- EKF filtered odometry kontrolü: `ros2 topic hz /odometry/filtered`
- TF tree kontrolü: `ros2 run tf2_tools view_frames`
- SLAM Toolbox log'larını kontrol edin

### 4. Robot Hareket Etmiyor
**Neden:** 
- RF2O odometry gelmiyor (scan bekliyor)
- EKF TF yayınlamıyor
- Covariance'lar 0 (EKF filtreyi bozuyor)

**Çözüm:**
- RF2O remapping kontrolü: `('laser_scan', '/scan')`
- Covariance fixer çalışıyor mu kontrol edin
- EKF log'larını kontrol edin

---

**Son Güncelleme:** 2025-12-17  
**Durum:** ✅ Covariance fixer eklendi, EKF config güncellendi, test edilmeyi bekliyor

