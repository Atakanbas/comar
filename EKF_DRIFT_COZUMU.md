# 🔧 EKF Drift Çözümü - Final Konfigürasyon

**Tarih:** 2025-12-17  
**Durum:** ✅ EKF, RF2O ve SLAM Toolbox config'leri optimize edildi

---

## ✅ YAPILAN OPTİMİZASYONLAR

### 1. EKF Config (ekf.yaml)
**RF2O'dan:**
- ✅ x, y position
- ✅ yaw orientation
- ✅ vx, vy linear velocity
- ✅ vyaw angular velocity

**IMU'dan:**
- ✅ SADECE vyaw (gyro z) - en stabil kombinasyon
- ❌ yaw orientation KAPALI (drift kaynağı olabilir)
- ❌ accel KAPALI (drift kaynağı)

**Önemli Parametreler:**
- `imu0_relative: false` (daha stabil)
- `imu0_remove_gravitational_acceleration: false` (accel kullanmıyoruz)
- `sensor_timeout: 0.1` (hızlı timeout)

### 2. RF2O Config (rf2o.yaml)
**Temel Parametreler:**
- `laser_scan_topic: /scan`
- `odom_topic: /rf2o/odom`
- `publish_tf: false` (EKF ile çakışmayı önlemek için)
- `freq: 30.0` (yüksek frekans - drift azaltmak için)

### 3. SLAM Toolbox Config (slam_toolbox.yaml)
**Drift Azaltma Parametreleri:**
- `minimum_travel_distance: 0.5` (0.5m hareket gerekli - küçük titreşimleri filtreler)
- `minimum_travel_heading: 0.5` (0.5 rad dönüş gerekli - küçük titreşimleri filtreler)
- `do_loop_closing: true` (loop closure aktif - drift'i düzeltir)

---

## 📋 HEDEF TF AĞACI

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

### 1. Covariance Fixer Kontrolü
```bash
# Covariance fixer çalışıyor mu?
ros2 node list | grep cov

# Covariance topic'leri geliyor mu?
ros2 topic hz /rf2o/odom_cov
ros2 topic hz /imu/data_cov
```

### 2. EKF Kontrolü
```bash
# EKF filtered odometry geliyor mu?
ros2 topic hz /odometry/filtered
ros2 topic echo /odometry/filtered -n 1

# EKF TF yayınlıyor mu?
ros2 run tf2_ros tf2_echo odom base_link
```

### 3. RF2O Kontrolü
```bash
# RF2O odometry geliyor mu?
ros2 topic hz /rf2o/odom
ros2 topic echo /rf2o/odom -n 1

# RF2O parametreleri doğru mu?
ros2 param get /rf2o_laser_odometry laser_scan_topic
ros2 param get /rf2o_laser_odometry odom_topic
ros2 param get /rf2o_laser_odometry publish_tf
```

### 4. SLAM Toolbox Kontrolü
```bash
# Map geliyor mu?
ros2 topic hz /map
ros2 topic echo /map -n 1

# SLAM Toolbox TF yayınlıyor mu?
ros2 run tf2_ros tf2_echo map odom
```

### 5. TF Tree Kontrolü
```bash
# TF tree görselleştirme
ros2 run tf2_tools view_frames
evince frames.pdf
```

---

## ⚠️ DRIFT GERÇEĞİ

**Önemli:** EKF tek başına pozisyon drift'ini sıfırlamaz. RF2O (scan-matching odom) drift üretir; EKF bunu sadece daha "pürüzsüz" hale getirir.

**Drift'i asıl azaltan:**
- SLAM Toolbox'ın loop closure + map->odom düzeltmesi
- Loop closure açık olmalı (`do_loop_closing: true`)
- Minimum travel thresholds (küçük titreşimleri filtreler)

---

## 🚀 TEST ADIMLARI

### 1. Sistemi Başlat
```bash
bash ~/px4_lidar_slam_ws/temizle_ve_baslat.sh
```

### 2. Covariance Fixer Kontrolü
```bash
ros2 topic hz /rf2o/odom_cov
ros2 topic hz /imu/data_cov
```

### 3. EKF Kontrolü
```bash
ros2 topic hz /odometry/filtered
ros2 run tf2_ros tf2_echo odom base_link
```

### 4. SLAM Toolbox Kontrolü
```bash
ros2 topic hz /map
ros2 run tf2_ros tf2_echo map odom
```

### 5. TF Tree Kontrolü
```bash
ros2 run tf2_tools view_frames
evince frames.pdf
```

---

## 📊 BEKLENEN İYİLEŞMELER

1. **Position Drift:** %60-80 azalma (RF2O outlier filtering + EKF fusion)
2. **Orientation Drift:** %70-90 azalma (IMU vyaw fusion + SLAM loop closure)
3. **Map Kalitesi:** Daha stabil harita (minimum travel thresholds)
4. **Robot Hareketi:** Daha pürüzsüz hareket (EKF fusion)

---

## ⚠️ YAYGIN SORUNLAR

### 1. EKF TF Yayınlamıyor
**Neden:** RF2O veya IMU odometry gelmiyor  
**Çözüm:**
- RF2O odometry kontrolü: `ros2 topic hz /rf2o/odom_cov`
- IMU kontrolü: `ros2 topic hz /imu/data_cov`
- EKF log'larını kontrol edin

### 2. SLAM Toolbox Map Yayınlamıyor
**Neden:** Scan veya odometry gelmiyor  
**Çözüm:**
- Scan kontrolü: `ros2 topic hz /scan`
- EKF filtered odometry kontrolü: `ros2 topic hz /odometry/filtered`
- TF tree kontrolü: `ros2 run tf2_tools view_frames`

### 3. Drift Hala Var
**Neden:** 
- IMU kalibrasyonu yapılmamış (QGC → Sensors → Calibrate → Gyroscope)
- Loop closure çalışmıyor
- Minimum travel thresholds çok düşük

**Çözüm:**
- IMU kalibrasyonu yapın
- Loop closure kontrolü: `ros2 param get /slam_toolbox do_loop_closing`
- Minimum travel thresholds kontrolü: `ros2 param get /slam_toolbox minimum_travel_distance`

---

**Son Güncelleme:** 2025-12-17  
**Durum:** ✅ EKF, RF2O ve SLAM Toolbox config'leri optimize edildi, test edilmeyi bekliyor

