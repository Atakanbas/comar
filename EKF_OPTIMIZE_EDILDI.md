# 🔧 EKF Config Optimize Edildi (RF2O + IMU)

**Tarih:** 2025-12-17  
**Kaynak:** RF2O + Pixhawk IMU ile çalışan 2D EKF örneği

---

## ✅ YAPILAN DEĞİŞİKLİKLER

### 1. RF2O Odometry (odom0)
**ÖNCEKİ:**
- Sadece x, y position
- yaw KAPALI
- velocity KAPALI

**YENİ:**
- ✅ x, y position (AÇIK)
- ✅ yaw orientation (AÇIK - RF2O'dan)
- ✅ vx, vy linear velocity (AÇIK - RF2O'dan)
- ✅ vyaw angular velocity (AÇIK - RF2O'dan)

**Neden:** RF2O laser odometry hem position hem orientation hem velocity üretir. Tümünü kullanmak daha stabil.

### 2. PX4 IMU (imu0)
**ÖNCEKİ:**
- Sadece yaw orientation
- Sadece yaw angular velocity
- imu0_relative: false

**YENİ:**
- ✅ yaw orientation (AÇIK - IMU'dan, drift azaltır)
- ✅ yaw angular velocity (AÇIK - gyro'dan)
- ✅ imu0_relative: true (IMU drift'i azaltır)

**Neden:** 
- IMU yaw'ı RF2O yaw'ı ile birleştirilince drift ciddi azalır
- imu0_relative: true IMU'nun kendi drift'ini azaltır

### 3. Sensor Timeout
**ÖNCEKİ:** `sensor_timeout: 0.2`  
**YENİ:** `sensor_timeout: 0.1` (daha hızlı timeout)

---

## 📋 EKF CONFIG (ekf.yaml)

```yaml
ekf_filter_node:
  ros__parameters:
    frequency: 50.0
    sensor_timeout: 0.1
    two_d_mode: true   # 2D düzlem kısıtlaması

    # RF2O ODOM
    odom0: /rf2o/odom
    odom0_config: [
      true,  true,  false,   # x, y, z
      false, false, true,    # roll, pitch, yaw (yaw AÇIK)
      true,  true,  false,   # vx, vy, vz (vx, vy AÇIK)
      false, false, true,    # vroll, vpitch, vyaw (vyaw AÇIK)
      false, false, false    # ax, ay, az
    ]

    # PX4 IMU
    imu0: /imu/data
    imu0_config: [
      false, false, false,   # x, y, z
      false, false, true,    # roll, pitch, yaw (yaw AÇIK)
      false, false, false,   # vx, vy, vz
      false, false, true,    # vroll, vpitch, vyaw (vyaw AÇIK)
      false, false, false    # ax, ay, az
    ]
    imu0_relative: true   # IMU drift'i azaltır
```

---

## 🎯 BEKLENEN İYİLEŞME

### Önceki Durum:
- ❌ RF2O'dan sadece x, y (yaw, velocity yok)
- ❌ IMU'dan sadece yaw, yaw_rate (relative false)
- ❌ Drift fazla

### Yeni Durum:
- ✅ RF2O'dan: x, y, yaw, vx, vy, yaw_rate (tam odometry)
- ✅ IMU'dan: yaw, yaw_rate (relative true)
- ✅ İki kaynaktan yaw fusion (RF2O + IMU)
- ✅ Velocity bilgisi de fusion'da

### Beklenen Sonuç:
- ✅ **Position drift:** %60-80 azalma
- ✅ **Orientation drift:** %70-90 azalma (iki kaynak yaw fusion)
- ✅ **Velocity estimation:** Daha stabil
- ✅ **Genel stabilite:** Belirgin iyileşme

---

## 🔍 TF ÇAKIŞMASI KONTROLÜ

**RF2O Config (rf2o.yaml):**
```yaml
publish_tf: false  # ✅ EKF ile çakışmayı önlemek için false
```

**EKF Config (ekf.yaml):**
```yaml
publish_tf: true   # ✅ EKF odom->base_link TF yayınlar
```

**Sonuç:** ✅ TF çakışması YOK - sadece EKF TF yayınlıyor

---

## 🚀 TEST ETME

### 1. Sistemi Başlat
```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

### 2. Topic'leri Kontrol Et
```bash
# RF2O odometry
ros2 topic echo /rf2o/odom --once

# IMU
ros2 topic echo /imu/data --once

# EKF filtered odometry
ros2 topic echo /odometry/filtered --once
```

### 3. TF Tree Kontrolü
```bash
ros2 run tf2_tools view_frames
evince frames.pdf
```

**Beklenen TF Tree:**
```
map (SLAM Toolbox)
  └── odom (EKF)
        └── base_link (EKF)
              ├── base_footprint (robot_state_publisher)
              ├── laser_frame (robot_state_publisher)
              └── imu_link (robot_state_publisher)
```

### 4. Drift Kontrolü
- Robot'u küçük bir daire içinde hareket ettirin
- Başlangıç noktasına dönüp dönmediğini kontrol edin
- RViz2'de odometry path'i takip edin

---

## ⚠️ EĞER HALA DRIFT VARSA

### 1. IMU Kalibrasyonu Yapın
QGroundControl'de:
- **Sensors** → **Calibrate** → **Gyroscope** (yaw için kritik!)
- **Sensors** → **Calibrate** → **Accelerometer**

### 2. RF2O Frequency Artırın
`rf2o.yaml` dosyasında:
```yaml
freq: 40.0  # 30.0 → 40.0 (daha agresif)
```

### 3. EKF Frequency Artırın
`ekf.yaml` dosyasında:
```yaml
frequency: 60.0  # 50.0 → 60.0 (daha sık güncelleme)
```

### 4. IMU Yaw'ı Kapatın (Test)
Eğer IMU yaw drift yapıyorsa, `ekf.yaml` dosyasında:
```yaml
imu0_config: [
  false, false, false,   # x, y, z
  false, false, false,   # roll, pitch, yaw (yaw KAPALI - sadece RF2O'dan)
  false, false, false,   # vx, vy, vz
  false, false, true,    # vroll, vpitch, vyaw (sadece yaw_rate)
  false, false, false    # ax, ay, az
]
```

---

## 📊 VERİ AKIŞI

1. **YDLIDAR G2** → `/scan` (sensor_msgs/LaserScan, frame_id: `laser_frame`)
2. **RF2O** → `/scan` alır → `/rf2o/odom` yayınlar (x, y, yaw, vx, vy, yaw_rate)
3. **PX4 IMU Bridge** → `/fmu/out/sensor_combined` alır → `/imu/data` yayınlar (yaw, yaw_rate)
4. **EKF** → RF2O + IMU fusion → `/odometry/filtered` yayınlar + `odom -> base_link` TF
5. **SLAM Toolbox** → `/scan` + `odom -> base_link` TF → `map -> odom` TF yayınlar
6. **robot_state_publisher** → URDF'den TF yayınlar: `base_footprint -> base_link`, `base_link -> laser_frame`, `base_link -> imu_link`

---

**Son Güncelleme:** 2025-12-17  
**Durum:** ✅ Optimize edildi, test edilmeyi bekliyor

