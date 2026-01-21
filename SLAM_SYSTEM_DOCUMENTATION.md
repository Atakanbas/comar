# 🚀 RF2O + IMU Fusion + SLAM Toolbox - Production System

**ROS2 Humble | 2D LiDAR | RF2O Odometry | IMU Gyroscope | robot_localization EKF | slam_toolbox**

---

## 📋 SİSTEM MİMARİSİ

### Sensor Fusion Stratejisi
- **RF2O (Laser Odometry)**: Translation (x, y, vx, vy) için **GÜÇLÜ** → Kullanılıyor
- **RF2O (Laser Odometry)**: Rotation (yaw, vyaw) için **ZAYIF** → **KAPALI**
- **IMU (Gyroscope)**: Angular velocity (vyaw) için **GÜÇLÜ** → Kullanılıyor
- **IMU (Gyroscope)**: Translation için **ZAYIF** → **KAPALI**

### Pipeline
```
YDLIDAR G2 → /scan (laser_frame)
    ↓
RF2O → /rf2o/odom (odom → base_link)
    ↓
Covariance Fixer → /rf2o/odom_cov
    ↓
PX4 IMU Bridge → /imu/data (imu_link)
    ↓
Covariance Fixer → /imu/data_cov
    ↓
EKF (robot_localization) → /odometry/filtered + TF: odom → base_link
    ↓
SLAM Toolbox → /map + TF: map → odom
```

### TF Chain
```
map → odom → base_link → laser_frame
                    \-> imu_link
```

---

## 📁 DOSYA YAPISI

### 1. EKF Config
**Path:** `src/enelsis_bringup/config/ekf.yaml`

**Özellikler:**
- `world_frame: odom` (KRİTİK: map değil!)
- `two_d_mode: true`
- RF2O: Sadece x, y, vx, vy fuse ediliyor
- IMU: Sadece vyaw fuse ediliyor
- Process noise optimize edilmiş

### 2. SLAM Toolbox Config
**Path:** `src/enelsis_bringup/config/slam_toolbox.yaml`

**Özellikler:**
- `odom_frame: odom` (EKF'den geliyor)
- `base_frame: base_link`
- Loop closure yumuşatılmış (map overlap önleme)
- Minimum travel thresholds optimize edilmiş

### 3. Covariance Fixer
**Path:** `src/enelsis_bringup/scripts/cov_fixer.py`

**Özellikler:**
- RF2O: x, y, vx, vy için düşük covariance (güçlü)
- RF2O: yaw, vyaw için yüksek covariance (kullanılmıyor)
- IMU: vyaw için çok düşük covariance (çok güçlü)

---

## 🚀 KULLANIM

### Tek Komutla Başlatma
```bash
cd ~/px4_lidar_slam_ws
bash run_slam_system.sh
```

### Sistem Doğrulama
```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash
bash validate_system.sh
```

### Manuel Başlatma
```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash
ros2 launch enelsis_bringup full_mapping.launch.py
```

---

## ✅ TEST SENARYOLARI

### 1. Yerinde Durma Testi (Drift Kontrolü)
```bash
# Robot yerinde dururken /odometry/filtered drift ediyor mu?
ros2 topic echo /odometry/filtered --once
# Beklenen: x, y, yaw değerleri sabit kalmalı (minimal drift)
```

### 2. Yerinde Yaw Döndürme Testi
```bash
# Robot sadece yerinde yaw döndürürken
ros2 topic echo /odometry/filtered --once
# Beklenen:
#   - x, y sabit kalmalı (RF2O translation güçlü)
#   - yaw düzgün değişmeli (IMU angular velocity güçlü)
```

### 3. Düz İleri Sürme Testi
```bash
# Robot düz ileri sürülürken
ros2 topic echo /odometry/filtered --once
# Beklenen:
#   - x düzgün artmalı (RF2O translation güçlü)
#   - y sabit kalmalı
#   - yaw sabit kalmalı (IMU angular velocity güçlü)
```

### 4. Kare Çizme Testi (Map Overlap)
```bash
# Robot kare çizerek başlangıç noktasına döner
ros2 topic echo /map --once
# Beklenen: Map üst üste binmeden kapanmalı (loop closure çalışıyor)
```

---

## 🔧 TROUBLESHOOTING

### Map Gelmiyor
1. **TF kontrolü:**
   ```bash
   ros2 run tf2_ros tf2_echo odom base_link
   ros2 run tf2_ros tf2_echo map odom
   ```

2. **SLAM Toolbox log kontrolü:**
   ```bash
   ros2 topic echo /rosout | grep slam_toolbox
   ```

3. **EKF çalışıyor mu:**
   ```bash
   ros2 node info /ekf_filter_node
   ros2 topic hz /odometry/filtered
   ```

### Drift Artıyor
1. **IMU covariance kontrolü:**
   ```bash
   ros2 topic echo /imu/data_cov --once | grep angular_velocity_covariance
   ```

2. **RF2O covariance kontrolü:**
   ```bash
   ros2 topic echo /rf2o/odom_cov --once | grep covariance
   ```

3. **Process noise ayarları:**
   - EKF config'de `process_noise_covariance` değerlerini kontrol et

### Dönmede Saçmalıyor
1. **IMU verileri geliyor mu:**
   ```bash
   ros2 topic hz /imu/data_cov
   ros2 topic echo /imu/data_cov --once | grep angular_velocity
   ```

2. **EKF IMU config:**
   ```bash
   ros2 param get /ekf_filter_node imu0_config
   # Beklenen: [false, false, false, false, false, false, false, false, true]
   ```

3. **RF2O yaw kapalı mı:**
   ```bash
   ros2 param get /ekf_filter_node odom0_config
   # Beklenen: yaw false olmalı (index 5)
   ```

---

## ⚠️ DRIFT VE ÇÖZÜM OPSİYONLARI

### Kaçınılmaz Drift Durumları

1. **Yaw Drift (Gyro-only)**
   - **Neden:** Sadece gyro kullanılıyor, mutlak yaw referansı yok
   - **Çözüm:** 
     - Pixhawk EKF2 attitude kullan (orientation fusion)
     - Magnetometer ekle (heading reference)
     - Visual odometry ekle (yaw correction)
     - GNSS heading kullan (outdoor)

2. **Translation Drift (RF2O)**
   - **Neden:** LiDAR odometry uzun mesafede birikir
   - **Çözüm:**
     - SLAM Toolbox loop closure (aktif)
     - Visual odometry ekle
     - GNSS ekle (outdoor)
     - Wheel odometry ekle (differential drive)

### Önerilen İyileştirmeler

1. **Pixhawk EKF2 Attitude Integration**
   - Pixhawk'tan `/fmu/out/vehicle_attitude` topic'ini kullan
   - Orientation (quaternion) fusion yap
   - Yaw drift'i azaltır

2. **Magnetometer Integration**
   - Pixhawk magnetometer'dan heading al
   - Mutlak yaw referansı sağlar
   - Indoor'da manyetik gürültüye dikkat

3. **Visual Odometry**
   - RGB-D veya stereo camera ekle
   - Yaw ve translation correction
   - Loop closure için görsel özellikler

4. **GNSS Integration (Outdoor)**
   - GPS/RTK ekle
   - Mutlak pozisyon referansı
   - Long-term drift'i sıfırlar

---

## 📊 PERFORMANS METRİKLERİ

### Beklenen Değerler

- **/scan Hz:** ≥ 8 Hz (RF2O için minimum)
- **/rf2o/odom_cov Hz:** ~10-30 Hz
- **/imu/data_cov Hz:** ~50-200 Hz
- **/odometry/filtered Hz:** ~50 Hz (EKF frequency)
- **/map Hz:** ~1-10 Hz (SLAM Toolbox)

### TF Rates

- **odom → base_link:** ~50 Hz (EKF)
- **map → odom:** ~1-10 Hz (SLAM Toolbox)
- **base_link → laser_frame:** Static (robot_state_publisher)
- **base_link → imu_link:** Static (robot_state_publisher)

---

## 📝 STATIC TF PUBLISHER (Gerekirse)

Eğer URDF'den static TF gelmiyorsa:

```bash
# Laser frame
ros2 run tf2_ros static_transform_publisher \
  0.15 0.0 0.12 0 0 0 \
  base_link laser_frame

# IMU frame
ros2 run tf2_ros static_transform_publisher \
  0.0 0.0 0.10 0 0 0 \
  base_link imu_link
```

**NOT:** Bu komutlar launch dosyasında `robot_state_publisher` tarafından otomatik yayınlanıyor.

---

## 🎯 SONUÇ

Bu sistem:
- ✅ RF2O translation'ı güçlü kullanıyor
- ✅ IMU rotation'ı güçlü kullanıyor
- ✅ EKF optimal fusion yapıyor
- ✅ SLAM Toolbox stabil map üretiyor
- ✅ TF ağacı hatasız kurulmuş

**Drift kaçınılmaz ama minimize edilmiş. Uzun vadeli çözümler için yukarıdaki önerilere bakın.**






