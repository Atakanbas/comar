# 🔧 TF ve SLAM Düzeltme Dokümantasyonu

**Tarih:** 2025-12-26  
**Yedek:** `backups/tf_slam_fix_20251226_014013/`

---

## 📋 YAPILAN DÜZELTMELER

### 1. SLAM Toolbox Config (`slam_toolbox.yaml`)

**Değişiklik:**
```yaml
publish_tf: true  # KRİTİK: map→odom TF yayınlamak için true olmalı
```

**Neden:**
- `publish_tf: false` ise `map → odom` TF oluşmaz
- RViz'de "map sabit" hissi kayar
- Scan'ler map'e oturmaz

**Beklenen:**
- `slam_toolbox` node'u `map → odom` TF yayınlar
- RViz'de map sabit kalır, robot dönünce robot + scan döner

---

### 2. EKF Config (`ekf.yaml`)

**Kontrol:**
- ✅ `publish_tf: true` (zaten mevcut)
- ✅ `world_frame: odom` (zaten mevcut)
- ✅ `map_frame: map`
- ✅ `odom_frame: odom`
- ✅ `base_link_frame: base_link`

**Beklenen TF Zinciri:**
```
slam_toolbox:     map → odom
ekf_filter_node:  odom → base_link
static TF:        base_link → laser_frame
```

---

### 3. IMU Bridge (`px4_to_imu_bridge.py`)

**Kontrol:**
- ✅ FRD → FLU dönüşümü zaten mevcut:
  ```python
  imu.angular_velocity.x = gx   # x aynı kalır
  imu.angular_velocity.y = -gy  # y ters çevrilir
  imu.angular_velocity.z = -gz  # z ters çevrilir
  ```

**Neden Önemli:**
- PX4 body frame: FRD (Forward-Right-Down)
- ROS base_link: FLU (Forward-Left-Up)
- Yanlış dönüşüm → yaw ters → harita döner

---

### 4. Obstacle Distance Config (`px4_obstacle_publisher.yaml`)

**Değişiklikler:**
```yaml
# YDLIDAR G2 için tipik değerler
min_cm: 10
max_cm: 1600

# Quantile kullan (gürültü azaltma)
use_quantile: true
quantile: 0.15  # 15th percentile (outlier önleme)

# 10 Hz sabit publish rate (PX4 için yeterli)
publish_hz: 10.0
```

**Önceki Değerler:**
- `min_cm: 0` (otomatik)
- `max_cm: 0` (otomatik)
- `use_quantile: false` (minimum kullanıyordu)
- `publish_hz: 0.0` (her scan'de publish)

**Neden:**
- `min_cm/max_cm`: YDLIDAR G2 limitlerine göre sabitlendi
- `use_quantile: true`: Outlier'ları filtreler, anlık fren önler
- `quantile: 0.15`: 15th percentile (en küçük %15) kullanır
- `publish_hz: 10.0`: Sabit 10 Hz (PX4 için yeterli, CPU tasarrufu)

---

### 5. RViz Config (`enelsis_mapping.rviz`)

**Kontrol:**
- ✅ LaserScan Decay Time: 0.1 (zaten mevcut)
- ✅ LaserScan Queue Size: 1
- ✅ LaserScan Size (m): 0.02

**Neden:**
- Decay Time = 0.1: Eski scan'ler birikmez, "dönüyor" hissi önlenir
- Queue Size = 1: Sadece son scan gösterilir
- Size (m) = 0.02: Küçük noktalar, net görüntü

---

## ✅ DOĞRULAMA

### Doğrulama Scripti

```bash
bash dogrulama_tf_slam.sh
```

Bu script kontrol eder:
1. ✅ TF zinciri (map→odom, odom→base_link, base_link→laser_frame)
2. ✅ Topic frekansları (/scan, /map, /tf, /odometry/filtered)
3. ✅ Frame ID'leri (/scan.frame_id, /map.frame_id)
4. ✅ Node parametreleri (publish_tf, world_frame)
5. ✅ Obstacle distance (topic, frekans, format)
6. ✅ TF çakışmaları (birden fazla publisher kontrolü)

### Manuel Kontrol Komutları

#### TF Kontrolü
```bash
# map → odom
ros2 run tf2_ros tf2_echo map odom

# odom → base_link
ros2 run tf2_ros tf2_echo odom base_link

# base_link → laser_frame
ros2 run tf2_ros tf2_echo base_link laser_frame
```

#### Topic Frekansları
```bash
ros2 topic hz /scan
ros2 topic hz /map
ros2 topic hz /tf
ros2 topic hz /odometry/filtered
ros2 topic hz /fmu/in/obstacle_distance
```

#### Frame ID Kontrolü
```bash
ros2 topic echo -n 1 /scan | grep frame_id
ros2 topic echo -n 1 /map | grep frame_id
```

#### Node Parametreleri
```bash
# SLAM Toolbox
ros2 param get /slam_toolbox publish_tf
ros2 param get /slam_toolbox map_frame
ros2 param get /slam_toolbox odom_frame
ros2 param get /slam_toolbox base_frame

# EKF
ros2 param get /ekf_filter_node publish_tf
ros2 param get /ekf_filter_node world_frame
ros2 param get /ekf_filter_node map_frame
ros2 param get /ekf_filter_node odom_frame
ros2 param get /ekf_filter_node base_link_frame
```

#### Obstacle Distance Format
```bash
ros2 topic echo -n 1 /fmu/in/obstacle_distance | grep -E "increment|angle_offset|min_distance|max_distance"
```

**Beklenen:**
- `increment: 5.0`
- `angle_offset: -90.0`
- `min_distance: 10`
- `max_distance: 1600`

---

## 🎯 BEKLENEN DAVRANIŞ

### RViz'de

**Fixed Frame = map iken:**

1. **Map sabit kalır:**
   - Occupancy grid aynı yerde kalır
   - Duvarlar aynı pozisyonda görünür

2. **Robot dönünce:**
   - Robot model döner
   - LaserScan noktaları döner
   - Ama scan çevreye oturur (duvarlar aynı yerde kalır)

3. **Scan çevreye oturur:**
   - LaserScan noktaları duvarlara oturur
   - Saçak/starburst minimal olur
   - Harita sabit, scan doğru pozisyonda

### TF Zinciri

```
map (sabit)
  ↓ (slam_toolbox yayınlar)
odom (EKF world frame)
  ↓ (ekf_filter_node yayınlar)
base_link (robot gövdesi)
  ↓ (static TF)
laser_frame (LiDAR)
```

**Kurallar:**
- Sadece `slam_toolbox` `map → odom` yayınlar
- Sadece `ekf_filter_node` `odom → base_link` yayınlar
- Çakışma yok!

### Obstacle Distance

- **Topic:** `/fmu/in/obstacle_distance`
- **Frequency:** 10 Hz (sabit)
- **Format:** 
  - FOV: 180° (-90° to +90°)
  - Bin size: 5° (36 bins)
  - Distance unit: cm
  - Quantile: 15th percentile (outlier önleme)

---

## 🔍 SORUN GİDERME

### Sorun 1: Map Robotla Birlikte Dönüyor

**Belirtiler:**
- RViz'de map robotla birlikte dönüyor
- Scan duvarlara oturmuyor

**Kontrol:**
```bash
# 1. SLAM Toolbox publish_tf kontrolü
ros2 param get /slam_toolbox publish_tf
# Beklenen: true

# 2. map → odom TF var mı?
ros2 run tf2_ros tf2_echo map odom
# Beklenen: TF gelmeli

# 3. TF çakışması var mı?
ros2 topic info /tf
# Beklenen: map→odom için 1 publisher
```

**Çözüm:**
- `slam_toolbox.yaml` içinde `publish_tf: true` olmalı
- Sadece `slam_toolbox` `map → odom` yayınlamalı (çakışma yok)

---

### Sorun 2: Yaw Ters (Robot Sola Dönerken Yaw Azalıyor)

**Belirtiler:**
- Robot sola (CCW) dönerken yaw azalıyor
- Beklenen: Robot sola dönerken yaw artmalı (pozitif CCW)

**Test:**
```bash
# Robotu yerinde sola (CCW) döndür
ros2 run tf2_ros tf2_echo odom base_link
# Yaw artmalı (pozitif)
```

**Çözüm:**
- IMU bridge'de FRD → FLU dönüşümü kontrol et
- `angular_velocity.z = -gz` olmalı (zaten mevcut)

---

### Sorun 3: Obstacle Distance Format Yanlış

**Belirtiler:**
- `increment` veya `angle_offset` yanlış
- PX4 mesajı kabul etmiyor

**Kontrol:**
```bash
ros2 topic echo -n 1 /fmu/in/obstacle_distance | grep -E "increment|angle_offset"
```

**Beklenen:**
- `increment: 5.0`
- `angle_offset: -90.0`

**Çözüm:**
- `px4_obstacle_publisher.yaml` içinde:
  - `fov_deg: 180.0`
  - `bin_deg: 5.0`
  - `invert_angle: true`

---

### Sorun 4: TF Çakışması

**Belirtiler:**
- Birden fazla node aynı TF'yi yayınlıyor
- TF tree kararsız

**Kontrol:**
```bash
# Hangi node'lar TF yayınlıyor?
ros2 topic info /tf

# map → odom için kaç publisher?
# odom → base_link için kaç publisher?
```

**Çözüm:**
- Sadece `slam_toolbox` `map → odom` yayınlamalı
- Sadece `ekf_filter_node` `odom → base_link` yayınlamalı
- RF2O: `publish_tf: false` olmalı (zaten mevcut)

---

## 📝 ÖZET

### Yapılan Değişiklikler

1. ✅ **SLAM Toolbox:** `publish_tf: true` eklendi
2. ✅ **EKF:** Zaten doğru (`publish_tf: true`, `world_frame: odom`)
3. ✅ **IMU Bridge:** FRD → FLU dönüşümü zaten mevcut
4. ✅ **Obstacle Distance:** Parametreler standardize edildi
   - `min_cm: 10`, `max_cm: 1600`
   - `use_quantile: true`, `quantile: 0.15`
   - `publish_hz: 10.0`
5. ✅ **RViz:** Decay Time zaten doğru (0.1)

### Beklenen Sonuç

- ✅ RViz Fixed Frame = map: map sabit, robot dönünce robot + scan döner
- ✅ Scan çevreye oturur (duvarlar aynı yerde kalır)
- ✅ TF zinciri doğru (map→odom→base_link→laser_frame)
- ✅ TF çakışması yok
- ✅ `/fmu/in/obstacle_distance` 10 Hz yayınlanıyor
- ✅ Obstacle distance format doğru (increment=5.0, angle_offset=-90.0)

---

**Son Güncelleme:** 2025-12-26  
**Durum:** Tüm düzeltmeler tamamlandı ✅
