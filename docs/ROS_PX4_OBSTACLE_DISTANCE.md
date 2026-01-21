# ROS2 → PX4 Obstacle Distance Pipeline

## 📋 Mimari Şema

```
YDLIDAR G2
    ↓
/scan (sensor_msgs/LaserScan)
    ↓
scan_to_obstacle_distance node
    ↓
/fmu/in/obstacle_distance (px4_msgs/ObstacleDistance)
    ↓
PX4 Autopilot (uXRCE-DDS)
    ↓
Obstacle Avoidance
```

## 🔌 Topic Listesi

### Input
- **`/scan`** (sensor_msgs/LaserScan)
  - Frame: `laser_frame` (typically)
  - Angle range: Depends on LiDAR (YDLIDAR G2: typically -180° to +180°)
  - Range: Depends on LiDAR config

### Output
- **`/fmu/in/obstacle_distance`** (px4_msgs/ObstacleDistance)
  - Frame: `MAV_FRAME_BODY_FRD` (Body Forward-Right-Down)
  - FOV: 180° (-90° to +90°)
  - Bin count: 36 (5° per bin)
  - Distance unit: cm (uint16)
  - Format: distances[0..35] = data, distances[36..71] = UINT16_MAX

---

## ⚙️ Parametreler

### Node Parametreleri

| Parametre | Type | Default | Açıklama |
|-----------|------|---------|----------|
| `scan_topic` | string | `/scan` | Input LaserScan topic |
| `out_topic` | string | `/fmu/in/obstacle_distance` | Output ObstacleDistance topic |
| `fov_deg` | double | `180.0` | Field of view in degrees |
| `bin_deg` | double | `5.0` | Bin size in degrees |
| `min_cm` | int | `20` | Minimum distance in cm |
| `max_cm` | int | `600` | Maximum distance in cm |
| `use_quantile` | bool | `true` | Use quantile instead of min for bin distance |
| `quantile` | double | `0.10` | Quantile value (0.0-1.0) - 10th percentile |
| `invert_angle` | bool | `true` | Invert angle direction (LaserScan CCW → PX4 CW) |
| `publish_hz` | double | `20.0` | Publish rate in Hz |
| `debug` | bool | `false` | Enable debug logging |
| `no_data_as_no_obstacle` | bool | `false` | Treat no data as no obstacle (max_distance + 1) |

### Parametre Açıklamaları

**`fov_deg` ve `bin_deg`:**
- FOV: 180° (ön 180 derece)
- Bin size: 5° → 36 bins
- Bin 0: -90° (sol)
- Bin 35: +85° (sağ)

**`use_quantile`:**
- `true`: Her bin için %10 persentil kullan (gürültüyü azaltır)
- `false`: Her bin için minimum değer kullan (daha agresif)

**`invert_angle`:**
- `true`: LaserScan CCW (counter-clockwise) → PX4 CW (clockwise) dönüşümü
- LaserScan genelde CCW, PX4 CW bekler
- Ters ise `false` yap

**`no_data_as_no_obstacle`:**
- `false`: No data = UINT16_MAX (unknown)
- `true`: No data = max_distance + 1 (no obstacle)

---

## 🚀 Çalıştırma Komutları

### 1. Standalone (Sadece Obstacle Publisher)

```bash
ros2 launch px4_obstacle_publisher scan_to_obstacle_distance.launch.py
```

### 2. Mapping + Obstacle Publisher (Önerilen)

```bash
ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py
```

### 3. Parametrelerle Çalıştırma

```bash
ros2 launch px4_obstacle_publisher scan_to_obstacle_distance.launch.py \
    scan_topic:=/scan \
    out_topic:=/fmu/in/obstacle_distance \
    fov_deg:=180.0 \
    bin_deg:=5.0 \
    min_cm:=20 \
    max_cm:=600 \
    use_quantile:=true \
    quantile:=0.10 \
    invert_angle:=true \
    publish_hz:=20.0 \
    debug:=false
```

### 4. Runtime Parametre Değiştirme

```bash
# Engel mesafesini artır
ros2 param set /scan_to_obstacle_distance max_cm 800

# Quantile'ı değiştir
ros2 param set /scan_to_obstacle_distance quantile 0.20

# Debug aç
ros2 param set /scan_to_obstacle_distance debug true
```

---

## 🔍 Debug / Verification Adımları

### A) Scan Var mı?

```bash
# Scan topic'i kontrol et
ros2 topic list | grep scan

# Scan yayınlanıyor mu?
ros2 topic hz /scan

# Scan özelliklerini gör
ros2 topic echo /scan --once | head -20
```

**Beklenen:**
- Topic: `/scan`
- Type: `sensor_msgs/msg/LaserScan`
- Hz: ≥10 Hz (ideal: ≥12 Hz)

### B) ObstacleDistance Publish Oluyor mu?

```bash
# ObstacleDistance topic'i kontrol et
ros2 topic list | grep obstacle

# ObstacleDistance yayınlanıyor mu?
ros2 topic hz /fmu/in/obstacle_distance

# ObstacleDistance mesajını gör
ros2 topic echo /fmu/in/obstacle_distance --once
```

**Beklenen:**
- Topic: `/fmu/in/obstacle_distance`
- Type: `px4_msgs/msg/ObstacleDistance`
- Hz: 20 Hz (publish_hz parametresi)
- `increment`: 5.0
- `angle_offset`: -90.0
- `distances[0..35]`: Dolu (cm cinsinden)
- `distances[36..71]`: UINT16_MAX (65535)

### C) Açı Yönü Doğru mu?

**Test Prosedürü:**

1. **Sağ tarafa engel koy:**
   ```bash
   # Robotun sağına (aracın sağına) yakın engel koy
   # Beklenen: Sağ sektör binleri (yüksek index'ler) küçülmeli
   ros2 topic echo /fmu/in/obstacle_distance --once | grep distances
   ```

2. **Sol tarafa engel koy:**
   ```bash
   # Robotun soluna (aracın soluna) yakın engel koy
   # Beklenen: Sol sektör binleri (düşük index'ler) küçülmeli
   ros2 topic echo /fmu/in/obstacle_distance --once | grep distances
   ```

3. **Önüne engel koy:**
   ```bash
   # Robotun önüne engel koy
   # Beklenen: Orta binler (index ~18, açı ~0°) küçülmeli
   ros2 topic echo /fmu/in/obstacle_distance --once | grep distances
   ```

**Eğer ters ise:**
```bash
ros2 param set /scan_to_obstacle_distance invert_angle false
```

### D) Bin Mapping Doğrulama

```bash
# Debug mode aç
ros2 param set /scan_to_obstacle_distance debug true

# Log'ları kontrol et
ros2 topic echo /rosout | grep scan_to_obstacle_distance
```

**Beklenen log:**
```
Active bins: bin[0]=150cm@-90.0°, bin[5]=200cm@-65.0°, ...
```

---

## ⚠️ Sık Hata Listesi

### 1. Topic Yok: `/scan` yayınlanmıyor

**Belirtiler:**
```
WARNING: topic [/scan] does not appear to be published yet
```

**Çözüm:**
- LiDAR driver çalışıyor mu kontrol et: `ros2 node list | grep ydlidar`
- LiDAR cihaz bağlı mı kontrol et: `ls -la /dev/ydlidar_g2`
- Haritalama sistemi başlatılmış mı kontrol et: `bash baslat_sistem.sh`

### 2. px4_msgs Uyumsuz

**Belirtiler:**
```
ImportError: cannot import name 'ObstacleDistance' from 'px4_msgs.msg'
```

**Çözüm:**
- px4_msgs build edilmiş mi kontrol et: `ros2 pkg list | grep px4_msgs`
- px4_msgs build et: `colcon build --packages-select px4_msgs`
- Workspace source et: `source install/setup.bash`

### 3. Açı Yönü Ters

**Belirtiler:**
- Sağa engel koyunca sol binler küçülüyor
- Sola engel koyunca sağ binler küçülüyor

**Çözüm:**
```bash
ros2 param set /scan_to_obstacle_distance invert_angle false
```

### 4. Frame ID Uyumsuz

**Belirtiler:**
- TF hataları
- Açı hesaplamaları yanlış

**Çözüm:**
- LaserScan frame_id kontrol et: `ros2 topic echo /scan --once | grep frame_id`
- TF tree kontrol et: `ros2 run tf2_tools view_frames`
- URDF'deki laser_frame ile eşleşiyor mu kontrol et

### 5. Bin Count Yanlış

**Belirtiler:**
- `distances[36..71]` dolu (UINT16_MAX olmalı)
- Bin sayısı 36 değil

**Çözüm:**
- `fov_deg` ve `bin_deg` parametrelerini kontrol et
- `fov_deg / bin_deg = 36` olmalı (180° / 5° = 36)

### 6. Distance Değerleri Anormal

**Belirtiler:**
- Tüm binler UINT16_MAX
- Tüm binler max_distance + 1

**Çözüm:**
- Scan range'leri kontrol et: `ros2 topic echo /scan --once | grep range`
- `min_cm` ve `max_cm` parametrelerini ayarla
- LiDAR kalibrasyonunu kontrol et

---

## 🔧 PX4 Entegrasyonu

### PX4 Tarafı Gereksinimleri

1. **uXRCE-DDS Aktif:**
   - MicroXRCEAgent çalışıyor olmalı
   - PX4 parametreleri doğru ayarlanmış olmalı

2. **Topic Subscription:**
   - PX4 `/fmu/in/obstacle_distance` topic'ini dinlemeli
   - uXRCE-DDS bridge aktif olmalı

3. **PX4 Firmware:**
   - PX4 v1.14.0 veya üzeri (obstacle_distance uORB topic desteği)

### px4_msgs Uyumluluk

**px4_msgs Kaynağı:**
- Workspace: `src/px4_msgs/`
- PX4 firmware ile uyumlu olmalı
- PX4 v1.14.0+ ile test edilmiş

**Versiyon Kontrolü:**
```bash
# px4_msgs interface kontrolü
ros2 interface show px4_msgs/msg/ObstacleDistance

# Beklenen alanlar:
# - timestamp (uint64)
# - frame (uint8)
# - sensor_type (uint8)
# - distances (uint16[72])
# - increment (float32)
# - min_distance (uint16)
# - max_distance (uint16)
# - angle_offset (float32)
```

---

## 📊 Performans

### Beklenen Performans

- **Latency:** <50 ms (scan → obstacle_distance)
- **CPU Usage:** <5% (single core)
- **Memory:** <50 MB
- **Publish Rate:** 20 Hz (configurable)

### Optimizasyon

**Düşük CPU için:**
- `publish_hz`: 10.0 (düşür)
- `use_quantile`: false (min hesaplama daha hızlı)

**Daha hassas için:**
- `bin_deg`: 2.5 (daha küçük binler)
- `use_quantile`: true
- `quantile`: 0.05 (daha agresif)

---

## 🧪 Test Senaryoları

### Test 1: Basit Engel Tespiti

```bash
# 1. Sistemi başlat
ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py

# 2. Robotun önüne engel koy (1m mesafede)
# 3. ObstacleDistance kontrol et
ros2 topic echo /fmu/in/obstacle_distance --once | grep -A 5 distances
```

**Beklenen:** Orta binler (index ~18) küçük değer göstermeli

### Test 2: Açı Doğrulama

```bash
# 1. Robotun sağına engel koy
# 2. ObstacleDistance kontrol et
ros2 topic echo /fmu/in/obstacle_distance --once | grep distances

# 3. Robotun soluna engel koy
# 4. ObstacleDistance kontrol et
ros2 topic echo /fmu/in/obstacle_distance --once | grep distances
```

**Beklenen:** Sağ engel → yüksek index'ler küçük, Sol engel → düşük index'ler küçük

### Test 3: Quantile Testi

```bash
# 1. Quantile false yap
ros2 param set /scan_to_obstacle_distance use_quantile false

# 2. Engel koy ve kontrol et
ros2 topic echo /fmu/in/obstacle_distance --once

# 3. Quantile true yap
ros2 param set /scan_to_obstacle_distance use_quantile true

# 4. Engel koy ve kontrol et
ros2 topic echo /fmu/in/obstacle_distance --once
```

**Beklenen:** Quantile daha yumuşak değerler verir (gürültü azalır)

---

## 📝 Notlar

1. **Haritalama Sistemi:**
   - Bu node haritalama sistemini **BOZMAZ**
   - `/scan` topic'ini sadece **okur**, değiştirmez
   - Mapping node'ları etkilenmez

2. **PX4 Offboard Mode:**
   - Obstacle distance PX4'ün obstacle avoidance modülü tarafından kullanılır
   - Offboard mode veya Position mode'da aktif olabilir

3. **Frame Dönüşümü:**
   - LaserScan: `laser_frame` (URDF'den)
   - ObstacleDistance: `MAV_FRAME_BODY_FRD` (PX4 body frame)
   - Açı dönüşümü node içinde yapılır (invert_angle parametresi)

---

## 🔗 İlgili Dosyalar

- **Node:** `src/px4_obstacle_publisher/px4_obstacle_publisher/scan_to_obstacle_distance.py`
- **Launch:** `src/px4_obstacle_publisher/launch/scan_to_obstacle_distance.launch.py`
- **Combined Launch:** `src/enelsis_bringup/launch/full_mapping_with_obstacle.launch.py`
- **Package:** `src/px4_obstacle_publisher/`



