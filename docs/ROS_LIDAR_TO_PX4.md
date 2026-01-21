# ROS2 LiDAR → PX4 Obstacle Distance Pipeline

## 📋 Ne Eklendi?

**Yeni Paket:** `px4_obstacle_publisher`

**Amaç:** Mevcut haritalama sistemini **BOZMADAN**, `/scan` topic'ini okuyup PX4 için `/fmu/in/obstacle_distance` yayınlamak.

**Dosyalar:**
- `src/px4_obstacle_publisher/` - Yeni paket
- `src/enelsis_bringup/launch/full_mapping_with_obstacle.launch.py` - Combined launch

**ÖNEMLİ:** Mevcut mapping launch dosyaları **DEĞİŞTİRİLMEDİ**.

---

## 🔌 Topic Contract

### Input: `/scan` (sensor_msgs/LaserScan)
- **Frame:** `laser_frame` (URDF'den)
- **Angle Range:** LiDAR'a bağlı (YDLIDAR G2: -180° to +180°)
- **Range:** LiDAR config'e bağlı

### Output: `/fmu/in/obstacle_distance` (px4_msgs/ObstacleDistance)

**Format:**
- **FOV:** 180° (-90° to +90°)
- **Bin Size:** 5° per bin
- **Bin Count:** 36 bins (distances[0..35])
- **Distance Unit:** cm (uint16)
- **Frame:** `MAV_FRAME_BODY_FRD` (12)
- **Sensor Type:** `MAV_DISTANCE_SENSOR_LASER` (0)
- **Increment:** 5.0°
- **Angle Offset:** -90.0° (bin 0 = -90°)
- **Min Distance:** Auto from LaserScan.range_min (clamped 1-2000 cm)
- **Max Distance:** Auto from LaserScan.range_max (clamped min+1-60000 cm)

**Distances Array (72 elements):**
- `distances[0..35]`: FOV data (cm)
  - Value = distance in cm
  - `max_distance + 1` = no obstacle
  - `UINT16_MAX` (65535) = unknown
- `distances[36..71]`: `UINT16_MAX` (unused)

**Timestamp:** microseconds (nanoseconds // 1000)

---

## ⚙️ Parametreler

### Temel Parametreler

| Parametre | Type | Default | Açıklama |
|-----------|------|---------|----------|
| `scan_topic` | string | `/scan` | Input LaserScan topic |
| `out_topic` | string | `/fmu/in/obstacle_distance` | Output ObstacleDistance topic |
| `fov_deg` | double | `180.0` | Field of view in degrees |
| `bin_deg` | double | `5.0` | Bin size in degrees |

### Distance Parametreleri

| Parametre | Type | Default | Açıklama |
|-----------|------|---------|----------|
| `min_cm` | int | `0` | Min distance (0 = auto from LaserScan.range_min) |
| `max_cm` | int | `0` | Max distance (0 = auto from LaserScan.range_max) |

**Auto Mode:**
- `min_cm = 0` → `max(scan.range_min, 0.02) * 100` (clamped 1-2000 cm)
- `max_cm = 0` → `min(scan.range_max, 50.0) * 100` (clamped min+1-60000 cm)

### Açı Parametreleri

| Parametre | Type | Default | Açıklama |
|-----------|------|---------|----------|
| `invert_angle` | bool | `true` | LaserScan CCW → PX4 CW dönüşümü |
| `yaw_offset_deg` | double | `0.0` | Mounting yaw offset (+cw in PX4 convention) |

**invert_angle:**
- `true`: LaserScan CCW → PX4 CW (default, çoğu durumda doğru)
- `false`: Açı yönü ters ise

**yaw_offset_deg:**
- LiDAR montaj açısı düzeltmesi
- Örnek: LiDAR 10° sağa dönük → `yaw_offset_deg: 10.0`

### Bin Reduction Parametreleri

| Parametre | Type | Default | Açıklama |
|-----------|------|---------|----------|
| `use_quantile` | bool | `false` | Use quantile instead of min |
| `quantile` | double | `0.10` | Quantile value (0.0-1.0) - 10th percentile |

**Bin Reduction:**
- `use_quantile = false`: Her bin için minimum değer (daha agresif)
- `use_quantile = true`: Her bin için quantile (örn. %10 persentil, gürültü azaltma)

### Publish Parametreleri

| Parametre | Type | Default | Açıklama |
|-----------|------|---------|----------|
| `publish_hz` | double | `0.0` | Publish rate in Hz (0 = every scan) |
| `no_data_as_no_obstacle` | bool | `false` | Treat no data as no obstacle (max+1) |

**publish_hz:**
- `0.0`: Her scan'de publish (önerilen)
- `> 0.0`: Rate limiting (örn. 20.0 Hz)

**no_data_as_no_obstacle:**
- `false`: No data = UINT16_MAX (unknown)
- `true`: No data = max_distance + 1 (no obstacle)

### Debug Parametreleri

| Parametre | Type | Default | Açıklama |
|-----------|------|---------|----------|
| `debug` | bool | `false` | Enable debug logging |
| `debug_print_every_n` | int | `20` | Print every N messages |

---

## 🚀 Çalıştırma Komutları

### Build

```bash
cd ~/px4_lidar_slam_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select px4_obstacle_publisher enelsis_bringup --symlink-install
source install/setup.bash
```

### Çalıştırma

**Seçenek 1: Mapping + Obstacle (Önerilen)**
```bash
ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py
```

**Seçenek 2: Sadece Obstacle Publisher**
```bash
# Mapping zaten çalışıyorsa
ros2 launch px4_obstacle_publisher scan_to_obstacle_distance.launch.py
```

**Seçenek 3: Manuel Node**
```bash
ros2 run px4_obstacle_publisher scan_to_obstacle_distance
```

### Inspector (Debug)

```bash
ros2 run px4_obstacle_publisher obstacle_distance_inspector
```

**Çıktı:** Her 0.5 saniyede sektör bazlı minimum mesafeler:
```
S0=150 S1=200 S2=180 S3=250 S4=300 S5=280 | inc=5.0 off=-90.0
```

---

## 🧪 Sağ/Sol/Ön Test Prosedürü

### Test 1: Sağ Taraf Engel

**Adımlar:**
1. Robotu düz bir yere koy
2. Robotun **sağına** (aracın sağına) yakın engel koy (örn. 50 cm mesafede)
3. ObstacleDistance kontrol et:
   ```bash
   ros2 topic echo /fmu/in/obstacle_distance --once | grep -A 2 distances
   ```

**Beklenen:**
- Yüksek index'ler (bin[25..35], açı +25° to +85°) küçük değer göstermeli
- Düşük index'ler (bin[0..10], açı -90° to -40°) büyük değer göstermeli

**Eğer ters ise:**
```bash
ros2 param set /scan_to_obstacle_distance invert_angle false
```

### Test 2: Sol Taraf Engel

**Adımlar:**
1. Robotu düz bir yere koy
2. Robotun **soluna** (aracın soluna) yakın engel koy (örn. 50 cm mesafede)
3. ObstacleDistance kontrol et:
   ```bash
   ros2 topic echo /fmu/in/obstacle_distance --once | grep -A 2 distances
   ```

**Beklenen:**
- Düşük index'ler (bin[0..10], açı -90° to -40°) küçük değer göstermeli
- Yüksek index'ler (bin[25..35], açı +25° to +85°) büyük değer göstermeli

### Test 3: Ön Engel

**Adımlar:**
1. Robotu düz bir yere koy
2. Robotun **önüne** engel koy (örn. 1 m mesafede)
3. ObstacleDistance kontrol et:
   ```bash
   ros2 topic echo /fmu/in/obstacle_distance --once | grep -A 2 distances
   ```

**Beklenen:**
- Orta binler (bin[15..20], açı -15° to +10°) küçük değer göstermeli
- Kenar binler (bin[0..5], bin[30..35]) büyük değer göstermeli

### Test 4: Montaj Offset

**Eğer LiDAR montaj açısı düzeltmesi gerekiyorsa:**
```bash
# Örnek: LiDAR 10° sağa dönük
ros2 param set /scan_to_obstacle_distance yaw_offset_deg 10.0
```

---

## ⚠️ Sık Hatalar

### 1. px4_msgs Yok

**Belirtiler:**
```
ImportError: cannot import name 'ObstacleDistance' from 'px4_msgs.msg'
```

**Çözüm:**
```bash
# px4_msgs build et
colcon build --packages-select px4_msgs
source install/setup.bash
```

### 2. /scan Topic Yok

**Belirtiler:**
```
WARNING: topic [/scan] does not appear to be published yet
```

**Çözüm:**
```bash
# LiDAR driver çalışıyor mu?
ros2 node list | grep ydlidar

# Haritalama sistemi başlat
bash baslat_sistem.sh
```

### 3. Açı Yönü Ters

**Belirtiler:**
- Sağa engel koyunca sol binler küçülüyor
- Sola engel koyunca sağ binler küçülüyor

**Çözüm:**
```bash
ros2 param set /scan_to_obstacle_distance invert_angle false
```

### 4. Bin Count Yanlış

**Belirtiler:**
- `distances[36..71]` dolu (UINT16_MAX olmalı)
- Bin sayısı 36 değil

**Çözüm:**
- `fov_deg` ve `bin_deg` parametrelerini kontrol et
- `fov_deg / bin_deg = 36` olmalı (180° / 5° = 36)

### 5. Distance Değerleri Anormal

**Belirtiler:**
- Tüm binler UINT16_MAX
- Tüm binler max_distance + 1

**Çözüm:**
- Scan range'leri kontrol et: `ros2 topic echo /scan --once | grep range`
- `min_cm` ve `max_cm` parametrelerini ayarla (0 = auto)

---

## 📊 Bin Index → Açı Mapping

**Formül:**
```
angle_deg = angle_offset + (bin_index * increment)
```

**Örnekler (180° FOV, 5° bin):**
- Bin 0: -90° + (0 * 5°) = -90° (sol)
- Bin 9: -90° + (9 * 5°) = -45° (sol-ön)
- Bin 18: -90° + (18 * 5°) = 0° (ön)
- Bin 27: -90° + (27 * 5°) = +45° (sağ-ön)
- Bin 35: -90° + (35 * 5°) = +85° (sağ)

---

## 🔧 Runtime Parametre Değiştirme

```bash
# Engel mesafesini artır
ros2 param set /scan_to_obstacle_distance max_cm 800

# Quantile kullan
ros2 param set /scan_to_obstacle_distance use_quantile true
ros2 param set /scan_to_obstacle_distance quantile 0.20

# Debug aç
ros2 param set /scan_to_obstacle_distance debug true

# Açı yönünü ters çevir
ros2 param set /scan_to_obstacle_distance invert_angle false

# Montaj offset
ros2 param set /scan_to_obstacle_distance yaw_offset_deg 10.0
```

---

## 📝 Notlar

1. **Haritalama Sistemi:**
   - Bu node haritalama sistemini **BOZMAZ**
   - `/scan` topic'ini sadece **okur**, değiştirmez
   - Mapping node'ları etkilenmez

2. **QoS:**
   - `/scan`: `qos_profile_sensor_data` (sensor data QoS)
   - `/fmu/in/obstacle_distance`: `BEST_EFFORT`, `KEEP_LAST`, `depth=1`

3. **Timestamp:**
   - microseconds (nanoseconds // 1000)
   - PX4 uyumlu

4. **PX4 Entegrasyonu:**
   - uXRCE-DDS üzerinden PX4'a gönderilir
   - PX4 v1.14.0+ ile uyumlu

---

## 🔗 İlgili Dosyalar

- **Node:** `src/px4_obstacle_publisher/px4_obstacle_publisher/scan_to_obstacle_distance.py`
- **Inspector:** `src/px4_obstacle_publisher/px4_obstacle_publisher/obstacle_distance_inspector.py`
- **Launch:** `src/px4_obstacle_publisher/launch/scan_to_obstacle_distance.launch.py`
- **Config:** `src/px4_obstacle_publisher/config/px4_obstacle_publisher.yaml`
- **Combined Launch:** `src/enelsis_bringup/launch/full_mapping_with_obstacle.launch.py`



