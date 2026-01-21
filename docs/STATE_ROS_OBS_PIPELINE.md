# ROS2 Obstacle Distance Pipeline - System State & Changelog

**Workspace:** `/home/ati/px4_lidar_slam_ws`  
**ROS2 Version:** Humble  
**Ubuntu:** 22.04  
**Tarih:** 2025-12-19

---

## 📋 Sistem Özeti

### Mevcut Mapping Sistemi (Değiştirilmedi)

**Paketler:**
- `enelsis_bringup` - Ana bringup paketi
- `ydlidar_ros2_driver` - YDLIDAR G2 driver
- `rf2o_laser_odometry` - RF2O laser odometry
- `robot_localization` - EKF sensor fusion
- `slam_toolbox` - SLAM (loop closure)

**Launch Dosyaları:**
- `full_mapping.launch.py` - Tüm mapping sistemi
- `bringup.launch.py` - Temel bringup
- `autonomous_obstacle_stop.launch.py` - Basit obstacle stop behavior
- `navigation.launch.py` - Navigation2 stack
- `full_system.launch.py` - Mapping + Navigation2

**Topic Flow (Mapping):**
```
YDLIDAR G2
  ↓
/scan (sensor_msgs/LaserScan)
  ↓
RF2O → /rf2o/odom (nav_msgs/Odometry)
  ↓
EKF → /odometry/filtered (nav_msgs/Odometry)
  ↓
SLAM Toolbox → /map (nav_msgs/OccupancyGrid)
```

**ÖNEMLİ:** Bu sistem **BOZULMADI**, sadece yeni bir paket eklendi.

---

## 🆕 Yeni Eklenen: Obstacle Distance Publisher

### Paket: `px4_obstacle_publisher`

**Amaç:** `/scan` topic'ini okuyup PX4 için `/fmu/in/obstacle_distance` yayınlamak.

**Dosya Yapısı:**
```
src/px4_obstacle_publisher/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/
│   └── px4_obstacle_publisher
├── px4_obstacle_publisher/
│   ├── __init__.py
│   ├── scan_to_obstacle_distance.py      # Ana node
│   └── obstacle_distance_inspector.py    # Debug inspector
├── launch/
│   └── scan_to_obstacle_distance.launch.py
└── config/
    └── px4_obstacle_publisher.yaml
```

**Topic Flow (Obstacle Distance):**
```
/scan (sensor_msgs/LaserScan)
  ↓
scan_to_obstacle_distance node
  ↓
/fmu/in/obstacle_distance (px4_msgs/ObstacleDistance)
  ↓
MicroXRCEAgent (uXRCE-DDS)
  ↓
PX4 Autopilot
```

**ÖNEMLİ:** Bu node `/scan` topic'ini **SADECE OKUR**, değiştirmez.

---

## 🔌 Topic Contract

### Input: `/scan` (sensor_msgs/LaserScan)

**Özellikler (YDLIDAR G2):**
- **Frame ID:** `laser_frame`
- **Angle Range:** -180° to +180° (rad: -3.14159 to +3.14159)
- **Range:** 0.28 m to 16.0 m
- **Frequency:** 10.0 Hz
- **Angle Increment:** ~0.5° (depends on scan points)

**Kullanım:**
- Node `/scan` topic'ine **subscribe** eder
- Topic'i **değiştirmez** (read-only)
- Mapping sistemi etkilenmez

### Output: `/fmu/in/obstacle_distance` (px4_msgs/ObstacleDistance)

**Format:**
- **Frame:** `MAV_FRAME_BODY_FRD` (12)
- **Sensor Type:** `MAV_DISTANCE_SENSOR_LASER` (0)
- **FOV:** 180° (-90° to +90°)
- **Bin Count:** 36 bins (5° increment)
- **Distance Unit:** cm (uint16)
- **Increment:** 5.0°
- **Angle Offset:** -90.0° (bin 0 = -90°)
- **Min Distance:** Auto from `scan.range_min` (clamped 1-2000 cm)
- **Max Distance:** Auto from `scan.range_max` (clamped min+1-60000 cm, max 50m)

**Distances Array (72 elements):**
- `distances[0..35]`: FOV data (cm)
  - Value = distance in cm
  - `max_distance + 1` = no obstacle
  - `UINT16_MAX` (65535) = unknown
- `distances[36..71]`: `UINT16_MAX` (unused)

**Timestamp:** microseconds (nanoseconds // 1000)

**QoS:**
- Reliability: `BEST_EFFORT`
- History: `KEEP_LAST`
- Depth: `1`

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
| `max_cm` | int | `0` | Max distance (0 = auto from LaserScan.range_max, max 50m) |

**Auto Mode:**
- `min_cm = 0` → `max(scan.range_min, 0.02) * 100` (clamped 1-2000 cm)
- `max_cm = 0` → `min(scan.range_max, 50.0) * 100` (clamped min+1-60000 cm)

### Açı Parametreleri

| Parametre | Type | Default | Açıklama |
|-----------|------|---------|----------|
| `invert_angle` | bool | `true` | LaserScan CCW → PX4 CW dönüşümü |
| `yaw_offset_deg` | double | `0.0` | Mounting yaw offset (+cw in PX4 convention) |

**invert_angle:**
- `true`: LaserScan CCW (+left) → PX4 CW (+right) (default, çoğu durumda doğru)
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

## 🔄 Algoritma Özeti

### 1. Scan Processing

```python
for each range in scan.ranges:
    # 1. Açıyı radyan'dan derece'ye çevir
    angle_deg = math.degrees(scan.angle_min + i * scan.angle_increment)
    
    # 2. yaw_offset uygula (deg)
    angle_deg = angle_deg + yaw_offset_deg
    
    # 3. invert_angle=true ise ters çevir
    if invert_angle:
        angle_deg = -angle_deg
    
    # 4. FOV aralığında mı kontrol et (-90° to +90°)
    if angle_deg < -90.0 or angle_deg > 90.0:
        continue  # Skip
    
    # 5. Bin index hesapla
    bin_idx = int((angle_deg + 90.0) / 5.0)  # -90° to +90°, 5° bins
    
    # 6. Range'i cm'ye çevir ve clamp
    cm = int(round(range * 100.0))
    if cm < min_cm:
        cm = min_cm
    elif cm > max_cm:
        cm = no_obstacle  # max_cm + 1
    
    # 7. Bin'e ekle
    bins[bin_idx].append(cm)
```

### 2. Bin Reduction

```python
for each bin in bins:
    if bin is empty:
        distances[bin_idx] = UINT16_MAX  # unknown
    else:
        if use_quantile:
            # Quantile (örn. 10th percentile)
            sorted_vals = sorted(bin)
            pos = int(round(quantile * (len(sorted_vals) - 1)))
            distances[bin_idx] = sorted_vals[pos]
        else:
            # Minimum
            distances[bin_idx] = min(bin)
```

### 3. Message Publishing

```python
msg = ObstacleDistance()
msg.timestamp = int(clock.now().nanoseconds // 1000)  # microseconds
msg.frame = MAV_FRAME_BODY_FRD  # 12
msg.sensor_type = MAV_DISTANCE_SENSOR_LASER  # 0
msg.increment = 5.0
msg.angle_offset = -90.0
msg.min_distance = min_cm
msg.max_distance = max_cm
msg.distances = distances  # [0..35] data, [36..71] = UINT16_MAX
publish(msg)
```

---

## 📝 Changelog

### 2025-12-19: Obstacle Distance Publisher Eklendi

**Eklenen Dosyalar:**
- ✅ `src/px4_obstacle_publisher/` - Yeni paket
  - `px4_obstacle_publisher/scan_to_obstacle_distance.py` - Ana node
  - `px4_obstacle_publisher/obstacle_distance_inspector.py` - Debug inspector
  - `launch/scan_to_obstacle_distance.launch.py` - Launch dosyası
  - `config/px4_obstacle_publisher.yaml` - Config dosyası
- ✅ `src/enelsis_bringup/launch/full_mapping_with_obstacle.launch.py` - Combined launch
- ✅ `docs/ROS_LIDAR_TO_PX4.md` - Ana dokümantasyon
- ✅ `docs/STATE_ROS_OBS_PIPELINE.md` - Bu dosya (sistem özeti + changelog)

**Değiştirilmeyen Dosyalar:**
- ✅ `src/enelsis_bringup/launch/full_mapping.launch.py` - **UNCHANGED**
- ✅ Tüm config dosyaları - **UNCHANGED**
- ✅ Tüm script dosyaları - **UNCHANGED**

**Özellikler:**
- ✅ `/scan` topic'ini sadece okur (read-only)
- ✅ PX4 ObstacleDistance formatına uygun
- ✅ 180° FOV, 36 bins, 5° increment
- ✅ Runtime parametre değiştirme desteği
- ✅ Debug inspector node
- ✅ Mapping sistemi ile uyumlu

---

## 🚀 Kullanım

### Build

```bash
cd ~/px4_lidar_slam_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select px4_obstacle_publisher enelsis_bringup --symlink-install
source install/setup.bash
```

### Run

**Mapping + Obstacle (Önerilen):**
```bash
ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py
```

**Sadece Obstacle:**
```bash
ros2 launch px4_obstacle_publisher scan_to_obstacle_distance.launch.py
```

**Inspector (Debug):**
```bash
ros2 run px4_obstacle_publisher obstacle_distance_inspector
```

### Runtime Parametre Değiştirme

```bash
# Açı yönünü ters çevir
ros2 param set /scan_to_obstacle_distance invert_angle false

# Montaj offset
ros2 param set /scan_to_obstacle_distance yaw_offset_deg 10.0

# Quantile kullan
ros2 param set /scan_to_obstacle_distance use_quantile true
ros2 param set /scan_to_obstacle_distance quantile 0.20

# Debug aç
ros2 param set /scan_to_obstacle_distance debug true
```

---

## 🧪 Test Komutları

### A) Scan Var mı?
```bash
ros2 topic hz /scan
ros2 topic echo /scan --once | egrep "angle_min|angle_max|angle_increment|range_min|range_max|frame_id"
```

### B) ObstacleDistance Publish Oluyor mu?
```bash
ros2 topic hz /fmu/in/obstacle_distance
ros2 topic echo /fmu/in/obstacle_distance --once
```

### C) Mesaj Sözleşmesi
```bash
ros2 topic echo /fmu/in/obstacle_distance --once | grep -E "increment|angle_offset|distances"
```

**Beklenen:**
- `increment = 5.0`
- `angle_offset = -90.0`
- `distances[0..35]` dolu
- `distances[36..71] = 65535`

### D) Sağ/Sol/Ön Testi

**Sağ Engel:**
- Robotun sağına engel koy
- Yüksek index binler (bin[25..35], açı +25° to +85°) küçülmeli

**Sol Engel:**
- Robotun soluna engel koy
- Düşük index binler (bin[0..10], açı -90° to -40°) küçülmeli

**Ön Engel:**
- Robotun önüne engel koy
- Orta binler (bin[15..20], açı -15° to +10°) küçülmeli

**Ters ise:**
```bash
ros2 param set /scan_to_obstacle_distance invert_angle false
```

---

## 📊 Bin Index → Açı Mapping

**Formül:**
```
angle_deg = angle_offset + (bin_index * increment)
angle_deg = -90.0 + (bin_index * 5.0)
```

**Örnekler (180° FOV, 5° bin):**
- Bin 0: -90° + (0 * 5°) = -90° (sol)
- Bin 9: -90° + (9 * 5°) = -45° (sol-ön)
- Bin 18: -90° + (18 * 5°) = 0° (ön)
- Bin 27: -90° + (27 * 5°) = +45° (sağ-ön)
- Bin 35: -90° + (35 * 5°) = +85° (sağ)

---

## ⚠️ Notlar

1. **Mapping Sistemi:**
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

5. **Performance:**
   - Her scan'de publish (default)
   - Rate limiting: `publish_hz` parametresi ile
   - Quantile hesaplama: `use_quantile` parametresi ile

---

## 🔗 İlgili Dosyalar

- **Node:** `src/px4_obstacle_publisher/px4_obstacle_publisher/scan_to_obstacle_distance.py`
- **Inspector:** `src/px4_obstacle_publisher/px4_obstacle_publisher/obstacle_distance_inspector.py`
- **Launch:** `src/px4_obstacle_publisher/launch/scan_to_obstacle_distance.launch.py`
- **Config:** `src/px4_obstacle_publisher/config/px4_obstacle_publisher.yaml`
- **Combined Launch:** `src/enelsis_bringup/launch/full_mapping_with_obstacle.launch.py`
- **Dokümantasyon:** `docs/ROS_LIDAR_TO_PX4.md`

---

**Son Güncelleme:** 2025-12-19



