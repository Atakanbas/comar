# System State Snapshot

**Tarih:** 2025-12-19  
**Workspace:** `/home/ati/px4_lidar_slam_ws`

---

## 📦 Mevcut Paketler

### ROS2 Paketleri

```bash
ros2 pkg list | grep -E "enelsis|px4|rf2o|ydlidar|slam"
```

**Beklenen:**
- `enelsis_bringup` - Main bringup package
- `enelsis_px4_bridge` - PX4 to ROS2 bridge
- `enelsis_robot_description` - URDF files
- `px4_obstacle_publisher` - **NEW** Obstacle distance publisher
- `px4_msgs` - PX4 message definitions
- `rf2o_laser_odometry` - RF2O odometry
- `ydlidar_ros2_driver` - YDLIDAR G2 driver
- `slam_toolbox` - SLAM Toolbox

---

## 🚀 Launch Dosyaları

### Mevcut Launch Dosyaları

**Location:** `src/enelsis_bringup/launch/`

1. **`full_mapping.launch.py`** - Original mapping system
   - YDLIDAR → RF2O → EKF → SLAM Toolbox
   - **NOT MODIFIED** (haritalama bozulmadı)

2. **`full_mapping_with_obstacle.launch.py`** - **NEW**
   - Includes `full_mapping.launch.py`
   - Adds `scan_to_obstacle_distance` node
   - **Mapping system unchanged**

3. **`navigation.launch.py`** - Navigation2 stack
4. **`full_system.launch.py`** - Mapping + Navigation2
5. **`autonomous_obstacle_stop.launch.py`** - Simple obstacle stop behavior
6. **`bringup.launch.py`** - Basic bringup

**Location:** `src/px4_obstacle_publisher/launch/`

1. **`scan_to_obstacle_distance.launch.py`** - **NEW**
   - Standalone obstacle publisher

---

## 📡 Topic Özellikleri

### `/scan` (sensor_msgs/LaserScan)

**Kontrol Komutları:**
```bash
# Topic bilgisi
ros2 topic info /scan

# Topic özellikleri
ros2 topic echo /scan --once | head -30
```

**Beklenen Özellikler (YDLIDAR G2):**
- **Frame ID:** `laser_frame` (URDF'den)
- **Angle Min:** ~-3.14159 rad (-180°)
- **Angle Max:** ~3.14159 rad (+180°)
- **Angle Increment:** ~0.0087 rad (0.5°)
- **Range Min:** 0.12 m
- **Range Max:** 16.0 m
- **Scan Time:** ~0.083 s (12 Hz)
- **Time Increment:** ~0.0001 s

**Not:** Gerçek değerler LiDAR config'e bağlı (`ydlidar_g2.yaml`)

### `/fmu/in/obstacle_distance` (px4_msgs/ObstacleDistance)

**Kontrol Komutları:**
```bash
# Topic bilgisi
ros2 topic info /fmu/in/obstacle_distance

# Topic özellikleri
ros2 topic echo /fmu/in/obstacle_distance --once
```

**Beklenen Özellikler:**
- **Frame:** `MAV_FRAME_BODY_FRD` (12)
- **Sensor Type:** `MAV_DISTANCE_SENSOR_LASER` (0)
- **Increment:** 5.0°
- **Angle Offset:** -90.0°
- **Min Distance:** 20 cm
- **Max Distance:** 600 cm
- **Distances:** 72 elements
  - `distances[0..35]`: Data (cm)
  - `distances[36..71]`: UINT16_MAX (65535)

---

## 🔍 px4_msgs Interface

**Kontrol Komutu:**
```bash
ros2 interface show px4_msgs/msg/ObstacleDistance
```

**Çıktı:**
```
# Obstacle distances in front of the sensor.
uint64 timestamp		# time since system start (microseconds)

uint8 frame		#Coordinate frame of reference for the yaw rotation and offset of the sensor data. Defaults to MAV_FRAME_GLOBAL, which is North aligned. For body-mounted sensors use MAV_FRAME_BODY_FRD, which is vehicle front aligned.
uint8 MAV_FRAME_GLOBAL = 0
uint8 MAV_FRAME_LOCAL_NED = 1
uint8 MAV_FRAME_BODY_FRD = 12

uint8 sensor_type # Type from MAV_DISTANCE_SENSOR enum.
uint8 MAV_DISTANCE_SENSOR_LASER = 0
uint8 MAV_DISTANCE_SENSOR_ULTRASOUND = 1
uint8 MAV_DISTANCE_SENSOR_INFRARED = 2
uint8 MAV_DISTANCE_SENSOR_RADAR = 3

uint16[72] distances # Distance of obstacles around the UAV with index 0 corresponding to local North. A value of 0 means that the obstacle is right in front of the sensor. A value of max_distance +1 means no obstacle is present. A value of UINT16_MAX for unknown/not used. In a array element, one unit corresponds to 1cm.

float32 increment # Angular width in degrees of each array element.

uint16 min_distance # Minimum distance the sensor can measure in centimeters.
uint16 max_distance # Maximum distance the sensor can measure in centimeters.

float32 angle_offset # Relative angle offset of the 0-index element in the distances array. Value of 0 corresponds to forward. Positive is clockwise direction, negative is counter-clockwise.

# TOPICS obstacle_distance obstacle_distance_fused
```

---

## 🧪 Angle Sign Doğrulama Test Prosedürü

### Test 1: Sağ Taraf Engel

**Adımlar:**
1. Robotu düz bir yere koy
2. Robotun **sağına** (aracın sağına) yakın engel koy (örn. 50 cm mesafede)
3. ObstacleDistance kontrol et:
   ```bash
   ros2 topic echo /fmu/in/obstacle_distance --once | grep -A 2 distances
   ```

**Beklenen:**
- Yüksek index'ler (örn. bin[25..35], açı +25° to +85°) küçük değer göstermeli
- Düşük index'ler (örn. bin[0..10], açı -90° to -40°) büyük değer göstermeli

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
- Düşük index'ler (örn. bin[0..10], açı -90° to -40°) küçük değer göstermeli
- Yüksek index'ler (örn. bin[25..35], açı +25° to +85°) büyük değer göstermeli

### Test 3: Ön Engel

**Adımlar:**
1. Robotu düz bir yere koy
2. Robotun **önüne** engel koy (örn. 1 m mesafede)
3. ObstacleDistance kontrol et:
   ```bash
   ros2 topic echo /fmu/in/obstacle_distance --once | grep -A 2 distances
   ```

**Beklenen:**
- Orta binler (örn. bin[15..20], açı -15° to +10°) küçük değer göstermeli
- Kenar binler (örn. bin[0..5], bin[30..35]) büyük değer göstermeli

---

## 📊 Bin Index → Açı Mapping

**Formül:**
```
angle_deg = angle_offset + (bin_index * increment)
```

**Örnekler:**
- Bin 0: -90° + (0 * 5°) = -90° (sol)
- Bin 9: -90° + (9 * 5°) = -45° (sol-ön)
- Bin 18: -90° + (18 * 5°) = 0° (ön)
- Bin 27: -90° + (27 * 5°) = +45° (sağ-ön)
- Bin 35: -90° + (35 * 5°) = +85° (sağ)

**Visualization:**
```
Bin Index:  0    9    18   27   35
Angle:     -90° -45°  0°  +45° +85°
Direction: ←    ↖    ↑    ↗    →
```

---

## 🔧 Node Durumu Kontrolü

### Node Çalışıyor mu?

```bash
ros2 node list | grep scan_to_obstacle_distance
```

**Beklenen:** `scan_to_obstacle_distance`

### Node Parametreleri

```bash
ros2 param list /scan_to_obstacle_distance
ros2 param get /scan_to_obstacle_distance scan_topic
ros2 param get /scan_to_obstacle_distance out_topic
ros2 param get /scan_to_obstacle_distance fov_deg
ros2 param get /scan_to_obstacle_distance bin_deg
```

### Node Log'ları

```bash
ros2 topic echo /rosout | grep scan_to_obstacle_distance
```

---

## 📝 px4_msgs Versiyon Bilgisi

**px4_msgs Kaynağı:**
- Workspace: `src/px4_msgs/`
- PX4 Firmware: v1.14.0+ (uyumlu)
- Build: `colcon build --packages-select px4_msgs`

**Versiyon Kontrolü:**
```bash
# px4_msgs paket bilgisi
ros2 pkg list | grep px4_msgs

# Interface kontrolü
ros2 interface list | grep ObstacleDistance
```

**Beklenen:** `px4_msgs/msg/ObstacleDistance`

---

## 🗂️ Dosya Yapısı

### Yeni Eklenen Dosyalar

```
src/px4_obstacle_publisher/
├── package.xml
├── setup.py
├── resource/
│   └── px4_obstacle_publisher
├── px4_obstacle_publisher/
│   ├── __init__.py
│   └── scan_to_obstacle_distance.py
└── launch/
    └── scan_to_obstacle_distance.launch.py

src/enelsis_bringup/launch/
└── full_mapping_with_obstacle.launch.py  # NEW

docs/
├── ROS_PX4_OBSTACLE_DISTANCE.md  # NEW
├── SYSTEM_STATE_SNAPSHOT.md      # NEW
└── CHANGELOG_LIDAR_GUARD_PIPELINE.md  # NEW
```

### Değiştirilmeyen Dosyalar

**ÖNEMLİ:** Aşağıdaki dosyalar **DEĞİŞTİRİLMEDİ:**
- `src/enelsis_bringup/launch/full_mapping.launch.py` ✅
- `src/enelsis_bringup/config/*.yaml` ✅
- `src/enelsis_bringup/scripts/*.py` ✅
- Tüm mapping node'ları ✅

---

## ✅ Doğrulama Checklist

- [ ] `/scan` topic yayınlanıyor
- [ ] `/fmu/in/obstacle_distance` topic yayınlanıyor
- [ ] `scan_to_obstacle_distance` node çalışıyor
- [ ] ObstacleDistance mesajı doğru format (36 bin, 5° increment, -90° offset)
- [ ] Açı yönü doğru (sağ/sol test)
- [ ] Mapping sistemi çalışmaya devam ediyor
- [ ] px4_msgs interface uyumlu



