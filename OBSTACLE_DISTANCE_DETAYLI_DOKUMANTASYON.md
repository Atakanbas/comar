# 🚧 OBSTACLE DISTANCE SİSTEMİ - DETAYLI DOKÜMANTASYON

**Tarih:** 2025-12-26  
**Sistem:** ROS2 Humble | YDLIDAR G2 | PX4 Autopilot | MicroXRCE-DDS  
**Durum:** Sistem çalışır vaziyette, sürekli yayınlanıyor ✅

---

## 📋 İÇİNDEKİLER

1. [Genel Bakış](#genel-bakış)
2. [Sistem Mimarisi](#sistem-mimarisi)
3. [Veri Akışı (Adım Adım)](#veri-akışı-adım-adım)
4. [Node Detayları](#node-detayları)
5. [Mesaj Formatı](#mesaj-formatı)
6. [Parametreler ve Ayar Mantığı](#parametreler-ve-ayar-mantığı)
7. [Kullanım ve Test](#kullanım-ve-test)
8. [Sorun Giderme](#sorun-giderme)

---

## 🎯 GENEL BAKIŞ

### Sistem Ne Yapıyor?

Obstacle Distance sistemi, **LiDAR scan verisini alıp PX4 autopilot'a engel mesafesi bilgisi gönderir**. PX4 bu bilgiyi kullanarak otonom engel kaçınma (obstacle avoidance) yapabilir.

**Hedef:**
- LiDAR'dan gelen `/scan` verisini okur
- 180° FOV'u 36 bin'e böler (her bin 5°)
- Her bin için minimum mesafeyi hesaplar
- PX4 formatında `/fmu/in/obstacle_distance` mesajı yayınlar
- PX4 bu veriyi MicroXRCE-DDS üzerinden alır

### Kullanılan Bileşenler

- **YDLIDAR G2**: 2D LiDAR sensörü (360° tarama)
- **px4_obstacle_publisher**: ROS2 paketi (scan → obstacle_distance dönüşümü)
- **MicroXRCE-DDS**: PX4 ile ROS2 arası köprü
- **PX4 Autopilot**: Obstacle avoidance modülü

---

## 🏗️ SİSTEM MİMARİSİ

### Genel Akış Şeması

```
┌─────────────────────────────────────────────────────────────┐
│              OBSTACLE DISTANCE PİPELİNE                      │
└─────────────────────────────────────────────────────────────┘

1. YDLIDAR G2 (Fiziksel Sensör)
   │
   ├─→ /scan (sensor_msgs/LaserScan)
   │   - Frame: laser_frame
   │   - Angle: -180° to +180° (360° FOV)
   │   - Range: 0.1m - 16.0m
   │   - Frequency: ~10 Hz
   │
   └─→ scan_to_obstacle_distance Node
       │
       ├─→ Scan'i okur (sadece okur, değiştirmez)
       ├─→ 180° FOV'u seçer (-90° to +90°)
       ├─→ 36 bin'e böler (her bin 5°)
       ├─→ Her bin için minimum mesafeyi hesaplar
       └─→ /fmu/in/obstacle_distance (px4_msgs/ObstacleDistance)
           │
           └─→ MicroXRCE-DDS Agent
               │
               └─→ PX4 Autopilot (uXRCE-DDS)
                   │
                   └─→ Obstacle Avoidance Modülü
```

### Haritalama Sistemi ile Entegrasyon

**ÖNEMLİ:** Obstacle Distance sistemi **haritalama sistemini BOZMAZ**!

```
Haritalama Sistemi:
  /scan → RF2O → EKF → SLAM Toolbox → /map

Obstacle Distance Sistemi:
  /scan → scan_to_obstacle_distance → /fmu/in/obstacle_distance

İkisi de /scan'ı OKUR, birbirini etkilemez!
```

---

## 🔄 VERİ AKIŞI (ADIM ADIM)

### Adım 1: LiDAR Scan Alınır

**YDLIDAR G2 Driver** (`ydlidar_ros2_driver_node`)

**Çıktı:**
```yaml
Topic: /scan
Type: sensor_msgs/LaserScan
Frame: laser_frame
Frequency: ~10 Hz
Data:
  - angle_min: -π (rad)  # -180°
  - angle_max: +π (rad)   # +180°
  - angle_increment: ~0.0087 (rad)  # ~0.5°
  - ranges: [mesafe değerleri, metre cinsinden]
  - intensities: [yoğunluk değerleri]
```

**Örnek:**
- 720 nokta/360° = her 0.5°'de bir mesafe ölçümü
- Range: 0.1m - 16.0m
- Her 0.1 saniyede bir yeni scan (10 Hz)

---

### Adım 2: Scan → Obstacle Distance Dönüşümü

**scan_to_obstacle_distance Node** (`px4_obstacle_publisher` paketi)

**Ne Yapıyor?**

1. **Scan'i Okur:**
   - `/scan` topic'ini subscribe eder
   - Her scan geldiğinde işler

2. **FOV Seçimi:**
   - 360° scan'den 180° FOV seçer (-90° to +90°)
   - Sadece ön 180° kullanılır (PX4 için yeterli)

3. **Bin'e Bölme:**
   - 180° FOV'u 36 bin'e böler
   - Her bin 5° genişliğinde
   - Bin 0: -90° (sol)
   - Bin 18: 0° (ön)
   - Bin 35: +85° (sağ)

4. **Mesafe Hesaplama:**
   - Her bin için scan noktalarını toplar
   - Minimum mesafeyi bulur (veya quantile kullanır)
   - Metre → santimetre çevirir

5. **Mesaj Oluşturma:**
   - PX4 formatında `ObstacleDistance` mesajı oluşturur
   - `/fmu/in/obstacle_distance` topic'ine yayınlar

**Algoritma Detayı:**

```python
# Her scan noktası için:
for angle, range in scan:
    # Açıyı normalize et
    angle = normalize(angle)
    
    # Açı yönünü ters çevir (LaserScan CCW → PX4 CW)
    if invert_angle:
        angle = -angle
    
    # Mounting offset ekle
    angle = angle + yaw_offset
    
    # FOV içinde mi?
    if -90° <= angle <= +90°:
        # Bin index'ini hesapla
        bin_idx = (angle + 90°) / 5°
        
        # Mesafeyi cm'ye çevir
        distance_cm = range * 100
        
        # Bin'e ekle
        bins[bin_idx].append(distance_cm)

# Her bin için minimum mesafeyi bul
for bin_idx in range(36):
    if bins[bin_idx]:
        distances[bin_idx] = min(bins[bin_idx])
    else:
        distances[bin_idx] = UINT16_MAX  # unknown
```

**Çıktı:**
```yaml
Topic: /fmu/in/obstacle_distance
Type: px4_msgs/msg/ObstacleDistance
Frequency: ~10 Hz (scan hızına bağlı)
Data:
  - timestamp: microseconds
  - frame: 12 (MAV_FRAME_BODY_FRD)
  - sensor_type: 0 (MAV_DISTANCE_SENSOR_LASER)
  - increment: 5.0 (degrees)
  - angle_offset: -90.0 (degrees)
  - min_distance: 10 (cm)
  - max_distance: 1600 (cm)
  - distances[0..35]: Mesafe değerleri (cm)
  - distances[36..71]: UINT16_MAX (unused)
```

---

### Adım 3: PX4'e Aktarım

**MicroXRCE-DDS Agent**

**Ne Yapıyor?**
- ROS2 topic'lerini DDS formatına çevirir
- PX4 autopilot'a gönderir

**Veri Akışı:**
```
ROS2 Topic: /fmu/in/obstacle_distance
    ↓
MicroXRCE-DDS Agent (Serial/USB)
    ↓
PX4 uXRCE-DDS Client
    ↓
PX4 Obstacle Avoidance Modülü
```

**PX4 Tarafında:**
- PX4 `obstacle_distance` mesajını alır
- Obstacle avoidance modülü bu veriyi kullanır
- Otonom durma/kaçınma yapar

---

## 📡 NODE DETAYLARI

### Node: `scan_to_obstacle_distance`

**Paket:** `px4_obstacle_publisher`  
**Dosya:** `src/px4_obstacle_publisher/px4_obstacle_publisher/scan_to_obstacle_distance.py`

**Görevler:**
1. `/scan` topic'ini subscribe eder
2. Scan'i 180° FOV'a filtreler
3. 36 bin'e böler (her bin 5°)
4. Her bin için mesafe hesaplar
5. PX4 formatında mesaj oluşturur
6. `/fmu/in/obstacle_distance` topic'ine yayınlar

**QoS Ayarları:**
```python
# Publisher QoS (PX4 için)
QoSProfile(
    reliability=BEST_EFFORT,  # PX4 BEST_EFFORT bekliyor
    history=KEEP_LAST,
    depth=1  # Son mesaj yeterli
)

# Subscriber QoS (LaserScan için)
qos_profile_sensor_data  # Sensor data için optimize edilmiş
```

**Performans:**
- CPU kullanımı: <5% (single core)
- Memory kullanımı: <50 MB
- Latency: <50 ms (scan → obstacle_distance)

---

## 📨 MESAJ FORMATI

### Input: `/scan` (sensor_msgs/LaserScan)

```yaml
header:
  stamp: <timestamp>
  frame_id: "laser_frame"
angle_min: -3.14159 (rad)  # -180°
angle_max: 3.14159 (rad)    # +180°
angle_increment: ~0.0087 (rad)  # ~0.5°
time_increment: 0.0
scan_time: ~0.1 (s)  # ~10 Hz
range_min: 0.1 (m)
range_max: 16.0 (m)
ranges: [float32 array]  # Mesafe değerleri (m)
intensities: [float32 array]  # Yoğunluk değerleri
```

---

### Output: `/fmu/in/obstacle_distance` (px4_msgs/ObstacleDistance)

```yaml
timestamp: <microseconds>  # Mesaj zamanı
frame: 12  # MAV_FRAME_BODY_FRD (Body Forward-Right-Down)
sensor_type: 0  # MAV_DISTANCE_SENSOR_LASER
increment: 5.0  # Her bin 5° genişliğinde
angle_offset: -90.0  # Bin 0 = -90° (sol)
min_distance: 10  # Minimum mesafe (cm)
max_distance: 1600  # Maksimum mesafe (cm)
distances: [uint16 array, 72 elements]
  - distances[0..35]: Mesafe değerleri (cm)
    - Value: Mesafe (cm)
    - max_distance + 1: No obstacle
    - UINT16_MAX (65535): Unknown
  - distances[36..71]: UINT16_MAX (unused)
```

**Distances Array Detayı:**

| Bin Index | Açı Aralığı | Açıklama | Örnek Değer |
|-----------|-------------|----------|-------------|
| 0 | -90° to -85° | Sol taraf | 300 cm |
| 9 | -45° to -40° | Sol-ön | 200 cm |
| 18 | 0° to +5° | **ÖN/CENTER** ⭐ | 150 cm |
| 27 | +40° to +45° | Sağ-ön | 180 cm |
| 35 | +85° to +90° | Sağ taraf | 280 cm |

**Önemli:** `distances[18]` = 0° (tam ön) - PX4 modülü bu sektöre bakıyor!

---

## ⚙️ PARAMETRELER VE AYAR MANTIĞI

### Temel Parametreler

**Dosya:** `src/px4_obstacle_publisher/config/px4_obstacle_publisher.yaml`

#### 1. Topic Parametreleri

```yaml
scan_topic: /scan  # Input LaserScan topic
out_topic: /fmu/in/obstacle_distance  # Output ObstacleDistance topic
```

#### 2. FOV ve Bin Parametreleri

```yaml
fov_deg: 180.0  # Field of view (degrees) - Ön 180°
bin_deg: 5.0    # Bin size (degrees) - Her bin 5° genişliğinde
```

**Hesaplama:**
- Bin count = FOV / bin_deg = 180° / 5° = 36 bins
- Bin 0: -90° (sol)
- Bin 18: 0° (ön)
- Bin 35: +85° (sağ)

#### 3. Distance Parametreleri

```yaml
min_cm: 0  # 0 = otomatik (LaserScan.range_min'den alır)
max_cm: 0  # 0 = otomatik (LaserScan.range_max'den alır)
```

**Otomatik Hesaplama:**
- `min_cm = 0` ise: `LaserScan.range_min * 100` (clamped 1-2000 cm)
- `max_cm = 0` ise: `LaserScan.range_max * 100` (clamped min+1-60000 cm)

**Örnek (YDLIDAR G2):**
- `range_min: 0.1 m` → `min_cm: 10 cm`
- `range_max: 16.0 m` → `max_cm: 1600 cm`

#### 4. Açı Dönüşüm Parametreleri

```yaml
invert_angle: true  # LaserScan CCW → PX4 CW dönüşümü
yaw_offset_deg: 0.0  # Mounting yaw offset (degrees)
```

**invert_angle:**
- `true`: LaserScan açı yönünü ters çevirir (CCW → CW)
- `false`: Açı yönünü olduğu gibi bırakır
- **Neden?** LaserScan genelde CCW (counter-clockwise), PX4 CW (clockwise) bekler

**yaw_offset_deg:**
- LiDAR'ın robot üzerindeki montaj açısı
- Örnek: LiDAR 10° sağa dönük montajlıysa → `yaw_offset_deg: 10.0`

#### 5. Bin Reduction Parametreleri

```yaml
use_quantile: false  # Quantile kullan (gürültü azaltma)
quantile: 0.10  # 10th percentile (en küçük %10)
```

**use_quantile:**
- `false`: Her bin için **minimum** mesafeyi kullan (daha agresif)
- `true`: Her bin için **quantile** kullan (gürültü azaltma)

**quantile:**
- `0.10` = 10th percentile (en küçük %10)
- `0.20` = 20th percentile (en küçük %20)
- Daha yüksek quantile = daha az gürültü, ama daha geç tepki

**Örnek:**
```
Bin'de 10 nokta var: [50, 52, 55, 60, 65, 70, 75, 80, 85, 90] cm

use_quantile: false → min = 50 cm
use_quantile: true, quantile: 0.10 → 10th percentile = 50 cm
use_quantile: true, quantile: 0.20 → 20th percentile = 52 cm
```

#### 6. Publish Throttle

```yaml
publish_hz: 0.0  # 0 = her scan'de publish (önerilen)
```

**publish_hz:**
- `0.0`: Her scan geldiğinde publish et (önerilen)
- `>0.0`: Belirtilen Hz'de throttle et (örn: 20.0 Hz)

**Neden throttle?**
- Çok yüksek publish rate gereksiz CPU kullanımı
- PX4 genelde 10-20 Hz yeterli

#### 7. Debug Parametreleri

```yaml
debug: false  # Debug logging aç/kapa
debug_print_every_n: 20  # Her N mesajda bir log yaz
```

**debug:**
- `true`: Her N mesajda bir sektör bilgilerini log'la
- `false`: Log yazma

**Debug Çıktısı:**
```
OD#20: S0=300 S1=250 S2=200 S3=150 S4=180 S5=220
```
- S0-S5: 6 sektör (her sektör 6 bin)
- Değerler: Minimum mesafe (cm)

#### 8. No Data Handling

```yaml
no_data_as_no_obstacle: false  # No data = no obstacle?
```

**no_data_as_no_obstacle:**
- `false`: No data = `UINT16_MAX` (unknown)
- `true`: No data = `max_distance + 1` (no obstacle)

**Neden Önemli?**
- Eğer scan'de bir bin için veri yoksa:
  - `false`: Unknown olarak işaretle (PX4 dikkatli olur)
  - `true`: No obstacle olarak işaretle (PX4 rahatça ilerler)

---

## 🚀 KULLANIM VE TEST

### 1. Sistem Başlatma

**Otomatik (Önerilen):**
```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

Bu script:
- Workspace'i build eder (`px4_obstacle_publisher` dahil)
- MicroXRCEAgent'ı başlatır
- ROS2 launch'ı başlatır (`full_mapping_with_obstacle.launch.py`)
- **Obstacle Distance Publisher otomatik başlar**

**Manuel:**
```bash
# Workspace'i source et
source /opt/ros/humble/setup.bash
source ~/px4_lidar_slam_ws/install/setup.bash

# Launch
ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py
```

---

### 2. Doğrulama Komutları

#### A) Node Çalışıyor mu?

```bash
ros2 node list | grep scan_to_obstacle_distance
```

**Beklenen:**
```
/scan_to_obstacle_distance
```

#### B) Topic Yayınlanıyor mu?

```bash
# Topic var mı?
ros2 topic list | grep obstacle

# Frekans kontrolü
ros2 topic hz /fmu/in/obstacle_distance

# Mesaj içeriği
ros2 topic echo /fmu/in/obstacle_distance --once
```

**Beklenen:**
- Topic: `/fmu/in/obstacle_distance`
- Type: `px4_msgs/msg/ObstacleDistance`
- Frequency: ~10 Hz (scan hızına bağlı)
- Publisher count: 1 (duplicate node yoksa)

#### C) Test Script'i

```bash
bash test_obstacle_distance.sh
```

Bu script:
- Topic var mı kontrol eder
- Frekans kontrolü yapar (10 saniye)
- Son mesajı gösterir

---

### 3. Mesaj Formatı Kontrolü

```bash
ros2 topic echo /fmu/in/obstacle_distance --once | grep -E "increment|angle_offset|distances|frame|sensor_type"
```

**Beklenen:**
```yaml
increment: 5.0
angle_offset: -90.0
frame: 12
sensor_type: 0
distances: [175, 179, 184, 10, 171, ...]  # 72 eleman
```

---

### 4. Sektör Testi

**Debug Mode Aç:**
```bash
ros2 param set /scan_to_obstacle_distance debug true
```

**Log Çıktısı:**
```
OD#20: S0=300 S1=250 S2=200 S3=150 S4=180 S5=220
```

**Sektör Açıklaması:**
- S0: Bin 0-5 (-90° to -60°) - Sol taraf
- S1: Bin 6-11 (-60° to -30°) - Sol-ön
- S2: Bin 12-17 (-30° to 0°) - Sol-ön/ön
- S3: Bin 18-23 (0° to +30°) - **ÖN/CENTER** ⭐
- S4: Bin 24-29 (+30° to +60°) - Sağ-ön
- S5: Bin 30-35 (+60° to +90°) - Sağ taraf

---

## 🔧 SORUN GİDERME

### Sorun 1: Topic Yayınlanmıyor

**Belirtiler:**
```
ros2 topic list | grep obstacle
# Çıktı yok
```

**Çözüm:**
```bash
# 1. Node çalışıyor mu?
ros2 node list | grep scan_to_obstacle_distance

# 2. /scan topic var mı?
ros2 topic hz /scan

# 3. Node log'larını kontrol et
ros2 topic echo /rosout | grep scan_to_obstacle_distance
```

**Olası Nedenler:**
- Node başlamadı
- `/scan` topic yok
- px4_msgs import hatası

---

### Sorun 2: Frekans Çok Düşük

**Belirtiler:**
```
ros2 topic hz /fmu/in/obstacle_distance
# average rate: 1.234 Hz (beklenen: ~10 Hz)
```

**Çözüm:**
```bash
# 1. /scan frekansını kontrol et
ros2 topic hz /scan

# 2. publish_hz parametresini kontrol et
ros2 param get /scan_to_obstacle_distance publish_hz

# 3. Eğer publish_hz > 0 ise, 0 yap (her scan'de publish)
ros2 param set /scan_to_obstacle_distance publish_hz 0.0
```

**Neden:**
- `publish_hz` parametresi throttle yapıyor olabilir
- `/scan` frekansı düşük olabilir

---

### Sorun 3: Açı Yönü Ters

**Belirtiler:**
- Sağa engel koyunca sol binler küçülüyor
- Sola engel koyunca sağ binler küçülüyor

**Test:**
```bash
# Debug mode aç
ros2 param set /scan_to_obstacle_distance debug true

# Robotun sağına engel koy
# Log'u kontrol et: S4, S5 küçük olmalı

# Robotun soluna engel koy
# Log'u kontrol et: S0, S1 küçük olmalı
```

**Çözüm:**
```bash
# Açı yönünü ters çevir
ros2 param set /scan_to_obstacle_distance invert_angle false
```

---

### Sorun 4: Mesafe Değerleri Yanlış

**Belirtiler:**
- Mesafe değerleri çok küçük (örn: 10 cm)
- Mesafe değerleri çok büyük (örn: 65535)

**Kontrol:**
```bash
# Mesaj içeriğini kontrol et
ros2 topic echo /fmu/in/obstacle_distance --once | grep -E "min_distance|max_distance|distances"

# min_distance ve max_distance değerlerini kontrol et
```

**Çözüm:**
```bash
# Manuel min/max ayarla
ros2 param set /scan_to_obstacle_distance min_cm 10
ros2 param set /scan_to_obstacle_distance max_cm 1600
```

---

### Sorun 5: Duplicate Node

**Belirtiler:**
```
ros2 topic info /fmu/in/obstacle_distance
# Publisher count: 3 (beklenen: 1)
```

**Neden:**
- Birden fazla launch dosyası aynı node'u başlatıyor
- `full_mapping_with_obstacle.launch.py` + `px4_imu_obstacle_only.launch.py` birlikte çalışıyor

**Çözüm:**
```bash
# 1. Hangi launch dosyaları çalışıyor?
ps aux | grep "ros2 launch"

# 2. Gereksiz launch'ı durdur
# Veya launch dosyalarını kontrol et (sadece birinde obstacle bridge olmalı)
```

---

## 📊 PARAMETRE TABLOSU (TAM LİSTE)

| Parametre | Type | Default | Açıklama |
|-----------|------|---------|----------|
| `scan_topic` | string | `/scan` | Input LaserScan topic |
| `out_topic` | string | `/fmu/in/obstacle_distance` | Output ObstacleDistance topic |
| `fov_deg` | double | `180.0` | Field of view (degrees) |
| `bin_deg` | double | `5.0` | Bin size (degrees) |
| `min_cm` | int | `0` | Min distance (0 = auto) |
| `max_cm` | int | `0` | Max distance (0 = auto) |
| `invert_angle` | bool | `true` | Invert angle (CCW → CW) |
| `yaw_offset_deg` | double | `0.0` | Mounting yaw offset (degrees) |
| `no_data_as_no_obstacle` | bool | `false` | No data = no obstacle? |
| `use_quantile` | bool | `false` | Use quantile instead of min |
| `quantile` | double | `0.10` | Quantile value (0.0-1.0) |
| `publish_hz` | double | `0.0` | Publish rate (0 = every scan) |
| `debug` | bool | `false` | Debug logging |
| `debug_print_every_n` | int | `20` | Debug print frequency |

---

## 🧪 TEST SENARYOLARI

### Test 1: Basit Engel Tespiti

```bash
# 1. Sistemi başlat
bash baslat_sistem.sh

# 2. Robotun önüne engel koy (1m mesafede)

# 3. ObstacleDistance kontrol et
ros2 topic echo /fmu/in/obstacle_distance --once | grep distances
```

**Beklenen:**
- Orta binler (index ~18) küçük değer göstermeli
- Örnek: `distances[18] = 100` (1m = 100cm)

---

### Test 2: Açı Doğrulama

```bash
# 1. Debug mode aç
ros2 param set /scan_to_obstacle_distance debug true

# 2. Robotun sağına engel koy
# Log'u kontrol et: S4, S5 küçük olmalı

# 3. Robotun soluna engel koy
# Log'u kontrol et: S0, S1 küçük olmalı
```

**Beklenen:**
- Sağ engel → Yüksek index'ler (bin[25..35]) küçük
- Sol engel → Düşük index'ler (bin[0..10]) küçük

---

### Test 3: Sürekli Yayınlama

```bash
# Test script'i çalıştır
bash test_obstacle_distance.sh
```

**Beklenen:**
- Topic bulundu ✅
- Frekans >0.5 Hz ✅
- Son mesaj alındı ✅

---

## 📝 ÖZET: SİSTEM NASIL ÇALIŞIYOR?

### 1. LiDAR Scan Alınır
- YDLIDAR G2 → `/scan` (10 Hz)

### 2. Scan → Obstacle Distance Dönüşümü
- `scan_to_obstacle_distance` node: Scan'i okur
- 180° FOV seçer (-90° to +90°)
- 36 bin'e böler (her bin 5°)
- Her bin için minimum mesafeyi hesaplar
- PX4 formatında mesaj oluşturur

### 3. PX4'e Aktarım
- `/fmu/in/obstacle_distance` → MicroXRCE-DDS → PX4
- PX4 obstacle avoidance modülü kullanır

### 4. Sonuç
- **Topic:** `/fmu/in/obstacle_distance` (sürekli yayınlanıyor ✅)
- **Format:** PX4 ObstacleDistance (36 bin, 5° increment, -90° offset)
- **Frequency:** ~10 Hz (scan hızına bağlı)

---

## 🎯 BEKLENEN DAVRANIŞ

### Doğru Çalışma:
1. ✅ Topic sürekli yayınlanıyor (~10 Hz)
2. ✅ Mesaj formatı doğru (36 bin, 5° increment)
3. ✅ Açı yönü doğru (sağ/sol test)
4. ✅ Mesafe değerleri makul (10-1600 cm arası)
5. ✅ PX4 tarafında alınıyor (QGC'de kontrol edilmeli)

### Yanlış Çalışma (Sorunlar):
1. ❌ Topic yayınlanmıyor → Node çalışmıyor
2. ❌ Frekans çok düşük → publish_hz throttle yapıyor
3. ❌ Açı yönü ters → invert_angle yanlış
4. ❌ Mesafe değerleri yanlış → min_cm/max_cm yanlış

---

## 🔍 SORUN GİDERME KOMUTLARI

### Node Kontrolü
```bash
ros2 node list | grep scan_to_obstacle_distance
ros2 node info /scan_to_obstacle_distance
ros2 param list /scan_to_obstacle_distance
```

### Topic Kontrolü
```bash
ros2 topic list | grep obstacle
ros2 topic info /fmu/in/obstacle_distance
ros2 topic hz /fmu/in/obstacle_distance
ros2 topic echo /fmu/in/obstacle_distance --once
```

### Test Script'i
```bash
bash test_obstacle_distance.sh
```

---

**Son Güncelleme:** 2025-12-26  
**Durum:** Sistem çalışır vaziyette, sürekli yayınlanıyor ✅
