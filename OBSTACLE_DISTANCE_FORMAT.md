# Obstacle Distance Veri Formatı - Detaylı Açıklama

## 📋 Genel Bakış

`obstacle_distance` uORB topic'i, lidar sensöründen gelen mesafe verilerini içerir. Modül bu verileri kullanarak:
- **Center (ön)**: 0° yönünde engel tespiti
- **Left (sol)**: Sol tarafta engel tespiti
- **Right (sağ)**: Sağ tarafta engel tespiti

yapar.

## 📐 Veri Yapısı

### Mesaj Formatı (obstacle_distance_s)

```cpp
struct obstacle_distance_s {
    uint64_t timestamp;        // Zaman damgası (mikrosaniye)
    uint8_t frame;             // Koordinat sistemi (12 = MAV_FRAME_BODY_FRD)
    uint8_t sensor_type;       // Sensör tipi (0 = LASER)
    uint16_t distances[72];    // 72 sektörlü mesafe array'i (cm cinsinden)
    float increment;           // Her sektörün açısal genişliği (derece)
    uint16_t min_distance;     // Minimum ölçüm mesafesi (cm)
    uint16_t max_distance;     // Maksimum ölçüm mesafesi (cm)
    float angle_offset;        // İlk sektörün (index 0) açısal offset'i (derece)
};
```

## 🎯 Açısal Koordinat Sistemi

### angle_offset Açıklaması

`angle_offset`: **distances[0]** sektörünün gerçek açısını belirtir.

**Örnek:**
- `angle_offset = -90°` → `distances[0]` = **-90°** yönünde (sol taraf)
- `angle_offset = 0°` → `distances[0]` = **0°** yönünde (ön/ileri)
- `angle_offset = +90°` → `distances[0]` = **+90°** yönünde (sağ taraf)

### increment Açıklaması

`increment`: Her sektör arasındaki açısal fark.

**Örnek:**
- `increment = 5°` → Her sektör 5° genişliğinde
- `angle_offset = -90°` → `distances[0]` = -90°, `distances[1]` = -85°, `distances[2]` = -80°, ...

### Center (0°) Bin Hesaplama

Modül, **0° (ileri/ön)** yönünü şu formülle hesaplar:

```cpp
center_bin = (0° - angle_offset) / increment
```

**Örnek (mevcut verileriniz):**
- `angle_offset = -90°`
- `increment = 5°`
- `center_bin = (0 - (-90)) / 5 = 90 / 5 = 18`

Yani **`distances[18]` = 0° (ileri/ön)** yönünde!

## 📊 Sektör Haritası (Mevcut Verileriniz İçin)

### angle_offset = -90°, increment = 5° için:

```
Index | Açı  | Yön        | Açıklama
------|------|------------|------------------
  0   | -90° | Sol        | Sol taraf (90° sol)
  1   | -85° | Sol        |
  2   | -80° | Sol        |
 ...  | ...  | ...        |
 18   |  0°  | İLERİ/ÖN   | ⭐ CENTER (modül buraya bakar)
 19   | +5°  | Sağ        |
 20   | +10° | Sağ        |
 ...  | ...  | ...        |
 36   | +90° | Sağ        | Sağ taraf (90° sağ)
 ...  | ...  | ...        |
 71   | +265°|            | (360° döngü)
```

### Center Window (±15°)

Modül, **center window** olarak `±RLG_CNTR_HALF_AN` (varsayılan 15°) kullanır:

- **Center bin**: `distances[18]` (0°)
- **Start bin**: `distances[15]` (-15°)
- **End bin**: `distances[21]` (+15°)

**Hesaplama:**
```cpp
center_bin = 18
half_window_bins = 15° / 5° = 3
start_bin = 18 - 3 = 15
end_bin = 18 + 3 = 21
```

## 🔍 Mesafe Değerleri

### Geçerli Değerler

- **0 - max_distance**: Gerçek mesafe (cm cinsinden)
  - Örnek: `distances[18] = 120` → 120 cm mesafede engel var

### Geçersiz/Boş Değerler

- **UINT16_MAX (65535)**: Bilinmeyen/kullanılmayan sektör
- **max_distance + 1**: Engelle yok (açık alan)
  - Örnek: `max_distance = 1600` → `distances[18] = 1601` → engel yok

## 🚗 Frame (Koordinat Sistemi)

### MAV_FRAME_BODY_FRD (12) - Önerilen

**Açıklama**: Araç gövdesi koordinat sistemi (Front-Right-Down)
- **0°**: Araç önü (ileri)
- **+90°**: Araç sağı
- **-90°**: Araç solu
- **+180°**: Araç arkası

**Kullanım**: Rover için ideal, çünkü araç yönüne göre sabit.

### MAV_FRAME_GLOBAL (0) - Alternatif

**Açıklama**: Global koordinat sistemi (Kuzey hizalı)
- **0°**: Kuzey
- **+90°**: Doğu
- **-90°**: Batı

**Kullanım**: GPS/kompas ile hizalanmış veriler için.

## 📝 Beklenen Veri Formatı

### Minimum Gereksinimler

```yaml
frame: 12                    # MAV_FRAME_BODY_FRD (önerilen)
sensor_type: 0              # MAV_DISTANCE_SENSOR_LASER
distances: [72 eleman]      # uint16_t array, cm cinsinden
increment: 5.0              # Her sektör 5° (veya başka değer)
min_distance: 10            # Minimum 10 cm
max_distance: 1600          # Maksimum 1600 cm (veya sensörünüzün max değeri)
angle_offset: -90.0         # İlk sektörün açısı (sensör montajına göre)
```

### Örnek Veri (Mevcut Formatınız)

```cpp
obstacle_distance_s {
    timestamp: 570704757,
    frame: 12,                    // MAV_FRAME_BODY_FRD ✅
    sensor_type: 0,               // LASER ✅
    distances: [
        24, 10, 20, 21, 10, 10, 10, 10, 50, 10, 10, 10, 229, 10, 590, 10, 327, 325,  // 0-17 (sol taraf)
        10, 10, 329, 10, 10, 346, 10, 10, 10, 417, 10, 10, 10, 10, 10, 29, 10, 10,  // 18-35 (center window)
        65535, 65535, ..., 65535  // 36-71 (sağ taraf, boş)
    ],
    increment: 5.0,               // Her sektör 5° ✅
    min_distance: 10,             // Min 10 cm ✅
    max_distance: 1600,           // Max 1600 cm ✅
    angle_offset: -90.0           // distances[0] = -90° ✅
}
```

## 🎯 Modülün Veri Yorumlaması

### 1. Center Obstacle Detection

Modül şu sektörleri kontrol eder:
- **Center bin**: `distances[18]` (0°)
- **Center window**: `distances[15]` ile `distances[21]` arası (±15°)

**Kural**: Herhangi bir sektörde mesafe < `RLG_STOP_CM_CNT` (varsayılan 120 cm) ise → **BRAKE**

### 2. Side Obstacle Detection

Modül şu sektörleri kontrol eder:
- **Left side**: `distances[0]` ile `distances[14]` arası (< -15°)
- **Right side**: `distances[22]` ile `distances[71]` arası (> +15°)

**Kural**: Herhangi bir sektörde mesafe < `RLG_STOP_CM_SIDE` (varsayılan 80 cm) ise → **AVOID** (eğer `RLG_MODE=1`)

## 🔧 Veri Sağlama İçin Gereksinimler

### Companion Computer Tarafında

1. **Lidar verilerini okuyun** (ROS2 topic veya direkt sensör)
2. **72 sektörlü array oluşturun**:
   - Her sektör 5° genişliğinde (veya `increment` değeriniz)
   - Mesafeleri **cm** cinsinden hesaplayın
3. **angle_offset'i doğru ayarlayın**:
   - Lidar'ın montaj açısına göre
   - Örnek: Lidar sola 90° dönük monte edilmişse → `angle_offset = -90°`
4. **Frame'i ayarlayın**: `MAV_FRAME_BODY_FRD (12)` önerilir
5. **DDS/ROS2 üzerinden publish edin**: `/fmu/in/obstacle_distance` topic'ine

### Örnek Python Kodu (ROS2)

```python
import rclpy
from rclpy.node import Node
from px4_msgs.msg import ObstacleDistance
import numpy as np

class LidarPublisher(Node):
    def __init__(self):
        super().__init__('lidar_publisher')
        self.publisher_ = self.create_publisher(
            ObstacleDistance,
            '/fmu/in/obstacle_distance',
            10
        )

    def publish_lidar_data(self, lidar_ranges):
        """
        lidar_ranges: 72 elemanlı array, cm cinsinden mesafeler
        """
        msg = ObstacleDistance()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)  # microseconds
        msg.frame = 12  # MAV_FRAME_BODY_FRD
        msg.sensor_type = 0  # LASER

        # Mesafeleri array'e kopyala
        for i in range(72):
            if i < len(lidar_ranges):
                dist = int(lidar_ranges[i] * 100)  # m'den cm'ye çevir
                if dist > 1600:
                    msg.distances[i] = 1601  # max_distance + 1 (engel yok)
                elif dist < 10:
                    msg.distances[i] = 10  # min_distance
                else:
                    msg.distances[i] = dist
            else:
                msg.distances[i] = 65535  # UINT16_MAX (bilinmeyen)

        msg.increment = 5.0  # Her sektör 5°
        msg.min_distance = 10
        msg.max_distance = 1600
        msg.angle_offset = -90.0  # distances[0] = -90° (sensör montajına göre)

        self.publisher_.publish(msg)
```

## ⚠️ Önemli Notlar

1. **angle_offset**: Sensörünüzün montaj açısına göre ayarlayın
   - Ön tarafa bakıyorsa: `angle_offset = 0°`
   - Sola 90° dönükse: `angle_offset = -90°`
   - Sağa 90° dönükse: `angle_offset = +90°`

2. **increment**: Sensörünüzün FOV'una göre ayarlayın
   - 180° FOV, 72 sektör → `increment = 180/72 = 2.5°`
   - 180° FOV, 36 sektör → `increment = 180/36 = 5°`

3. **distances array**: Her zaman 72 eleman olmalı (PX4 standardı)

4. **Mesafe birimi**: Her zaman **cm** cinsinden

5. **Frame**: Rover için `MAV_FRAME_BODY_FRD (12)` kullanın

## 🧪 Test İçin Veri Formatı

Eğer test verisi oluşturmak isterseniz:

```python
# Test: Ön tarafta 50 cm mesafede engel
test_distances = [65535] * 72
test_distances[18] = 50  # Center (0°) - 50 cm engel
test_distances[17] = 55  # -5°
test_distances[19] = 45  # +5°

# Test: Sol tarafta 30 cm mesafede engel
test_distances[10] = 30  # -40° (sol taraf)

# Test: Sağ tarafta 40 cm mesafede engel
test_distances[26] = 40  # +40° (sağ taraf)
```

## 📌 Özet

**Modül şu verileri bekliyor:**
- ✅ `frame = 12` (MAV_FRAME_BODY_FRD)
- ✅ `distances[72]` array (cm cinsinden)
- ✅ `increment = 5.0°` (veya sensörünüzün değeri)
- ✅ `angle_offset = -90.0°` (veya sensör montajınıza göre)
- ✅ `min_distance = 10` cm
- ✅ `max_distance = 1600` cm (veya sensörünüzün max değeri)

**Modül şu sektörleri kontrol eder:**
- **Center (ön)**: `distances[18]` (0°) ve ±15° window
- **Left (sol)**: `distances[0-14]` (< -15°)
- **Right (sağ)**: `distances[22-71]` (> +15°)

Bu formatı sağladığınızda modül otomatik olarak engelleri tespit edip durma/kaçınma işlemlerini yapacaktır!








