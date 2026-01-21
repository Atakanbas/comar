# Companion Computer - Lidar Verisi PX4'e Aktarım Rehberi

## 📋 Genel Bakış

Bu dokümantasyon, companion computer'da çalışan lidar sensöründen gelen 7 sektörlü veriyi PX4 autopilot'a aktarmak için gereken tüm adımları içerir.

**Hedef**: 7 sektörlü lidar verisini PX4'in beklediği 72 elemanlı `obstacle_distance` formatına çevirip DDS/ROS2 üzerinden publish etmek.

---

## 🎯 Sistem Mimarisi

```
[Lidar Sensör] → [Companion Computer] → [DDS/ROS2] → [PX4 uxrce_dds_client] → [rover_lidar_guard modülü]
    7 sektör          Python/C++           Topic              Bridge              Otonom kontrol
```

---

## 📐 Veri Formatı Gereksinimleri

### Lidar Sensör Çıktısı (Girdi)

- **Format**: 7 sektörlü array
- **Birim**: Metre (m) veya santimetre (cm)
- **FOV**: 150° (ön tarafta)
- **Sektör dağılımı**: Her sektör ~21.43° genişliğinde

**Örnek veri yapısı:**
```python
lidar_7_sectors = [
    3.0,   # Sektör 0: Sol taraf (-75° ile -53.6°)
    2.5,   # Sektör 1: Sol-orta (-53.6° ile -32.1°)
    2.0,   # Sektör 2: Sol-ön (-32.1° ile -10.7°)
    1.5,   # Sektör 3: ÖN/CENTER (-10.7° ile +10.7°) ⭐
    1.8,   # Sektör 4: Sağ-ön (+10.7° ile +32.1°)
    2.2,   # Sektör 5: Sağ-orta (+32.1° ile +53.6°)
    2.8    # Sektör 6: Sağ taraf (+53.6° ile +75°)
]  # Birim: metre
```

### PX4 Beklentisi (Çıktı)

- **Format**: 72 elemanlı `uint16_t` array
- **Birim**: Santimetre (cm)
- **FOV**: 180° (tam dairesel, ama sadece 150° kullanılacak)
- **Increment**: 5° (her bin 5° genişliğinde)
- **angle_offset**: -75.0° (150° FOV için -75° ile +75° arası)

**Örnek çıktı:**
```python
distances_72 = [
    65535, 65535, 65535,  # Bin 0-2: Kullanılmıyor (< -75°)
    300, 300, 300, 300,   # Bin 3-6: Sektör 0 (sol)
    250, 250, 250, 250,   # Bin 7-10: Sektör 1 (sol-orta)
    200, 200, 200, 200,   # Bin 11-14: Sektör 2 (sol-ön)
    150, 150, 150, 150,   # Bin 15-18: Sektör 3 (ÖN/CENTER) ⭐
    180, 180, 180, 180,   # Bin 19-22: Sektör 4 (sağ-ön)
    220, 220, 220, 220,   # Bin 23-26: Sektör 5 (sağ-orta)
    280, 280, 280, 280,   # Bin 27-30: Sektör 6 (sağ)
    65535, 65535, ...     # Bin 31-71: Kullanılmıyor (> +75°)
]  # Birim: cm, 65535 = bilinmeyen
```

---

## 🔧 Adım Adım Implementasyon

### Adım 1: Gerekli Kütüphaneleri Yükleyin

```bash
# ROS2 (Humble veya Iron)
sudo apt update
sudo apt install ros-humble-desktop  # veya ros-iron-desktop

# PX4 MSGS (PX4-Autopilot workspace'inden)
cd ~/px4_ws
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
cd PX4-Autopilot
make px4_sitl  # İlk build için
source Tools/setup_gazebo.bash

# Python dependencies
pip3 install numpy rclpy
```

### Adım 2: Mapping Fonksiyonunu Oluşturun

**Dosya**: `lidar_to_px4_converter.py`

```python
#!/usr/bin/env python3
"""
7 sektörlü lidar verisini PX4'in beklediği 72 elemanlı array formatına çevirir.
"""

import numpy as np
from typing import List


def map_7_sectors_to_72(
    sector_7_data: List[float],
    angle_offset: float = -75.0,
    fov: float = 150.0,
    increment: float = 5.0,
    min_distance: int = 10,
    max_distance: int = 1600
) -> List[int]:
    """
    7 sektörlü lidar verisini 72 elemanlı PX4 array'ine map eder.

    Args:
        sector_7_data: 7 elemanlı array [sol, ..., ön, ..., sağ]
                      Birim: metre (m) veya santimetre (cm)
        angle_offset: İlk sektörün açısı (default: -75°)
        fov: Field of view (default: 150°)
        increment: PX4 standard bin genişliği (default: 5°)
        min_distance: Minimum mesafe (cm)
        max_distance: Maksimum mesafe (cm)

    Returns:
        72 elemanlı array (uint16_t, cm cinsinden)
    """
    # Initialize array with "unknown" values
    distances_72 = [65535] * 72  # UINT16_MAX = unknown

    # Validate input
    if len(sector_7_data) != 7:
        raise ValueError(f"Expected 7 sectors, got {len(sector_7_data)}")

    # Calculate sector width
    sector_width = fov / 7  # ~21.43° per sector

    # Convert to cm if needed (assume input is in meters if > 100)
    sector_7_cm = []
    for dist in sector_7_data:
        if dist > 100:  # Assume meters
            sector_7_cm.append(int(dist * 100))
        else:  # Assume already in cm
            sector_7_cm.append(int(dist))

    # Map each sector to bins
    for sector_idx in range(7):
        # Calculate sector center angle
        sector_start_angle = angle_offset + (sector_idx * sector_width)
        sector_center_angle = sector_start_angle + (sector_width / 2)

        # Calculate corresponding bin index
        bin_idx = int((sector_center_angle - angle_offset) / increment + 0.5)

        # Clamp distance value
        dist_cm = sector_7_cm[sector_idx]
        if dist_cm > max_distance:
            dist_cm = max_distance + 1  # "no obstacle" marker
        elif dist_cm < min_distance:
            dist_cm = min_distance

        # Map sector to bins (each sector covers ~4.3 bins)
        bins_per_sector = int(sector_width / increment) + 1  # ~5 bins

        for offset in range(-bins_per_sector//2, bins_per_sector//2 + 1):
            neighbor_idx = bin_idx + offset

            if 0 <= neighbor_idx < 72:
                distances_72[neighbor_idx] = dist_cm

    return distances_72


def test_mapping():
    """Test fonksiyonu"""
    # Test data: 7 sektör, metre cinsinden
    test_data = [3.0, 2.5, 2.0, 1.5, 1.8, 2.2, 2.8]

    # Map to 72 elements
    result = map_7_sectors_to_72(test_data)

    print("7 sektör (m):", test_data)
    print("72 eleman (cm, ilk 35):", result[:35])
    print("Center bin (18):", result[18])


if __name__ == "__main__":
    test_mapping()
```

### Adım 3: ROS2 Node Oluşturun

**Dosya**: `lidar_px4_publisher.py`

```python
#!/usr/bin/env python3
"""
Lidar verisini alır, PX4 formatına çevirir ve DDS/ROS2 üzerinden publish eder.
"""

import rclpy
from rclpy.node import Node
from px4_msgs.msg import ObstacleDistance
import time
from lidar_to_px4_converter import map_7_sectors_to_72


class LidarPX4Publisher(Node):
    def __init__(self):
        super().__init__('lidar_px4_publisher')

        # PX4'e publish edecek publisher
        self.px4_publisher = self.create_publisher(
            ObstacleDistance,
            '/fmu/in/obstacle_distance',  # PX4 input topic
            10
        )

        # Lidar verisini alacak subscriber (kendi lidar mesaj tipinize göre değiştirin)
        # Örnek: LaserScan, PointCloud2, veya custom message
        self.lidar_subscriber = self.create_subscription(
            # YOUR_LIDAR_MSG_TYPE,  # Kendi lidar mesaj tipiniz
            # '/lidar/scan',         # Lidar topic'iniz
            # self.lidar_callback,
            # 10
        )

        # Timer-based publishing (eğer lidar subscriber yoksa)
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz

        # Test data (gerçek lidar verisi gelene kadar)
        self.test_sector_data = [3.0, 2.5, 2.0, 1.5, 1.8, 2.2, 2.8]

        self.get_logger().info('Lidar PX4 Publisher başlatıldı')

    def lidar_callback(self, msg):
        """
        Lidar mesajını alır ve PX4 formatına çevirir.

        Bu fonksiyonu kendi lidar mesaj tipinize göre uyarlayın.
        """
        # Örnek: LaserScan mesajından 7 sektör çıkar
        # ranges = msg.ranges  # 7 elemanlı array

        # Veya PointCloud2'den sektörlere böl
        # ranges = self.pointcloud_to_sectors(msg)

        # Şimdilik test data kullan
        ranges = self.test_sector_data

        # PX4 formatına çevir ve publish et
        self.publish_to_px4(ranges)

    def timer_callback(self):
        """Timer-based callback (test için)"""
        # Gerçek lidar verisi yerine test data kullan
        self.publish_to_px4(self.test_sector_data)

    def publish_to_px4(self, sector_7_data):
        """
        7 sektörlü veriyi PX4 formatına çevirir ve publish eder.

        Args:
            sector_7_data: 7 elemanlı array (m veya cm)
        """
        # 72 elemanlı array'e map et
        distances_72 = map_7_sectors_to_72(
            sector_7_data,
            angle_offset=-75.0,  # 150° FOV için
            fov=150.0,
            increment=5.0,
            min_distance=10,
            max_distance=1600
        )

        # PX4 mesajı oluştur
        px4_msg = ObstacleDistance()

        # Timestamp (mikrosaniye)
        px4_msg.timestamp = int(time.time() * 1e6)

        # Frame: MAV_FRAME_BODY_FRD (12) = vehicle front aligned
        px4_msg.frame = 12

        # Sensor type: LASER (0)
        px4_msg.sensor_type = 0

        # Distances array (72 elements, cm)
        px4_msg.distances = distances_72

        # Angular parameters
        px4_msg.increment = 5.0  # Her bin 5° genişliğinde
        px4_msg.angle_offset = -75.0  # 150° FOV: -75° ile +75°

        # Distance range
        px4_msg.min_distance = 10   # Minimum 10 cm
        px4_msg.max_distance = 1600  # Maksimum 1600 cm

        # Publish
        self.px4_publisher.publish(px4_msg)

        # Debug log (isteğe bağlı)
        self.get_logger().debug(
            f'Published: center={distances_72[18]}cm, '
            f'sectors={sector_7_data}'
        )


def main(args=None):
    rclpy.init(args=args)

    node = LidarPX4Publisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

### Adım 4: Lidar Mesaj Tipine Göre Uyarlama

**LaserScan mesajı kullanıyorsanız:**

```python
from sensor_msgs.msg import LaserScan

def lidar_callback(self, msg: LaserScan):
    """LaserScan'den 7 sektöre böl"""
    ranges = msg.ranges

    # 150° FOV'u 7 sektöre böl
    # Örnek: 360° scan'den 150°'lik kısmı al
    start_idx = int(len(ranges) * (90 - 75) / 360)  # -75° başlangıç
    end_idx = int(len(ranges) * (90 + 75) / 360)    # +75° bitiş

    sector_7_data = []
    sector_size = (end_idx - start_idx) // 7

    for i in range(7):
        sector_start = start_idx + (i * sector_size)
        sector_end = sector_start + sector_size
        sector_ranges = ranges[sector_start:sector_end]

        # Minimum mesafeyi al (en yakın engel)
        min_dist = min([r for r in sector_ranges if not np.isnan(r) and r > 0])
        sector_7_data.append(min_dist)

    self.publish_to_px4(sector_7_data)
```

**PointCloud2 kullanıyorsanız:**

```python
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2

def lidar_callback(self, msg: PointCloud2):
    """PointCloud2'den 7 sektöre böl"""
    points = list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True))

    # 150° FOV'u 7 sektöre böl
    sector_7_data = [float('inf')] * 7

    for point in points:
        x, y, z = point
        distance = np.sqrt(x**2 + y**2)
        angle = np.degrees(np.arctan2(y, x))

        # -75° ile +75° arası mı?
        if -75 <= angle <= 75:
            sector_idx = int((angle + 75) / (150 / 7))
            sector_idx = max(0, min(6, sector_idx))  # Clamp to 0-6

            if distance < sector_7_data[sector_idx]:
                sector_7_data[sector_idx] = distance

    # Inf değerlerini max_distance'a çevir
    sector_7_data = [d if d != float('inf') else 16.0 for d in sector_7_data]

    self.publish_to_px4(sector_7_data)
```

### Adım 5: DDS/ROS2 Bağlantısını Kontrol Edin

**PX4 tarafında:**

```bash
# NSH terminalinde
uxrce_dds_client status
# Beklenen: "Running, connected"

# Topic'i dinle
listener obstacle_distance -r 10
# Beklenen: Veri gelmeli
```

**Companion computer tarafında:**

```bash
# Topic listesi
ros2 topic list | grep obstacle

# Topic'i dinle
ros2 topic echo /fmu/in/obstacle_distance

# Topic info
ros2 topic info /fmu/in/obstacle_distance
```

### Adım 6: Node'u Çalıştırın

```bash
# Python node'u çalıştır
python3 lidar_px4_publisher.py

# Veya ROS2 launch file ile
ros2 run your_package lidar_px4_publisher
```

---

## 📊 Mapping Tablosu (Referans)

### 7 Sektör → 72 Bin Detaylı Mapping

| Sektör | Açı Aralığı | Bin Index'leri | Açıklama | Örnek Mesafe |
|--------|-------------|----------------|----------|--------------|
| 0 | -75° ile -53.6° | 3-6 | Sol taraf | 300 cm |
| 1 | -53.6° ile -32.1° | 7-10 | Sol-orta | 250 cm |
| 2 | -32.1° ile -10.7° | 11-14 | Sol-ön | 200 cm |
| 3 | -10.7° ile +10.7° | 15-18 | **ÖN/CENTER** ⭐ | 150 cm |
| 4 | +10.7° ile +32.1° | 19-22 | Sağ-ön | 180 cm |
| 5 | +32.1° ile +53.6° | 23-26 | Sağ-orta | 220 cm |
| 6 | +53.6° ile +75° | 27-30 | Sağ taraf | 280 cm |

**Önemli**: `distances[18]` = 0° (tam ön) - PX4 modülü bu sektöre bakıyor!

---

## ⚙️ PX4 Modül Parametreleri

PX4 tarafında şu parametreleri ayarlayın:

```bash
# NSH terminalinde
param set RLG_ENABLE 1
param set RLG_DEBUG 1
param set RLG_CNTR_HALF_AN 15      # Center window ±15°
param set RLG_STOP_CM_CNT 120      # Ön tarafta 120 cm'de dur
param set RLG_CLR_CM_CNT 250       # 250 cm'de tekrar sür
param set RLG_STOP_CM_SIDE 80      # Yan tarafta 80 cm'de dur
param set RLG_PWM_DRIVE_US 900     # Sürüş PWM'i
param set RLG_PWM_STOP_US 800      # Durma PWM'i
param set RLG_PWM_RAMP_MS 0        # Ramping kapalı (direkt PWM)
param set RLG_FAIL_NO_DATA 0       # Timeout'ta durma (otonom için)
param save
```

---

## 🧪 Test Senaryoları

### Test 1: Ön tarafta engel

```python
# Test data: Ön tarafta 50 cm mesafede engel
test_data = [300, 250, 200, 0.5, 180, 220, 280]  # Sektör 3 = 0.5m = 50cm
# Beklenen: PX4 modülü BRAKE state'ine geçmeli
```

### Test 2: Sol tarafta engel

```python
# Test data: Sol tarafta 30 cm mesafede engel
test_data = [0.3, 250, 200, 150, 180, 220, 280]  # Sektör 0 = 0.3m = 30cm
# Beklenen: PX4 modülü AVOID state'ine geçmeli (eğer RLG_MODE=1)
```

### Test 3: Engelsiz yol

```python
# Test data: Tüm sektörler açık
test_data = [5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0]  # Hepsi 5m+
# Beklenen: PX4 modülü DRIVE state'inde kalmalı
```

---

## 🔍 Debug ve Troubleshooting

### Problem: Veri gelmiyor

**Kontrol listesi:**
1. DDS agent çalışıyor mu?
   ```bash
   # Companion computer'da
   ps aux | grep microxrce
   ```

2. uxrce_dds_client bağlı mı?
   ```bash
   # PX4 NSH terminalinde
   uxrce_dds_client status
   ```

3. Topic publish ediliyor mu?
   ```bash
   # Companion computer'da
   ros2 topic hz /fmu/in/obstacle_distance
   ```

### Problem: Yanlış sektör mapping

**Kontrol:**
```python
# Test mapping fonksiyonu
test_data = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0]
result = map_7_sectors_to_72(test_data)
print(f"Center bin (18): {result[18]}")  # Sektör 3 = 4.0m = 400cm olmalı
```

### Problem: PX4 modülü tepki vermiyor

**Kontrol:**
```bash
# PX4 NSH terminalinde
rover_lidar_guard status
listener obstacle_distance -n 1

# Debug logları aç
param set RLG_DEBUG 1
# Loglar görünmeli: "RLG: State=DRIVE | PWM=900 | ..."
```

---

## 📝 Özet Checklist

- [ ] Python kütüphaneleri yüklendi (rclpy, numpy, px4_msgs)
- [ ] Mapping fonksiyonu oluşturuldu (`lidar_to_px4_converter.py`)
- [ ] ROS2 node oluşturuldu (`lidar_px4_publisher.py`)
- [ ] Lidar mesaj tipine göre callback uyarlandı
- [ ] DDS/ROS2 bağlantısı test edildi
- [ ] PX4 parametreleri ayarlandı
- [ ] Test senaryoları çalıştırıldı
- [ ] Debug logları kontrol edildi

---

## 🎯 Sonuç

Bu rehberi takip ederek:

1. ✅ 7 sektörlü lidar verisini 72 elemanlı PX4 formatına çevirebilirsiniz
2. ✅ DDS/ROS2 üzerinden PX4'e aktarabilirsiniz
3. ✅ PX4 modülü otomatik olarak engelleri tespit edip durma/kaçınma yapacaktır

**Sorularınız için**: Bu dokümantasyondaki örnek kodları kendi sisteminize göre uyarlayın.

---

## 📚 Ek Kaynaklar

- PX4 Obstacle Distance Format: `OBSTACLE_DISTANCE_FORMAT.md`
- 7 Sektör Mapping Detayları: `LIDAR_7_SECTOR_MAPPING.md`
- PX4 Modül Dokümantasyonu: `PROJECT_DOCUMENTATION.md`








