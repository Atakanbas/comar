# 7 Sektörlü Lidar Verisini 72 Elemanlı Array'e Mapping

## 📐 Problem

- Lidarınız **7 sektör** veriyor (her sektör ~25.7°)
- PX4 **72 elemanlı array** bekliyor (her eleman 5°)
- Sadece **150° FOV** kullanmak istiyorsunuz (ön tarafta)

## 🎯 Çözüm: Mapping Fonksiyonu

### Python Örneği

```python
import numpy as np

def map_7_sectors_to_72(sector_7_data, angle_offset=-90.0, fov=150.0):
    """
    7 sektörlü lidar verisini 72 elemanlı PX4 array'ine map eder.

    Args:
        sector_7_data: 7 elemanlı array [sol, ..., ön, ..., sağ]
                      Her eleman cm cinsinden mesafe
        angle_offset: İlk sektörün açısı (default: -90°)
        fov: Field of view (default: 150°)

    Returns:
        72 elemanlı array (PX4 formatı)
    """
    distances_72 = [65535] * 72  # Initialize with "unknown"

    # 7 sektör, 150° FOV
    sector_width = fov / 7  # ~21.43° per sector
    increment = 5.0  # PX4 standard: 5° per bin

    # Her sektörü array'e map et
    for sector_idx in range(7):
        # Sektörün merkez açısı
        sector_center_angle = angle_offset + (sector_idx * sector_width) + (sector_width / 2)

        # Array'deki karşılık gelen bin index'i
        bin_idx = int((sector_center_angle - angle_offset) / increment + 0.5)

        # Geçerli aralıkta mı kontrol et
        if 0 <= bin_idx < 72:
            # Bu sektörün değerini bin'e yaz
            distances_72[bin_idx] = int(sector_7_data[sector_idx])

            # Komşu bin'lere de yay (daha smooth mapping için)
            # Her sektör ~4.3 bin'e karşılık gelir (21.43°/5°)
            bins_to_fill = int(sector_width / increment) + 1  # ~5 bin

            for offset in range(-bins_to_fill//2, bins_to_fill//2 + 1):
                neighbor_idx = bin_idx + offset
                if 0 <= neighbor_idx < 72:
                    distances_72[neighbor_idx] = int(sector_7_data[sector_idx])

    return distances_72


# Örnek kullanım
if __name__ == "__main__":
    # 7 sektörlü test verisi (cm cinsinden)
    # [sol, sol-orta, sol-ön, ön, sağ-ön, sağ-orta, sağ]
    lidar_7_sectors = [300, 250, 200, 150, 180, 220, 280]

    # 72 elemanlı array'e map et
    distances_72 = map_7_sectors_to_72(
        lidar_7_sectors,
        angle_offset=-75.0,  # 150° FOV, -75° ile +75° arası
        fov=150.0
    )

    print(f"7 sektör: {lidar_7_sectors}")
    print(f"72 eleman (ilk 20): {distances_72[:20]}")
```

### ROS2 Node Örneği

```python
import rclpy
from rclpy.node import Node
from px4_msgs.msg import ObstacleDistance
import numpy as np

class Lidar7SectorPublisher(Node):
    def __init__(self):
        super().__init__('lidar_7_sector_publisher')
        self.publisher_ = self.create_publisher(
            ObstacleDistance,
            '/fmu/in/obstacle_distance',
            10
        )

        # 7 sektörlü lidar verisini al (örnek: ROS2 topic'ten)
        self.create_subscription(
            YourLidarMsg,  # Kendi lidar mesaj tipiniz
            '/lidar/7_sectors',
            self.lidar_callback,
            10
        )

    def map_7_to_72(self, sector_7_data, angle_offset=-75.0, fov=150.0):
        """7 sektörü 72 elemanlı array'e map et"""
        distances_72 = [65535] * 72

        sector_width = fov / 7  # ~21.43°
        increment = 5.0

        for sector_idx in range(7):
            sector_center = angle_offset + (sector_idx * sector_width) + (sector_width / 2)
            bin_idx = int((sector_center - angle_offset) / increment + 0.5)

            if 0 <= bin_idx < 72:
                # Sektör değerini bin'e yaz
                dist = int(sector_7_data[sector_idx] * 100)  # m'den cm'ye
                if dist > 1600:
                    distances_72[bin_idx] = 1601
                elif dist < 10:
                    distances_72[bin_idx] = 10
                else:
                    distances_72[bin_idx] = dist

                # Komşu bin'lere yay
                bins_to_fill = int(sector_width / increment) + 1
                for offset in range(-bins_to_fill//2, bins_to_fill//2 + 1):
                    neighbor_idx = bin_idx + offset
                    if 0 <= neighbor_idx < 72:
                        distances_72[neighbor_idx] = distances_72[bin_idx]

        return distances_72

    def lidar_callback(self, msg):
        """7 sektörlü lidar verisini al ve PX4 formatına çevir"""
        # Örnek: msg.ranges 7 elemanlı array
        sector_7_data = msg.ranges  # [m] cinsinden

        # 72 elemanlı array'e map et
        distances_72 = self.map_7_to_72(
            sector_7_data,
            angle_offset=-75.0,  # 150° FOV: -75° ile +75°
            fov=150.0
        )

        # PX4 mesajı oluştur
        px4_msg = ObstacleDistance()
        px4_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        px4_msg.frame = 12  # MAV_FRAME_BODY_FRD
        px4_msg.sensor_type = 0  # LASER
        px4_msg.distances = distances_72
        px4_msg.increment = 5.0
        px4_msg.min_distance = 10
        px4_msg.max_distance = 1600
        px4_msg.angle_offset = -75.0  # 150° FOV için -75°

        self.publisher_.publish(px4_msg)
```

## 📊 150° FOV Mapping Tablosu

### 7 Sektör → 72 Bin Mapping

```
Sektör | Açı Aralığı      | Bin Index'leri (yaklaşık) | Açıklama
-------|-------------------|---------------------------|------------------
  0    | -75° ile -53.6°  | 3-6                       | Sol taraf
  1    | -53.6° ile -32.1°| 7-10                      | Sol-orta
  2    | -32.1° ile -10.7°| 11-14                     | Sol-ön
  3    | -10.7° ile +10.7°| 15-18                     | ÖN (center) ⭐
  4    | +10.7° ile +32.1°| 19-22                     | Sağ-ön
  5    | +32.1° ile +53.6°| 23-26                     | Sağ-orta
  6    | +53.6° ile +75°  | 27-30                     | Sağ taraf
```

### angle_offset = -75° için

- `distances[0]` = -75° (sol kenar)
- `distances[18]` = 0° (ön/center) ⭐
- `distances[30]` = +75° (sağ kenar)
- `distances[31-71]` = 65535 (kullanılmıyor, 150° dışında)

## ⚙️ Modül Parametreleri

150° FOV için parametreleri ayarlayın:

```bash
# Center window açısı (ön tarafta ±15°)
param set RLG_CNTR_HALF_AN 15

# Side obstacle threshold (yan taraflar için)
param set RLG_STOP_CM_SIDE 80

# Center obstacle threshold (ön taraf için)
param set RLG_STOP_CM_CNT 120
```

## 🎯 Özet

1. **7 sektörlü veriyi alın** (companion computer'dan)
2. **72 elemanlı array'e map edin** (yukarıdaki fonksiyon ile)
3. **angle_offset = -75°** kullanın (150° FOV için)
4. **PX4'e publish edin** (`/fmu/in/obstacle_distance`)

Bu şekilde 7 sektörlü lidar verinizi PX4 modülü kullanabilir!








