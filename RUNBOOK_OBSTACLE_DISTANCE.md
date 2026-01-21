# 🚀 RUNBOOK: Obstacle Distance Publisher

## 📋 Hızlı Başlangıç

### 1. Temiz Build

```bash
cd ~/px4_lidar_slam_ws

# Workspace'i source et
source /opt/ros/humble/setup.bash

# Yeni paketi build et
colcon build --packages-select px4_obstacle_publisher enelsis_bringup --symlink-install

# Workspace'i source et
source install/setup.bash
```

**Beklenen Çıktı:**
```
Finished <<< px4_obstacle_publisher [X.XXs]
Finished <<< enelsis_bringup [X.XXs]
Summary: 2 packages finished
```

---

## 🎯 Çalıştırma

### Seçenek 1: Mapping + Obstacle (Önerilen)

```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash

# Haritalama + Obstacle distance birlikte
ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py
```

**Avantajlar:**
- Tek komutla her şey başlar
- Mapping sistemi çalışır
- Obstacle distance yayınlanır

### Seçenek 2: Sadece Obstacle Publisher

```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash

# Sadece obstacle publisher (scan topic'i mevcut olmalı)
ros2 launch px4_obstacle_publisher scan_to_obstacle_distance.launch.py
```

**Kullanım:**
- Mapping sistemi zaten çalışıyorsa
- Sadece obstacle publisher eklemek istiyorsan

### Seçenek 3: Manuel Node Başlatma

```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash

# Node'u manuel başlat
ros2 run px4_obstacle_publisher scan_to_obstacle_distance
```

---

## ✅ Doğrulama Komutları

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
- Hz: ≥10 Hz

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
- Hz: 20 Hz
- `increment`: 5.0
- `angle_offset`: -90.0
- `distances[0..35]`: Dolu (cm)
- `distances[36..71]`: UINT16_MAX (65535)

### C) Node Çalışıyor mu?

```bash
# Node listesi
ros2 node list | grep scan_to_obstacle_distance

# Node bilgisi
ros2 node info /scan_to_obstacle_distance

# Parametreler
ros2 param list /scan_to_obstacle_distance
```

**Beklenen:**
- Node: `scan_to_obstacle_distance`
- Subscriptions: `/scan`
- Publishers: `/fmu/in/obstacle_distance`

### D) Açı Yönü Doğru mu?

```bash
# Debug mode aç
ros2 param set /scan_to_obstacle_distance debug true

# Robotun sağına engel koy
# ObstacleDistance kontrol et
ros2 topic echo /fmu/in/obstacle_distance --once | grep -A 5 distances

# Beklenen: Yüksek index'ler (bin[25..35]) küçük değer göstermeli
```

**Eğer ters ise:**
```bash
ros2 param set /scan_to_obstacle_distance invert_angle false
```

---

## 🔧 Sorun Giderme

### Sorun 1: `/scan` Topic Yok

**Belirtiler:**
```
WARNING: topic [/scan] does not appear to be published yet
```

**Çözüm:**
```bash
# 1. LiDAR driver çalışıyor mu?
ros2 node list | grep ydlidar

# 2. LiDAR cihaz bağlı mı?
ls -la /dev/ydlidar_g2

# 3. Haritalama sistemi başlat
bash baslat_sistem.sh
```

### Sorun 2: px4_msgs Import Hatası

**Belirtiler:**
```
ImportError: cannot import name 'ObstacleDistance' from 'px4_msgs.msg'
```

**Çözüm:**
```bash
# 1. px4_msgs build edilmiş mi?
ros2 pkg list | grep px4_msgs

# 2. px4_msgs build et
colcon build --packages-select px4_msgs

# 3. Workspace source et
source install/setup.bash
```

### Sorun 3: Node Başlamıyor

**Belirtiler:**
```
Node not found: scan_to_obstacle_distance
```

**Çözüm:**
```bash
# 1. Paket build edilmiş mi?
ros2 pkg list | grep px4_obstacle_publisher

# 2. Paketi build et
colcon build --packages-select px4_obstacle_publisher

# 3. Workspace source et
source install/setup.bash
```

### Sorun 4: Açı Yönü Ters

**Belirtiler:**
- Sağa engel koyunca sol binler küçülüyor
- Sola engel koyunca sağ binler küçülüyor

**Çözüm:**
```bash
ros2 param set /scan_to_obstacle_distance invert_angle false
```

---

## 📊 Performans Kontrolü

### CPU Kullanımı

```bash
# Node process'ini bul
ps aux | grep scan_to_obstacle_distance

# CPU kullanımını kontrol et
top -p $(pgrep -f scan_to_obstacle_distance)
```

**Beklenen:** <5% CPU (single core)

### Memory Kullanımı

```bash
# Memory kullanımını kontrol et
ps aux | grep scan_to_obstacle_distance | awk '{print $6}'
```

**Beklenen:** <50 MB

### Latency

```bash
# Scan → ObstacleDistance latency
ros2 topic delay /fmu/in/obstacle_distance
```

**Beklenen:** <50 ms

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

**Beklenen:**
- Sağ engel → yüksek index'ler küçük
- Sol engel → düşük index'ler küçük

### Test 3: Mapping Sistemi Bozulmadı

```bash
# 1. Mapping + Obstacle başlat
ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py

# 2. Mapping topic'lerini kontrol et
ros2 topic hz /map
ros2 topic hz /odometry/filtered
ros2 topic hz /rf2o/odom

# 3. TF tree kontrol et
ros2 run tf2_tools view_frames
```

**Beklenen:**
- Tüm mapping topic'leri çalışıyor
- TF tree doğru
- Harita oluşuyor

---

## 📝 Hızlı Referans

### Komutlar

```bash
# Build
colcon build --packages-select px4_obstacle_publisher enelsis_bringup --symlink-install

# Launch
ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py

# Topic kontrol
ros2 topic hz /fmu/in/obstacle_distance

# Mesaj görüntüle
ros2 topic echo /fmu/in/obstacle_distance --once

# Parametre değiştir
ros2 param set /scan_to_obstacle_distance debug true
ros2 param set /scan_to_obstacle_distance max_cm 800
```

### Parametreler

```bash
# Engel mesafesini artır
ros2 param set /scan_to_obstacle_distance max_cm 800

# Quantile'ı değiştir
ros2 param set /scan_to_obstacle_distance quantile 0.20

# Debug aç
ros2 param set /scan_to_obstacle_distance debug true

# Açı yönünü ters çevir
ros2 param set /scan_to_obstacle_distance invert_angle false
```

---

## ✅ Checklist

### İlk Kurulum
- [ ] Paket build edildi
- [ ] Workspace source edildi
- [ ] px4_msgs mevcut ve build edilmiş

### Çalıştırma
- [ ] Launch dosyası çalıştırıldı
- [ ] Node başladı
- [ ] `/scan` topic'i mevcut
- [ ] `/fmu/in/obstacle_distance` yayınlanıyor

### Doğrulama
- [ ] Mesaj formatı doğru (36 bin, 5° increment, -90° offset)
- [ ] Açı yönü doğru (sağ/sol test)
- [ ] Mapping sistemi çalışıyor
- [ ] Performans kabul edilebilir

---

## 🎯 Sonuç

✅ **Paket oluşturuldu:** `px4_obstacle_publisher`  
✅ **Node yazıldı:** `scan_to_obstacle_distance`  
✅ **Launch entegrasyonu:** `full_mapping_with_obstacle.launch.py`  
✅ **Dokümantasyon:** Tamamlandı  
✅ **Mapping sistemi:** Bozulmadı

**Sistem hazır!** Build et ve test et. 🚀



