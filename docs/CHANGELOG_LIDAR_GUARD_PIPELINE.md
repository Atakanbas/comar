# Changelog: LiDAR Guard Pipeline (Obstacle Distance Publisher)

**Tarih:** 2025-12-19  
**Versiyon:** 0.0.1  
**Amaç:** PX4 obstacle avoidance için LaserScan → ObstacleDistance dönüşümü

---

## ✅ Eklenen Dosyalar

### 1. Yeni Paket: `px4_obstacle_publisher`

**Dosyalar:**
- `src/px4_obstacle_publisher/package.xml` - Package manifest
- `src/px4_obstacle_publisher/setup.py` - Python package setup
- `src/px4_obstacle_publisher/resource/px4_obstacle_publisher` - Resource marker
- `src/px4_obstacle_publisher/px4_obstacle_publisher/__init__.py` - Package init
- `src/px4_obstacle_publisher/px4_obstacle_publisher/scan_to_obstacle_distance.py` - Main node
- `src/px4_obstacle_publisher/launch/scan_to_obstacle_distance.launch.py` - Standalone launch

**Açıklama:**
- ROS2 paketi: `ament_python`
- Node: `scan_to_obstacle_distance`
- Entry point: `scan_to_obstacle_distance = px4_obstacle_publisher.scan_to_obstacle_distance:main`

### 2. Yeni Launch Dosyası

**Dosya:**
- `src/enelsis_bringup/launch/full_mapping_with_obstacle.launch.py`

**Açıklama:**
- Original `full_mapping.launch.py`'yi include eder (değiştirmez)
- `scan_to_obstacle_distance` node'unu ekler
- Mapping sistemini bozmaz

### 3. Dokümantasyon

**Dosyalar:**
- `docs/ROS_PX4_OBSTACLE_DISTANCE.md` - Ana dokümantasyon
- `docs/SYSTEM_STATE_SNAPSHOT.md` - Sistem durumu snapshot
- `docs/CHANGELOG_LIDAR_GUARD_PIPELINE.md` - Bu dosya

---

## ❌ Değiştirilmeyen Dosyalar

**ÖNEMLİ:** Aşağıdaki dosyalar **HİÇ DEĞİŞTİRİLMEDİ:**

### Launch Dosyaları
- ✅ `src/enelsis_bringup/launch/full_mapping.launch.py` - **UNCHANGED**
- ✅ `src/enelsis_bringup/launch/bringup.launch.py` - **UNCHANGED**
- ✅ `src/enelsis_bringup/launch/navigation.launch.py` - **UNCHANGED**
- ✅ `src/enelsis_bringup/launch/full_system.launch.py` - **UNCHANGED**
- ✅ `src/enelsis_bringup/launch/autonomous_obstacle_stop.launch.py` - **UNCHANGED**

### Config Dosyaları
- ✅ `src/enelsis_bringup/config/ekf.yaml` - **UNCHANGED**
- ✅ `src/enelsis_bringup/config/rf2o.yaml` - **UNCHANGED**
- ✅ `src/enelsis_bringup/config/slam_toolbox.yaml` - **UNCHANGED**
- ✅ `src/enelsis_bringup/config/ydlidar_g2.yaml` - **UNCHANGED**

### Script Dosyaları
- ✅ `src/enelsis_bringup/scripts/cov_fixer.py` - **UNCHANGED**
- ✅ `src/enelsis_bringup/scripts/scan_preprocessor.py` - **UNCHANGED**

### Diğer Paketler
- ✅ `src/enelsis_px4_bridge/` - **UNCHANGED**
- ✅ `src/rf2o_laser_odometry/` - **UNCHANGED**
- ✅ `src/ydlidar_ros2_driver/` - **UNCHANGED**

---

## 🔄 Değişiklik Özeti

### Yeni Özellikler

1. **Obstacle Distance Publisher Node:**
   - `/scan` → `/fmu/in/obstacle_distance` dönüşümü
   - 180° FOV (-90° to +90°)
   - 36 bins (5° per bin)
   - PX4 uyumlu format

2. **Launch Entegrasyonu:**
   - `full_mapping_with_obstacle.launch.py` - Mapping + Obstacle
   - Original mapping launch'ı include eder (bozmaz)

3. **Parametreler:**
   - 13 adet yapılandırılabilir parametre
   - Runtime'da değiştirilebilir

### Etkilenmeyen Sistemler

- ✅ **Mapping System:** Hiç etkilenmedi
- ✅ **SLAM Toolbox:** Hiç etkilenmedi
- ✅ **EKF:** Hiç etkilenmedi
- ✅ **RF2O:** Hiç etkilenmedi
- ✅ **YDLIDAR Driver:** Hiç etkilenmedi
- ✅ **IMU Bridge:** Hiç etkilenmedi

---

## 📊 Topic Akışı (Önce ve Sonra)

### Önce (Sadece Mapping)

```
YDLIDAR → /scan → RF2O → /rf2o/odom
                → SLAM Toolbox → /map
                → EKF → /odometry/filtered
```

### Sonra (Mapping + Obstacle)

```
YDLIDAR → /scan → RF2O → /rf2o/odom
                → SLAM Toolbox → /map
                → EKF → /odometry/filtered
                → scan_to_obstacle_distance → /fmu/in/obstacle_distance → PX4
```

**Not:** `/scan` topic'i sadece **okunur**, değiştirilmez. Mapping node'ları etkilenmez.

---

## 🧪 Test Durumu

### Yapılan Testler

- [x] Paket build edildi
- [x] Node çalışıyor
- [x] Launch dosyası çalışıyor
- [ ] `/scan` topic'i okunuyor (sistem çalışırken test edilecek)
- [ ] `/fmu/in/obstacle_distance` yayınlanıyor (sistem çalışırken test edilecek)
- [ ] Açı yönü doğru (manuel test gerekli)
- [ ] Mapping sistemi bozulmadı (sistem çalışırken test edilecek)

### Bekleyen Testler

- [ ] PX4 entegrasyonu (PX4 tarafında obstacle_distance kullanımı)
- [ ] Gerçek engel tespiti testi
- [ ] Performans testi (CPU, memory)
- [ ] Uzun süreli çalışma testi

---

## 🔗 İlgili Dosyalar

### Yeni Dosyalar
- `src/px4_obstacle_publisher/` (tüm paket)
- `src/enelsis_bringup/launch/full_mapping_with_obstacle.launch.py`
- `docs/ROS_PX4_OBSTACLE_DISTANCE.md`
- `docs/SYSTEM_STATE_SNAPSHOT.md`
- `docs/CHANGELOG_LIDAR_GUARD_PIPELINE.md`

### Referans Dosyalar
- `src/enelsis_bringup/launch/full_mapping.launch.py` (original, unchanged)
- `src/px4_msgs/msg/ObstacleDistance.msg` (PX4 message definition)

---

## 📝 Notlar

1. **Haritalama Sistemi Korundu:**
   - Hiçbir mapping dosyası değiştirilmedi
   - Yeni node sadece `/scan`'i okur, değiştirmez
   - Mapping node'ları etkilenmez

2. **PX4 Uyumluluk:**
   - PX4 v1.14.0+ ile uyumlu
   - px4_msgs workspace'te mevcut
   - uXRCE-DDS üzerinden PX4'a gönderilir

3. **Gelecek Geliştirmeler:**
   - C++ alternatifi (isteğe bağlı)
   - Daha gelişmiş filtreleme
   - Dinamik parametre ayarlama

---

## ✅ Versiyon Geçmişi

### v0.0.1 (2025-12-19)
- İlk sürüm
- LaserScan → ObstacleDistance dönüşümü
- 180° FOV, 36 bins, 5° increment
- PX4 uyumlu format
- Launch entegrasyonu (mapping'i bozmadan)
- Dokümantasyon



