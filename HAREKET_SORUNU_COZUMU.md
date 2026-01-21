# 🔧 Robot Hareket Etmiyor - Sorun Çözümü

**Tarih:** 2025-12-17  
**Sorunlar:**
1. Robot hareket etmiyor (ileri-geri oynatıyor ama kımıldamıyor)
2. Harita yenilenmiyor/büyümüyor
3. Map message received diyor ama görünmüyor
4. TF'ler yayınlanmıyor (map->odom, odom->base_link)

---

## ✅ TESPİT EDİLEN SORUNLAR

### 1. RF2O Remapping Sorunu
**Sorun:** RF2O node'u `/laser_scan` dinliyor ama `/scan` yayınlanıyor  
**Çözüm:** Remapping düzeltildi: `('laser_scan', '/scan')`

### 2. RF2O Topic Adı Sorunu
**Sorun:** RF2O `/odom_rf2o` yayınlıyor ama biz `/rf2o/odom` bekliyoruz  
**Çözüm:** Remapping düzeltildi: `('odom', '/rf2o/odom')`

### 3. RF2O Duplicate Node
**Sorun:** 2 tane RF2O node çalışıyor (duplicate)  
**Çözüm:** Eski process'leri durdurup yeniden başlatın

### 4. TF Tree Eksik
**Sorun:** 
- `map -> odom` transform yok (SLAM Toolbox yayınlamıyor)
- `odom -> base_link` transform yok (EKF yayınlamıyor)
- `base_footprint -> base_link` transform yok (robot_state_publisher yayınlamıyor)

**Neden:** Odometry gelmediği için TF'ler yayınlanmıyor

---

## ✅ YAPILAN DÜZELTMELER

### 1. RF2O Config (rf2o.yaml)
```yaml
laser_scan_topic: scan  # Remapping ile /scan olacak
odom_topic: odom  # Remapping ile /rf2o/odom olacak
```

### 2. RF2O Launch Remapping
```python
remappings=[
    ('laser_scan', '/scan'),  # RF2O'nun beklediği topic: laser_scan
    ('odom', '/rf2o/odom'),   # RF2O'nun yayınladığı topic: odom
]
```

---

## 🚀 ÇÖZÜM ADIMLARI

### 1. Tüm Process'leri Durdur
```bash
cd ~/px4_lidar_slam_ws
bash durdur_sistem.sh
```

### 2. Eski RF2O Node'larını Temizle
```bash
pkill -f rf2o_laser_odometry
sleep 2
```

### 3. Sistemi Yeniden Başlat
```bash
bash baslat_sistem.sh
```

### 4. Topic'leri Kontrol Et
```bash
# RF2O odometry geliyor mu?
ros2 topic hz /rf2o/odom

# Scan geliyor mu?
ros2 topic hz /scan

# EKF filtered odometry geliyor mu?
ros2 topic hz /odometry/filtered

# Map geliyor mu?
ros2 topic hz /map
```

### 5. TF Tree Kontrolü
```bash
ros2 run tf2_tools view_frames
evince frames.pdf
```

**Beklenen TF Tree:**
```
map (SLAM Toolbox)
  └── odom (EKF)
        └── base_link (EKF)
              ├── base_footprint (robot_state_publisher)
              ├── laser_frame (robot_state_publisher)
              └── imu_link (robot_state_publisher)
```

---

## 🔍 DEBUG KOMUTLARI

### RF2O Kontrolü
```bash
# RF2O node'u çalışıyor mu?
ros2 node list | grep rf2o

# RF2O topic'leri
ros2 topic list | grep rf2o

# RF2O odometry geliyor mu?
ros2 topic echo /rf2o/odom --once
```

### EKF Kontrolü
```bash
# EKF node'u çalışıyor mu?
ros2 node list | grep ekf

# EKF filtered odometry geliyor mu?
ros2 topic echo /odometry/filtered --once

# EKF TF yayınlıyor mu?
ros2 run tf2_ros tf2_echo odom base_link
```

### SLAM Toolbox Kontrolü
```bash
# SLAM Toolbox node'u çalışıyor mu?
ros2 node list | grep slam

# Map geliyor mu?
ros2 topic echo /map --once

# SLAM Toolbox TF yayınlıyor mu?
ros2 run tf2_ros tf2_echo map odom
```

---

## ⚠️ YAYGIN SORUNLAR

### 1. RF2O "Waiting for laser_scans...."
**Neden:** `/scan` topic'i gelmiyor veya remapping yanlış  
**Çözüm:** 
- Lidar çalışıyor mu kontrol edin: `ros2 topic hz /scan`
- RF2O remapping'i kontrol edin: `('laser_scan', '/scan')`

### 2. EKF TF Yayınlamıyor
**Neden:** RF2O odometry gelmiyor veya IMU gelmiyor  
**Çözüm:**
- RF2O odometry kontrolü: `ros2 topic hz /rf2o/odom`
- IMU kontrolü: `ros2 topic hz /imu/data`
- EKF log'larını kontrol edin

### 3. SLAM Toolbox Harita Üretmiyor
**Neden:** Odometry gelmiyor veya TF eksik  
**Çözüm:**
- EKF filtered odometry kontrolü: `ros2 topic hz /odometry/filtered`
- TF tree kontrolü: `ros2 run tf2_tools view_frames`
- SLAM Toolbox log'larını kontrol edin

---

**Son Güncelleme:** 2025-12-17  
**Durum:** ✅ RF2O remapping düzeltildi, test edilmeyi bekliyor
