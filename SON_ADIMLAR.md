# 🚀 Kurulum Son Adımlar

## ✅ Tamamlanan
- OS hazırlık ve ROS2 Humble
- Tüm paketler build edildi
- UDEV kuralları oluşturuldu
  - `/dev/ydlidar_g2 -> ttyUSB1`
  - `/dev/px4_telem2 -> ttyUSB0`

---

## 📋 Sıradaki Adımlar

### 1️⃣ PX4/QGroundControl Parametreleri

**QGroundControl'de şu parametreleri ayarlayın:**

1. **UXRCE_DDS_CFG** = `102` (TELEM2 portu)
2. **SER_TEL2_BAUD** = `921600`
3. **MAV_1_CONFIG** = `0` (TELEM2'de MAVLink'i kapat - çakışmayı önlemek için)
4. **UXRCE_DDS_DOM_ID** = `0`

**⚠️ ÖNEMLİ:** 
- QGroundControl TELEM2'den **BAĞLANMAYACAK**! USB veya başka bir port kullanın.
- Parametreleri ayarladıktan sonra **Pixhawk'ı reboot edin**.

---

### 2️⃣ MicroXRCEAgent Çalıştırma

**Terminal 1:**
```bash
cd ~/px4_lidar_slam_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
```

**Beklenen çıktı:**
```
Agent running...
```

---

### 3️⃣ ROS2 Launch ve Test

**Terminal 2:**
```bash
cd ~/px4_lidar_slam_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch enelsis_bringup full_mapping.launch.py
```

---

### 4️⃣ Doğrulama

**Yeni Terminal'de:**

**Lidar scan geliyor mu?**
```bash
ros2 topic list | grep scan
ros2 topic echo /scan --once
```

**RF2O odom üretiyor mu?**
```bash
ros2 topic echo /rf2o/odom --once
```

**IMU geliyor mu?**
```bash
ros2 topic echo /imu/data --once
```

**EKF filtered odom var mı?**
```bash
ros2 topic echo /odometry/filtered --once
```

**TF ağacı var mı?**
```bash
ros2 run tf2_tools view_frames
# Çıktı: frames.pdf oluşturur
# map->odom, odom->base_link, base_link->laser_frame, base_link->imu_link görmelisin
```

**RViz2'de:**
- Fixed Frame: `map`
- TF display aç
- RobotModel display aç
- LaserScan display: topic `/scan`

---

## 🔧 Sorun Giderme

### "QoS incompatible RELIABILITY" hatası
- `px4_to_imu_bridge.py` BEST_EFFORT QoS kullanıyor, kontrol edin

### "No transform from [base_link] to [laser_frame]"
- URDF'deki link adı ile driver config'deki `frame_id` eşleşiyor mu kontrol edin

### "Fixed frame [map] does not exist"
- RViz2'de Fixed Frame'i `odom` veya `base_link` yapın, SLAM başladıktan sonra `map` oluşur

### Lidar scan gelmiyor
- `/dev/ydlidar_g2` var mı: `ls -l /dev/ydlidar_g2`
- YDLIDAR node çalışıyor mu: `ros2 node list | grep ydlidar`

### IMU gelmiyor
- MicroXRCEAgent çalışıyor mu kontrol edin
- PX4 topic'leri var mı: `ros2 topic list | grep fmu`

---

## 📝 Hızlı Başlangıç Komutları

**Tüm sistemi başlatmak için:**

**Terminal 1 (MicroXRCEAgent):**
```bash
cd ~/px4_lidar_slam_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
```

**Terminal 2 (ROS2 Launch):**
```bash
cd ~/px4_lidar_slam_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 launch enelsis_bringup full_mapping.launch.py
```

**Terminal 3 (Doğrulama):**
```bash
cd ~/px4_lidar_slam_ws && source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 topic list
ros2 topic echo /scan --once
ros2 topic echo /imu/data --once
```

---

**İyi çalışmalar! 🎉**

