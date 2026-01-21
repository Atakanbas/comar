# 🚨 ACİL DÜZELTME - IMU Bridge + RF2O Drift Sorunu

**Sorun:** IMU bridge çalışmıyor → RF2O yalnız translation yapıyor → Harita drift yapıyor

---

## 🔍 Sorun Analizi

1. **IMU Bridge çalışmıyor** → PX4 topic'leri gelmiyor
2. **RF2O yalnız translation** → Rotation yok → Drift
3. **EKF IMU olmadan yaw üretemiyor** → Harita dönüyor

---

## ⚡ HIZLI ÇÖZÜM

### Adım 1: PX4 Bağlantısını Kontrol Et

```bash
# MicroXRCEAgent çalışıyor mu?
ps aux | grep MicroXRCEAgent | grep px4_telem2

# PX4 topic'leri var mı?
ros2 topic list | grep "/fmu/out"
```

**Eğer topic'ler yoksa:**
```bash
# PX4 bağlantısını düzelt
bash fix_px4_connection.sh

# VEYA manuel:
# 1. Eski process'leri temizle
pkill -f MicroXRCEAgent
pkill -f "ros2 launch"

# 2. MicroXRCEAgent'ı başlat
sudo nice -n -10 env LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > logs/microxrce_agent.log 2>&1 &

# 3. 10 saniye bekle
sleep 10

# 4. Topic'leri kontrol et
ros2 topic hz /fmu/out/vehicle_attitude
ros2 topic hz /fmu/out/sensor_combined
```

### Adım 2: PX4 Parametrelerini Kontrol Et (QGroundControl)

**Kritik Parametreler:**
- `UXRCE_DDS_CFG = 102` (TELEM2)
- `SER_TEL2_BAUD = 921600`
- `MAV_1_CONFIG = 0` (Disable - **ÇOK ÖNEMLİ!**)
- `UXRCE_DDS_DOM_ID = 0`

**Parametreleri ayarladıktan sonra Pixhawk'ı REBOOT et!**

### Adım 3: IMU Bridge Node'unu Kontrol Et

```bash
# Node çalışıyor mu?
ros2 node list | grep px4_to_imu

# Node bilgisi
ros2 node info /px4_to_imu_bridge

# IMU topic'i var mı?
ros2 topic hz /imu/data_cov
```

**Eğer node çalışmıyorsa:**
```bash
# Launch dosyasını kontrol et
ros2 launch enelsis_bringup full_mapping_with_obstacle.launch.py
```

### Adım 4: RF2O ve EKF Parametrelerini Kontrol Et

**EKF Config (`ekf.yaml`):**
- `imu0_config[5]` (yaw) = `true` olmalı
- `imu0_config[11]` (vyaw) = `true` olmalı
- `imu0_pose_rejection_threshold: 9999.0` (geçici olarak kapat)
- `imu0_twist_rejection_threshold: 9999.0` (geçici olarak kapat)

**RF2O Config (`rf2o.yaml`):**
- `freq: 40.0` (yeterince yüksek)
- `publish_tf: false` (EKF TF yayınlamalı)

---

## 🔧 Geçici Çözüm (IMU Olmadan)

**Eğer PX4 bağlantısı hemen düzelmezse:**

RF2O'yu geçici olarak durdur ve sadece LiDAR ile haritalama yap:

```bash
# RF2O'yu durdur
ros2 node kill /rf2o_laser_odometry

# VEYA launch dosyasında RF2O'yu comment out et
```

**NOT:** Bu geçici bir çözüm, IMU olmadan drift kaçınılmaz.

---

## ✅ Doğrulama

Sistem düzgün çalışıyorsa:

```bash
# 1. PX4 topic'leri geliyor mu?
ros2 topic hz /fmu/out/vehicle_attitude
ros2 topic hz /fmu/out/sensor_combined

# 2. IMU topic'i geliyor mu?
ros2 topic hz /imu/data_cov

# 3. EKF filtered odometry var mı?
ros2 topic hz /odometry/filtered

# 4. Harita düzgün mü?
ros2 topic echo /map --once | head -5
```

---

## 🎯 Öncelik Sırası

1. **PX4 bağlantısını düzelt** (en kritik)
2. **IMU bridge'in çalıştığından emin ol**
3. **EKF parametrelerini kontrol et**
4. **Sistemi yeniden başlat**

---

## 📝 Hızlı Komutlar

```bash
# Tüm sistemi durdur
pkill -f MicroXRCEAgent
pkill -f "ros2 launch"

# PX4 bağlantısını düzelt
bash fix_px4_connection.sh

# Sistemi başlat
bash baslat_sistem.sh

# Durumu kontrol et
bash check_px4_bridge.sh
```



