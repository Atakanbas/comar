# 🔧 MAP DRIFT FIX - DETAYLI DÜZELTME DOKÜMANTASYONU

**Tarih:** 2025-12-26  
**Sorun:** Robot yerinde döndüğünde map sabit kalmıyor, her şey robotla birlikte dönüyor  
**Durum:** Düzeltmeler uygulandı, test edilmeyi bekliyor

---

## 📋 YAPILAN DÜZELTMELER

### 1. ✅ PX4 IMU Bridge - FRD → FLU Eksen Dönüşümü

**Dosya:** `src/enelsis_px4_bridge/enelsis_px4_bridge/px4_to_imu_bridge.py`

**Sorun:** PX4 sensör verileri FRD (Forward-Right-Down) formatında geliyor, ROS FLU (Forward-Left-Up) bekliyor. Eksen dönüşümü yoktu.

**Düzeltme:**
```python
# Angular Velocity (Gyro)
imu.angular_velocity.x = gx    # x aynı (forward)
imu.angular_velocity.y = -gy    # y ters (right → left)
imu.angular_velocity.z = -gz    # z ters (down → up)

# Linear Acceleration
imu.linear_acceleration.x = ax   # x aynı (forward)
imu.linear_acceleration.y = -ay  # y ters (right → left)
imu.linear_acceleration.z = -az  # z ters (down → up)
```

**Neden Kritik?**
- Eğer eksen dönüşümü yoksa, IMU gyro z işareti yanlış olur
- EKF yaw'ı yanlış hesaplar
- SLAM Toolbox scan'leri yanlış açıyla haritaya ekler
- **Sonuç:** Her şey robotla birlikte döner, map sabit kalmaz

---

### 2. ✅ SLAM Toolbox - Transform Timeout Parametreleri

**Dosya:** `src/enelsis_bringup/config/slam_toolbox.yaml`

**Sorun:** Transform timeout parametreleri yoktu, scan'ler map'e oturmuyordu.

**Düzeltme:**
```yaml
transform_timeout: 0.2      # TF transform timeout (saniye)
tf_buffer_duration: 30.0    # TF buffer süresi (saniye)
```

**Neden Önemli?**
- `transform_timeout`: Scan'i haritaya eklerken TF transform'unu ne kadar bekleyecek
- `tf_buffer_duration`: Geçmiş transform'ları ne kadar süre saklayacak
- Bu parametreler olmadan scan'ler map'e oturmaz

---

### 3. ✅ RViz Config - LaserScan Ayarları

**Dosya:** `src/enelsis_bringup/config/enelsis_mapping.rviz`

**Mevcut Durum (Zaten Doğru):**
- ✅ Map display var (Topic: `/map`)
- ✅ LaserScan display var (Topic: `/scan`)
- ✅ Decay Time: `0.1` (scan izi birikmez)
- ✅ Queue Size: `1` (temiz görüntü)
- ✅ Size (m): `0.02` (ince çizgiler)
- ✅ Use Timestamp: `false` (doğru)

**Not:** Bu ayarlar zaten doğruydu, kontrol edildi.

---

### 4. ✅ EKF Config - Zaten Doğru

**Dosya:** `src/enelsis_bringup/config/ekf.yaml`

**Mevcut Durum (Zaten Doğru):**
- ✅ `two_d_mode: true`
- ✅ `world_frame: odom`
- ✅ `imu0_config`: Sadece vyaw açık, orientation kapalı
- ✅ `imu0_relative: true`
- ✅ `odom0_config`: Sadece x, y, vx, vy açık, yaw/vyaw kapalı

**Not:** EKF config zaten doğruydu, değişiklik yapılmadı.

---

## 🧪 TEST VE DOĞRULAMA

### Test Script'i

```bash
bash test_map_drift_fix.sh
```

Bu script şunları kontrol eder:
- Transform'lar var mı? (map→odom, odom→base_link, base_link→laser_frame)
- TF'de çift publisher var mı?
- /scan timestamp doğru mu?
- use_sim_time tutarlı mı?
- Map frame_id doğru mu?

### Manuel Testler

#### 1. Yaw Drift Testi
```bash
# Robotu yerinde döndürürken:
ros2 run tf2_ros tf2_echo odom base_link
```

**Beklenen:**
- Yaw akıcı artmalı/azalmalı
- X, Y neredeyse sabit kalmalı (0.0 civarı)

**Eğer X, Y zıplıyorsa:**
- EKF/IMU yaw bozuk
- Timestamp sorunu olabilir

#### 2. IMU Gyro Eksen Testi
```bash
# Robotu saat yönünün tersine (CCW) döndürürken:
ros2 topic echo /imu/data_cov --once | grep angular_velocity -A3
```

**Beklenen:**
- CCW dönüşte `angular_velocity.z` **POZİTİF** olmalı

**Eğer NEGATİF ise:**
- PX4 IMU bridge eksen dönüşümü yanlış (düzeltildi ✅)

#### 3. Harita Sabitlik Testi

**RViz'de kontrol et:**
1. Map display açık mı? (Add → Map → Topic: `/map`)
2. Robot yerinde döndürülürken:
   - ✅ Map (occupancy) **SABİT** kalmalı
   - ✅ Robot model **DÖNMELİ**
   - ✅ LaserScan noktaları duvarlara **OTURMALI** (saçak/starburst minimal)

---

## 🔍 SORUN GİDERME

### Sorun 1: Hala "Her Şey Dönüyor"

**Olası Nedenler:**
1. PX4 IMU bridge yeniden build edilmedi
2. Eksen dönüşümü yanlış (test et: CCW dönüşte angular_velocity.z pozitif mi?)
3. Timestamp sorunu (/scan timestamp 0 mı?)

**Çözüm:**
```bash
# 1. Workspace'i rebuild et
cd ~/px4_lidar_slam_ws
colcon build --packages-select enelsis_px4_bridge --symlink-install
source install/setup.bash

# 2. Sistemi yeniden başlat
bash baslat_sistem.sh

# 3. IMU gyro eksen testi yap
ros2 topic echo /imu/data_cov --once | grep angular_velocity -A3
```

### Sorun 2: Scan Map'e Oturmuyor

**Olası Nedenler:**
1. Transform timeout çok kısa
2. TF zinciri kopuk
3. /scan timestamp yanlış

**Çözüm:**
```bash
# 1. Transform'ları kontrol et
bash test_transform_tree.sh

# 2. /scan timestamp kontrol et
ros2 topic echo -n 1 /scan | grep stamp

# 3. SLAM Toolbox log'larını kontrol et
ros2 topic echo /rosout | grep slam_toolbox
```

### Sorun 3: Map Oluşmuyor

**Olası Nedenler:**
1. SLAM Toolbox çalışmıyor
2. /scan topic gelmiyor
3. TF transform'u yok

**Çözüm:**
```bash
# 1. SLAM Toolbox çalışıyor mu?
ros2 node list | grep slam_toolbox

# 2. /scan topic geliyor mu?
ros2 topic hz /scan

# 3. map → odom transform var mı?
ros2 run tf2_ros tf2_echo map odom
```

---

## 📊 BEKLENEN DAVRANIŞ (DÜZELTME SONRASI)

### Doğru Çalışma:
1. ✅ **Map sabit kalır** (koyu gri alan, RViz'de Map display)
2. ✅ **Robot/odom hareket eder** (robot döndükçe)
3. ✅ **LaserScan map üstüne oturur** (saçaklanma yok, duvarlara kilitlenir)
4. ✅ **Loop closure yapınca harita düzeltilir** (drift azalır)

### Yanlış Çalışma (Hala Sorun Varsa):
1. ❌ LaserScan saçaklanıyor → Yaw drift (EKF/IMU sorunu)
2. ❌ Map oluşmuyor → SLAM Toolbox çalışmıyor
3. ❌ Robot model görünmüyor → TF zinciri kopuk
4. ❌ Harita çift oluşuyor → Loop closure yanlış çalışıyor

---

## 🚀 UYGULAMA ADIMLARI

### 1. Workspace'i Rebuild Et
```bash
cd ~/px4_lidar_slam_ws
colcon build --packages-select enelsis_px4_bridge enelsis_bringup --symlink-install
source install/setup.bash
```

### 2. Sistemi Başlat
```bash
bash baslat_sistem.sh
```

### 3. Test Script'ini Çalıştır
```bash
bash test_map_drift_fix.sh
```

### 4. Manuel Testler
```bash
# Yaw drift testi
ros2 run tf2_ros tf2_echo odom base_link

# IMU gyro eksen testi
ros2 topic echo /imu/data_cov --once | grep angular_velocity -A3
```

### 5. RViz'de Kontrol Et
- Map display açık mı?
- Robot döndürülürken map sabit mi?
- LaserScan map'e oturuyor mu?

---

## 📝 ÖZET: YAPILAN DEĞİŞİKLİKLER

1. ✅ **PX4 IMU Bridge**: FRD → FLU eksen dönüşümü eklendi (y=-y, z=-z)
2. ✅ **SLAM Toolbox**: `transform_timeout: 0.2` ve `tf_buffer_duration: 30.0` eklendi
3. ✅ **RViz Config**: Zaten doğru (kontrol edildi)
4. ✅ **EKF Config**: Zaten doğru (kontrol edildi)
5. ✅ **Test Script**: `test_map_drift_fix.sh` oluşturuldu

---

## 🎯 EN OLASI KÖK NEDENLER (DÜZELTİLDİ)

1. ✅ **PX4 gyro eksenleri FRD→FLU çevrilmemiş** → **DÜZELTİLDİ**
2. ⚠️ **/scan timestamp 0/yanlış** → Kontrol edilmeli (YDLIDAR driver'da doğru görünüyor)
3. ⚠️ **TF zamanı tutmuyor** → `transform_timeout` eklendi

---

**Son Güncelleme:** 2025-12-26  
**Durum:** Düzeltmeler uygulandı, test edilmeyi bekliyor ✅
