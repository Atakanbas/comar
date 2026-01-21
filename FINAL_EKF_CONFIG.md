# ✅ FINAL EKF CONFIG - RF2O + IMU Fusion

## 📋 SORUN TESPİTİ VE ÇÖZÜM

### Tespit Edilen Sorun
- **IMU yaw (orientation) kapalıydı** → Sadece vyaw (angular velocity) açıktı
- **Çözüm:** IMU yaw açıldı, hem yaw hem vyaw kullanılıyor

### Mevcut Durum
- ✅ RF2O: x, y, vx, vy açık (translation güçlü)
- ✅ RF2O: yaw, vyaw kapalı (rotation zayıf)
- ✅ IMU: yaw açık (Pixhawk EKF2 attitude)
- ✅ IMU: vyaw açık (gyro z)
- ✅ EKF `/imu/data_cov` subscribe ediyor
- ✅ TF `odom -> base_link` yayınlanıyor (rotation var)

---

## 🔧 YAPILAN DÜZELTMELER

### 1. EKF Config (`ekf.yaml`)
```yaml
imu0_config: [
  false, false, false,   # x, y, z - KAPALI
  false, false, true,    # roll, pitch, yaw - yaw AÇIK ✓
  false, false, false,   # vx, vy, vz - KAPALI
  false, false, true,    # vroll, vpitch, vyaw - vyaw AÇIK ✓
  false, false, false   # ax, ay, az - KAPALI
]
```

### 2. Covariance Fixer (`cov_fixer.py`)
```python
# Orientation covariance - yaw için düşük ama roll/pitch için yüksek
self.ori_cov[8] = 0.1**2   # yaw (düşük güven, vyaw öncelikli ama yaw da kullanılacak)
```

---

## ⚠️ POTANSİYEL SORUN: NED/ENU CONVENTION

Pixhawk NED frame kullanır, ROS ENU bekler. Eğer yaw ters/yanlış geliyorsa:

### Test
```bash
# Robotu sağa çevir, yaw artmalı
# Robotu sola çevir, yaw azalmalı
# Eğer ters ise: NED/ENU conversion gerekli
```

### Çözüm (Gerekirse)
Bridge'de quaternion conversion eklenebilir:
```python
# NED -> ENU: 180° rotation about X-axis
# Quaternion: [0, 1, 0, 0] (w, x, y, z)
```

---

## 🧪 TEST KOMUTLARI

### 1. IMU Angular Velocity Test
```bash
# Robotu sağa-sola çevirirken:
ros2 topic echo /imu/data --once | grep angular_velocity
# angular_velocity.z değişmeli
```

### 2. IMU Orientation Test
```bash
# Robotu sağa-sola çevirirken:
ros2 topic echo /imu/data --once | grep orientation
# orientation quaternion değişmeli
```

### 3. EKF Yaw Test
```bash
# Robotu sağa-sola çevirirken:
ros2 topic echo /odometry/filtered --once | grep orientation
# orientation değişmeli
```

### 4. TF Rotation Test
```bash
# Robotu sağa-sola çevirirken:
ros2 run tf2_ros tf2_echo odom base_link
# Rotation (yaw) değişmeli
```

---

## 📊 BEKLENEN SONUÇLAR

### Başarılı Test
- ✅ IMU `angular_velocity.z` değişiyor
- ✅ IMU `orientation` değişiyor
- ✅ EKF `/odometry/filtered` orientation değişiyor
- ✅ TF `odom -> base_link` rotation değişiyor
- ✅ RViz'de robot dönüyor

### Hata Durumları
- ❌ `angular_velocity.z ≈ 0`: IMU çalışmıyor
- ❌ `orientation` sabit: IMU orientation yok/yanlış
- ❌ EKF orientation sabit: EKF IMU'yu fuse etmiyor
- ❌ TF rotation sabit: EKF TF yayınlamıyor
- ❌ Yaw ters: NED/ENU conversion gerekli

---

## 🚀 SONRAKI ADIMLAR

1. **Sistemi başlat:**
   ```bash
   bash run_slam_system.sh
   ```

2. **Test et:**
   - Robotu sağa-sola çevir
   - Yukarıdaki test komutlarını çalıştır
   - Sonuçları kontrol et

3. **Eğer yaw ters geliyorsa:**
   - Bridge'de NED/ENU conversion ekle
   - Veya IMU frame'ini statik TF ile düzelt

4. **Eğer yaw gelmiyorsa:**
   - IMU bridge çalışıyor mu kontrol et
   - Pixhawk'tan `vehicle_attitude` geliyor mu kontrol et
   - EKF log'larını kontrol et

---

## 📝 NOTLAR

- **IMU yaw drift riski:** Pixhawk EKF2 attitude güvenilir olabilir ama uzun vadede drift olabilir
- **Vyaw öncelikli:** Angular velocity daha güvenilir, yaw destekleyici
- **Covariance ayarı:** Yaw covariance düşük (0.1²), vyaw çok düşük (0.005²)






