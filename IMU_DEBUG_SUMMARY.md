# 🔧 IMU DEBUG - Yapılan Düzeltmeler

## 📊 Tespit Edilen Sorunlar

### 1. ✅ REJECTION THRESHOLD ÇOK DÜŞÜK
**Sorun:** `imu0_twist_rejection_threshold: 1.0` ve `imu0_pose_rejection_threshold: 0.5` çok düşük
- IMU ölçümleri EKF tarafından "outlier" olarak reddediliyordu
- Robot dönmüyordu çünkü IMU verileri hiç kullanılmıyordu

**Çözüm:**
```yaml
imu0_pose_rejection_threshold: 9999.0    # Test için çok yüksek (IMU'yu reddetme)
imu0_twist_rejection_threshold: 9999.0   # Test için çok yüksek (IMU'yu reddetme)
```

### 2. ✅ ANGULAR_VELOCITY_COVARIANCE X/Y SORUNU
**Sorun:** `angular_velocity_covariance` x/y için `0.0` değeri
- EKF bunları yok sayabilir veya hata verebilir

**Çözüm:**
```python
self.gyro_cov[0] = 999.0  # xx (x ekseni, kullanılmıyor ama -1 olmamalı)
self.gyro_cov[4] = 999.0  # yy (y ekseni, kullanılmıyor ama -1 olmamalı)
self.gyro_cov[8] = 0.005**2  # zz (z ekseni, vyaw için ÇOK güvenilir)
```

### 3. ⚠️ IMU EKSENİ KONTROLÜ GEREKLİ
**Durum:** URDF'de `imu_link` dönüşü yok (`rpy="0 0 0"`)
- Eğer IMU fiziksel olarak farklı yönde takılıysa eksen yanlış olabilir
- Robotu döndürürken `angular_velocity.z` değişmiyorsa eksen yanlış

**Test:**
```bash
bash test_imu_axis.sh
```

**Beklenen:**
- Robotu sağa çevirirken: `angular_velocity.z > 0.1 rad/s`
- Robotu sola çevirirken: `angular_velocity.z < -0.1 rad/s`
- `angular_velocity.x` ve `y` küçük kalmalı

**Eğer eksen yanlışsa:**
- Robotu sağa çevirirken `angular_velocity.y` değişiyorsa → 90° Z ekseni etrafında döndür
- Robotu sağa çevirirken `angular_velocity.x` değişiyorsa → 90° farklı eksen etrafında döndür

**URDF Düzeltmesi (örnek - 90° Z ekseni):**
```xml
<joint name="base_link_to_imu" type="fixed">
  <parent link="base_link"/>
  <child link="imu_link"/>
  <origin xyz="0.0 0.0 0.10" rpy="0 0 1.57079632679"/>  <!-- 90° Z ekseni -->
</joint>
```

---

## 🧪 TEST ADIMLARI

### 1. Sistemi Yeniden Başlat
```bash
bash run_slam_system.sh
```

### 2. IMU Ekseni Testi
```bash
bash test_imu_axis.sh
```

### 3. EKF Yaw Testi
```bash
# Robotu sağa-sola çevirirken:
ros2 topic echo /odometry/filtered --once | grep -A 4 "orientation"
# orientation değişmeli ✓
```

### 4. TF Rotation Testi
```bash
ros2 run tf2_ros tf2_echo odom base_link
# Rotation (yaw) değişmeli ✓
```

---

## 📝 SONRAKI ADIMLAR

1. **Rejection threshold'ları test et:**
   - Eğer robot dönüyorsa → threshold'ları kademeli olarak düşür (örn. 10.0, 5.0, 2.0)
   - Eğer hala dönmüyorsa → IMU ekseni kontrolü yap

2. **IMU ekseni düzelt:**
   - `test_imu_axis.sh` çıktısına göre URDF'i güncelle
   - Veya geçici olarak static_transform_publisher kullan

3. **Covariance fine-tuning:**
   - Eğer robot dönüyorsa ama drift varsa → covariance'ları ayarla
   - `gyro_cov[8]` değerini düşür (daha güvenilir) veya yükselt (daha az güvenilir)

---

## ✅ YAPILAN DEĞİŞİKLİKLER

- ✅ `ekf.yaml`: Rejection threshold'ları 9999.0'a yükseltildi
- ✅ `cov_fixer.py`: Angular velocity covariance x/y için 999.0 eklendi
- ✅ `test_imu_axis.sh`: IMU ekseni test scripti eklendi

**Build:**
```bash
colcon build --packages-select enelsis_bringup
```

