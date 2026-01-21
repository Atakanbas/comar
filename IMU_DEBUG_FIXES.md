# ✅ IMU DEBUG DÜZELTMELERİ

## 🔧 YAPILAN DÜZELTMELER

### 1. EKF Rejection Threshold'ları Yükseltildi
**Sorun:** `imu0_pose_rejection_threshold: 0.5` ve `imu0_twist_rejection_threshold: 1.0` çok agresif → EKF IMU ölçümlerini reddediyordu.

**Çözüm:**
```yaml
imu0_pose_rejection_threshold: 9999.0  # Test için yüksek (IMU ölçümlerini reddetme)
imu0_twist_rejection_threshold: 9999.0  # Test için yüksek (IMU ölçümlerini reddetme)
```

**Dosya:** `src/enelsis_bringup/config/ekf.yaml`

---

### 2. Covariance Fixer -1 Kontrolü Eklendi
**Sorun:** Eğer IMU mesajında `angular_velocity_covariance[0] = -1` veya `orientation_covariance[0] = -1` varsa, EKF IMU'yu yok sayar.

**Çözüm:**
- Cov_fixer artık -1 değerlerini kontrol ediyor
- -1 görürse override ediyor
- Tüm covariance'lar dolu olarak garanti ediliyor

**Dosya:** `src/enelsis_bringup/scripts/cov_fixer.py`

**Değişiklikler:**
```python
# Orientation covariance: -1 kontrolü
if msg.orientation_covariance[0] == -1.0:
    msg.orientation_covariance = list(self.ori_cov)

# Angular velocity covariance: -1 kontrolü
if msg.angular_velocity_covariance[0] == -1.0:
    msg.angular_velocity_covariance = list(self.gyro_cov)
```

---

### 3. Covariance Değerleri İyileştirildi
**Gyro Covariance:**
- `gyro_cov[0] = 0.1²` (x - yüksek, kullanılmıyor)
- `gyro_cov[4] = 0.1²` (y - yüksek, kullanılmıyor)
- `gyro_cov[8] = 0.005²` (z - ÇOK düşük, vyaw için yüksek güven)

**Orientation Covariance:**
- `ori_cov[0] = 99999.0` (roll - 2D'de kullanılmaz)
- `ori_cov[4] = 99999.0` (pitch - 2D'de kullanılmaz)
- `ori_cov[8] = 0.1²` (yaw - orta güven)

---

## 🧪 TEST ADIMLARI

### Adım 1: IMU Ekseni Testi
```bash
# Sistemi başlat
bash run_slam_system.sh

# Yeni terminalde
bash test_imu_axis.sh
```

**Beklenen:**
- Robotu sağa çevirince `angular_velocity.z` artmalı/azalmalı
- `angular_velocity.x` ve `y` küçük kalmalı (~0)

**Eğer `angular_velocity.z ~0` ama `x/y` değişiyorsa:**
- IMU ekseni yanlış → URDF'de `imu_link` döndürülmeli

---

### Adım 2: Covariance Kontrolü
```bash
ros2 topic echo /imu/data_cov --once | egrep "angular_velocity_covariance|orientation_covariance"
```

**Beklenen:**
- `angular_velocity_covariance` içinde **-1 olmamalı**
- `orientation_covariance` içinde **-1 olmamalı** (yaw kullanıyorsak)

---

### Adım 3: EKF Yaw Testi
```bash
# Robotu sağa-sola çevirirken
ros2 topic echo /odometry/filtered --once | grep -A 4 "orientation"
```

**Beklenen:**
- `orientation` değişmeli (yaw değişiyor)

---

### Adım 4: TF Rotation Testi
```bash
ros2 run tf2_ros tf2_echo odom base_link
```

**Beklenen:**
- Rotation (yaw) değişmeli

---

## 🔍 SORUN GİDERME

### Sorun 1: IMU Ekseni Yanlış
**Belirti:** `angular_velocity.z ~0`, ama `x/y` değişiyor

**Çözüm:** URDF'de `imu_link` döndür:
```xml
<!-- Örnek: Z etrafında 90° döndürme -->
<joint name="base_link_to_imu" type="fixed">
  <parent link="base_link"/>
  <child link="imu_link"/>
  <origin xyz="0.0 0.0 0.10" rpy="0 0 1.57079632679"/>
</joint>
```

**Test için (kalıcı değil):**
```bash
ros2 run tf2_ros static_transform_publisher 0 0 0.10 0 0 1.57079632679 base_link imu_link
```

---

### Sorun 2: EKF IMU'yu Reddediyor
**Belirti:** IMU verisi geliyor ama EKF yaw üretmiyor

**Çözüm:**
- Rejection threshold'ları kontrol et (9999.0 olmalı)
- EKF log'larını kontrol et: `ros2 topic echo /rosout | grep ekf`

---

### Sorun 3: Covariance -1
**Belirti:** `angular_velocity_covariance[0] = -1`

**Çözüm:**
- Cov_fixer çalışıyor mu kontrol et: `ros2 node list | grep cov_fixer`
- Cov_fixer log'larını kontrol et: `ros2 topic echo /rosout | grep cov_fixer`

---

## 📝 NOTLAR

- **Rejection threshold'ları:** Test için 9999.0, sonra optimize edilebilir (ör. 5.0)
- **IMU ekseni:** Pixhawk'ta IMU fiziksel yönü farklı olabilir → URDF'de düzelt
- **NED/ENU:** Eğer yaw ters geliyorsa (sağa çevirince sola gidiyorsa), bridge'de conversion gerekli

---

## ✅ BAŞARI KRİTERLERİ

1. ✅ IMU `angular_velocity.z` değişiyor
2. ✅ IMU `angular_velocity_covariance` içinde -1 yok
3. ✅ EKF `/odometry/filtered` orientation değişiyor
4. ✅ TF `odom -> base_link` rotation değişiyor
5. ✅ RViz'de robot dönüyor





