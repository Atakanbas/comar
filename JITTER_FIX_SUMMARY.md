# ✅ Robot Titreme/Jitter Düzeltmeleri

## 🔧 Yapılan Düzeltmeler

### 1. IMU Gyro Covariance Düzeltildi (cov_fixer.py)
**Sorun:** `0.005²` çok küçük → gürültüyü "gerçek hareket" sanıyor → titreme

**Çözüm:**
```python
gyro_cov[0] = 0.2²   # x (yüksek, gürültüyü bastır)
gyro_cov[4] = 0.2²   # y (yüksek, gürültüyü bastır)
gyro_cov[8] = 0.05²  # z (ORTA - aşırı küçük yapma, jitter yaratır)
```

**Önceki:** `0.005²` (çok küçük)  
**Yeni:** `0.05²` (10x artış, daha gerçekçi)

---

### 2. EKF Smoothing Parametreleri Eklendi (ekf.yaml)
**Sorun:** Jitter ve zıplama

**Çözüm:**
```yaml
frequency: 80.0  # 50→80 (IMU hızlıysa daha stabil)
sensor_timeout: 0.2  # 0.1→0.2 (gecikme toleransı)
predict_to_current_time: true  # TF gecikmesi kaynaklı takılmayı azaltır
smooth_lagged_data: true  # Gecikmiş verileri yumuşatır → "zıplama"yı keser
history_length: 0.5  # 0.5 saniye geçmiş veri kullan (smoothing için)
```

---

### 3. Process Noise Yumuşatıldı (ekf.yaml)
**Sorun:** `yaw: 0.3` çok yüksek, `vyaw: 0.01` çok düşük → dönüşte takılma + kayma

**Çözüm:**
```yaml
yaw: 0.15   # 0.3→0.15 (düşürüldü, dönüşte takılma azaltır)
vyaw: 0.04  # 0.01→0.04 (yükseltildi, IMU gürültüsüne tolerans)
```

---

### 4. Rejection Threshold'lar (Zaten 9999.0)
✅ `imu0_pose_rejection_threshold: 9999.0`  
✅ `imu0_twist_rejection_threshold: 9999.0`  
✅ `odom0_pose_rejection_threshold: 30.0`  
✅ `odom0_twist_rejection_threshold: 1.0`

---

## 🧪 Test Adımları

### 1. IMU Z Ekseni Kontrolü
```bash
# Robotu sağa-sola çevirirken
ros2 topic echo /imu/data_cov --once | egrep "angular_velocity"
```

**Beklenen:**
- `angular_velocity.z` değişmeli
- `angular_velocity.x` ve `y` küçük kalmalı (~0)

**Eğer z yerine x/y değişiyorsa:** URDF'de `imu_link` yönünü düzelt

---

### 2. /scan Hz Kontrolü
```bash
ros2 topic hz /scan
```

**Beklenen:** ≥ 10 Hz (8 Hz altı jitter yaratır)

---

### 3. Robot Hareket Testi
- RViz'de robotu hareket ettir
- Titreme/jitter azalmalı
- Dönüş daha smooth olmalı

---

## 📊 Beklenen İyileştirmeler

1. ✅ **Titreme azalır:** IMU gyro covariance gerçekçi değerler
2. ✅ **Zıplama kesilir:** Smoothing parametreleri aktif
3. ✅ **Dönüş smooth:** Process noise dengeli
4. ✅ **Gecikme toleransı:** `sensor_timeout` ve `history_length` artırıldı

---

## ⚠️ Eğer Hala Titreme Varsa

1. **IMU ekseni kontrolü:** `angular_velocity.z` değişiyor mu?
2. **/scan Hz:** ≥ 10 Hz mi?
3. **RF2O odom:** `/rf2o/odom` düzgün geliyor mu?
4. **EKF log'ları:** `ros2 topic echo /rosout | grep ekf`

---

## 🔄 Geri Alma (Eğer Gerekirse)

Eski değerlere dönmek için:
- `gyro_cov[8] = 0.005²` (çok küçük, jitter yaratabilir)
- `frequency: 50.0`
- `yaw: 0.3`, `vyaw: 0.01`
- Smoothing parametrelerini kaldır





