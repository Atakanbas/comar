# ✅ JITTER/TITREME DÜZELTMELERİ UYGULANDI

## 📋 Yapılan Tüm Değişiklikler

### ✅ 1. IMU Gyro Covariance (cov_fixer.py)
**Dosya:** `src/enelsis_bringup/scripts/cov_fixer.py`

```python
gyro_cov[0] = 0.2²   # x (yüksek, gürültüyü bastır)
gyro_cov[4] = 0.2²   # y (yüksek, gürültüyü bastır)
gyro_cov[8] = 0.05²  # z (ORTA - aşırı küçük yapma, jitter yaratır)
```

**Önceki:** `0.005²` (çok küçük → gürültüyü "gerçek hareket" sanıyor)  
**Yeni:** `0.05²` (10x artış, daha gerçekçi)

---

### ✅ 2. EKF Smoothing Parametreleri (ekf.yaml)
**Dosya:** `src/enelsis_bringup/config/ekf.yaml`

```yaml
frequency: 80.0  # 50→80 (IMU hızlıysa daha stabil)
sensor_timeout: 0.2  # 0.1→0.2 (gecikme toleransı)
predict_to_current_time: true  # TF gecikmesi kaynaklı takılmayı azaltır
smooth_lagged_data: true  # Gecikmiş verileri yumuşatır → "zıplama"yı keser
history_length: 0.5  # 0.5 saniye geçmiş veri kullan (smoothing için)
```

---

### ✅ 3. Process Noise Yumuşatıldı (ekf.yaml)
**Dosya:** `src/enelsis_bringup/config/ekf.yaml`

```yaml
yaw: 0.15   # 0.3→0.15 (düşürüldü, dönüşte takılma azaltır)
vyaw: 0.04  # 0.01→0.04 (yükseltildi, IMU gürültüsüne tolerans)
```

---

### ✅ 4. Rejection Threshold'lar (Zaten 9999.0)
**Dosya:** `src/enelsis_bringup/config/ekf.yaml`

```yaml
imu0_pose_rejection_threshold: 9999.0
imu0_twist_rejection_threshold: 9999.0
odom0_pose_rejection_threshold: 30.0
odom0_twist_rejection_threshold: 1.0
```

---

## 🧪 Test Komutları

### Test Script'i Çalıştır
```bash
bash test_jitter_fix.sh
```

### Manuel Test

#### 1. IMU Z Ekseni Kontrolü
```bash
# Robotu sağa-sola çevirirken
ros2 topic echo /imu/data_cov --once | egrep "frame_id|angular_velocity|angular_velocity_covariance"
```

**Beklenen:**
- `angular_velocity.z` değişmeli
- `angular_velocity.x` ve `y` küçük kalmalı (~0)
- `angular_velocity_covariance[8]` ≈ 0.0025 (0.05²)

**Eğer z yerine x/y değişiyorsa:** URDF'de `imu_link` yönünü düzelt

#### 2. /scan Hz Kontrolü
```bash
ros2 topic hz /scan
```

**Beklenen:** ≥ 10 Hz (8 Hz altı jitter yaratır)

---

## 📊 Beklenen İyileştirmeler

1. ✅ **Titreme azalır:** IMU gyro covariance gerçekçi değerler (0.05²)
2. ✅ **Zıplama kesilir:** Smoothing parametreleri aktif (`smooth_lagged_data`, `history_length`)
3. ✅ **Dönüş smooth:** Process noise dengeli (`yaw: 0.15`, `vyaw: 0.04`)
4. ✅ **Gecikme toleransı:** `sensor_timeout: 0.2` ve `history_length: 0.5`
5. ✅ **Yüksek frekans:** `frequency: 80.0` (daha stabil)

---

## ⚠️ Eğer Hala Titreme Varsa

1. **IMU ekseni kontrolü:** `angular_velocity.z` değişiyor mu?
   - Değişmiyorsa: URDF'de `imu_link` yönünü düzelt
2. **/scan Hz:** ≥ 10 Hz mi?
   - Değilse: LiDAR driver ayarlarını kontrol et
3. **RF2O odom:** `/rf2o/odom` düzgün geliyor mu?
   - `ros2 topic echo /rf2o/odom --once`
4. **EKF log'ları:** Rejection oluyor mu?
   - `ros2 topic echo /rosout | grep ekf`

---

## 🔄 Geri Alma (Eğer Gerekirse)

Eski değerlere dönmek için:

**cov_fixer.py:**
```python
gyro_cov[8] = 0.005²  # Çok küçük, jitter yaratabilir
```

**ekf.yaml:**
```yaml
frequency: 50.0
sensor_timeout: 0.1
# Smoothing parametrelerini kaldır
yaw: 0.3
vyaw: 0.01
```

---

## ✅ Sonuç

Tüm düzeltmeler uygulandı. Sistemi başlatıp test et:

```bash
bash baslat_sistem.sh
```

RViz'de robot daha smooth hareket etmeli. Hala sorun varsa, test çıktılarını paylaş.





