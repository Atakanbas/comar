# ✅ IMU FUSION HARİTA OLUŞTURMA DÜZELTMESİ

## 🔍 Tespit Edilen Sorun

**Problem:** Harita sadece RF2O'ya göre oluşuyor, IMU dahil değil.

**Kök Neden:**
1. **IMU yaw orientation covariance çok yüksek** (`0.1^2 = 0.01 rad^2`)
   - EKF IMU yaw'a çok az güveniyor
   - RF2O yaw kapalı olduğu için, EKF sadece IMU vyaw kullanıyor
   - Yaw orientation yeterince ağırlıklandırılmıyor

2. **IMU vyaw angular velocity covariance yüksek** (`0.05^2 = 0.0025 rad^2/s^2`)
   - IMU vyaw'a yeterince güven yok

3. **EKF process noise yaw/vyaw yüksek**
   - IMU ölçümlerine yeterince ağırlık verilmiyor

---

## ✅ Yapılan Düzeltmeler

### 1. IMU Yaw Orientation Covariance Düşürüldü
**Dosya:** `src/enelsis_bringup/scripts/cov_fixer.py`

```python
# ÖNCEKİ (YANLIŞ):
self.ori_cov[8] = 0.1**2   # yaw variance (0.01 rad^2 - çok yüksek, EKF az güveniyor)

# YENİ (DOĞRU):
self.ori_cov[8] = 0.05**2  # yaw variance (0.0025 rad^2 - daha düşük, EKF daha fazla güveniyor)
```

**Etki:** EKF IMU yaw orientation'a daha fazla güveniyor → harita oluşturmada IMU yaw etkili

### 2. IMU Vyaw Angular Velocity Covariance Düşürüldü
**Dosya:** `src/enelsis_bringup/scripts/cov_fixer.py`

```python
# ÖNCEKİ (YANLIŞ):
self.gyro_cov[8] = 0.05**2  # gyro z variance (0.0025 rad^2/s^2 - yüksek)

# YENİ (DOĞRU):
self.gyro_cov[8] = 0.03**2  # gyro z variance (0.0009 rad^2/s^2 - daha düşük, IMU'ya daha fazla güven)
```

**Etki:** EKF IMU vyaw'a daha fazla güveniyor → dönüş hareketleri daha doğru

### 3. EKF Process Noise Yaw/Vyaw Düşürüldü
**Dosya:** `src/enelsis_bringup/config/ekf.yaml`

```yaml
# ÖNCEKİ (YANLIŞ):
yaw process noise: 0.15   # Yüksek → IMU yaw'a az ağırlık
vyaw process noise: 0.04  # Yüksek → IMU vyaw'a az ağırlık

# YENİ (DOĞRU):
yaw process noise: 0.1    # Düşürüldü → IMU yaw'a daha fazla ağırlık
vyaw process noise: 0.03  # Düşürüldü → IMU vyaw'a daha fazla ağırlık
```

**Etki:** EKF IMU ölçümlerine daha fazla ağırlık veriyor → harita oluşturmada IMU etkili

---

## 📊 Veri Akışı (Düzeltme Sonrası)

```
RF2O (x, y, vx, vy) + IMU (yaw, vyaw) [DÜŞÜK COVARIANCE]
    ↓
EKF (robot_localization) [DÜŞÜK PROCESS NOISE]
    ↓
odom -> base_link TF transform [IMU FUSION ETKİLİ]
    ↓
SLAM Toolbox (TF'den odometry okur)
    ↓
map -> odom TF transform + /map topic [IMU FUSION'LI HARİTA]
```

---

## 🧪 Test

### 1. Sistemi Yeniden Başlat
```bash
bash baslat_sistem.sh
```

### 2. IMU Covariance Kontrolü
```bash
# IMU yaw orientation covariance (beklenen: ~0.0025)
ros2 topic echo /imu/data_cov --once | grep -A 10 "orientation_covariance:"

# IMU vyaw angular velocity covariance (beklenen: ~0.0009)
ros2 topic echo /imu/data_cov --once | grep -A 10 "angular_velocity_covariance:"
```

### 3. Robot Döndürme Testi
```bash
# Robotu YAVAŞÇA sağa-sola çevir
# EKF filtered odometry orientation değişmeli (IMU yaw etkili)
ros2 topic echo /odometry/filtered --once | grep -A 2 "orientation:"

# TF odom->base_link rotation değişmeli (IMU fusion etkili)
ros2 run tf2_ros tf2_echo odom base_link
```

### 4. Harita Oluşturma Testi
```bash
# Harita oluştururken robotu döndür
# Harita IMU fusion'lı olmalı (sadece RF2O değil)
# RViz'de harita ve robot pozisyonunu kontrol et
```

---

## ⚠️ ÖNEMLİ NOTLAR

### Covariance Mantığı
- **Düşük covariance** = Yüksek güven = EKF daha fazla ağırlık verir
- **Yüksek covariance** = Düşük güven = EKF az ağırlık verir

### Process Noise Mantığı
- **Düşük process noise** = Ölçüme daha fazla güven = EKF daha fazla ağırlık verir
- **Yüksek process noise** = Ölçüme az güven = EKF az ağırlık verir

### İnce Ayar
Eğer hala IMU yeterince etkili değilse:
1. IMU yaw covariance'ı daha da düşür (`0.03^2` veya `0.02^2`)
2. IMU vyaw covariance'ı daha da düşür (`0.02^2` veya `0.01^2`)
3. EKF process noise yaw/vyaw'ı daha da düşür (`0.08`, `0.02`)

**DİKKAT:** Çok düşük covariance/process noise → jitter/titreme yaratabilir!

---

## 📝 Sonuç

✅ IMU yaw orientation covariance düşürüldü (`0.1^2 → 0.05^2`)  
✅ IMU vyaw angular velocity covariance düşürüldü (`0.05^2 → 0.03^2`)  
✅ EKF process noise yaw/vyaw düşürüldü (`0.15→0.1`, `0.04→0.03`)  
✅ IMU harita oluşturmada etkili olacak

**Sistemi yeniden başlat ve test et!**





