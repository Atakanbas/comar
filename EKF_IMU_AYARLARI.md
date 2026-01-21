# 🔧 EKF IMU Ayarları - Drift Azaltma

**Tarih:** 2025-12-17  
**Sorun:** IMU'dan kaynaklı kaymalar çok arttı

---

## ✅ YAPILAN DEĞİŞİKLİKLER

### 1. RF2O Odometry (odom0)
**SADECE x, y position kullanılıyor:**
- ✅ x, y position: **AÇIK** (ileri-geri, sağ-sol hareketler)
- ❌ yaw orientation: **KAPALI** (IMU'dan gelecek)
- ❌ linear velocity: **KAPALI** (RF2O'da güvenilir değil)
- ❌ angular velocity: **KAPALI**
- ❌ linear acceleration: **KAPALI**

**Neden:** RF2O laser odometry, pozisyon tahmini için çok iyi, ama yaw için IMU daha güvenilir.

### 2. PX4 IMU (imu0)
**SADECE yaw orientation ve yaw angular velocity kullanılıyor:**
- ❌ x, y, z position: **KAPALI** (RF2O'dan gelecek)
- ✅ yaw orientation: **AÇIK** (sadece dönme)
- ❌ roll, pitch orientation: **KAPALI** (2D modda gerekli değil)
- ❌ linear velocity: **KAPALI**
- ✅ yaw angular velocity: **AÇIK** (gyro'dan)
- ❌ roll, pitch angular velocity: **KAPALI**
- ❌ linear acceleration: **KAPALI** (drift kaynağı!)

**Neden:** 
- IMU'daki linear acceleration drift'e neden oluyor
- Roll, pitch 2D modda gerekli değil
- Sadece yaw (dönme) IMU'dan alınıyor

---

## 📋 EKF CONFIG (ekf.yaml)

```yaml
# RF2O Laser Odometry (odom0)
odom0: /rf2o/odom
odom0_config: [true,  true,  false,  # x, y position (z false - 2D)
               false, false, false,  # yaw orientation KAPALI (IMU'dan gelecek)
               false, false, false,  # linear velocity
               false, false, false,  # angular velocity
               false, false, false]  # linear acceleration

# PX4 IMU (imu0)
imu0: /imu/data
imu0_config: [false, false, false,  # x, y, z position (RF2O'dan gelecek)
              false, false, true,   # SADECE yaw orientation
              false, false, false,  # linear velocity
              false, false, true,  # SADECE yaw angular velocity
              false, false, false]  # linear acceleration KAPALI
```

---

## 🎯 BEKLENEN İYİLEŞME

### Önceki Durum:
- ❌ IMU'dan roll, pitch, yaw orientation alınıyordu
- ❌ IMU'dan linear acceleration alınıyordu (drift kaynağı!)
- ❌ RF2O'dan yaw orientation alınıyordu (IMU'dan daha az güvenilir)

### Yeni Durum:
- ✅ RF2O: Sadece x, y position (ileri-geri, sağ-sol)
- ✅ IMU: Sadece yaw orientation ve yaw angular velocity (dönme)
- ✅ Drift kaynakları kaldırıldı (linear acceleration, roll, pitch)

### Beklenen Sonuç:
- ✅ **Position drift:** %50-70 azalma (linear acceleration kaldırıldı)
- ✅ **Orientation drift:** %30-50 azalma (sadece yaw kullanılıyor)
- ✅ **Genel stabilite:** Belirgin iyileşme

---

## 🚀 TEST ETME

### 1. Sistemi Başlat
```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

### 2. Drift Kontrolü
- Robot'u küçük bir daire içinde hareket ettirin
- Başlangıç noktasına dönüp dönmediğini kontrol edin
- RViz2'de odometry path'i takip edin

### 3. Odometry Topic'i İzle
```bash
ros2 topic echo /odometry/filtered --once
```

### 4. TF Tree Kontrolü
```bash
ros2 run tf2_tools view_frames
```

---

## ⚠️ EĞER HALA DRIFT VARSA

### 1. IMU Kalibrasyonu Yapın
QGroundControl'de:
- **Sensors** → **Calibrate** → **Gyroscope** (yaw için kritik!)

### 2. RF2O Frequency Artırın
`rf2o.yaml` dosyasında:
```yaml
freq: 40.0  # 30.0 → 40.0 (daha agresif)
```

### 3. EKF Frequency Artırın
`ekf.yaml` dosyasında:
```yaml
frequency: 60.0  # 50.0 → 60.0 (daha sık güncelleme)
```

---

**Son Güncelleme:** 2025-12-17  
**Durum:** ✅ Optimize edildi, test edilmeyi bekliyor

