# 🔧 EKF OPTİMİZASYON RAPORU - RF2O + IMU Fusion

**Tarih:** 2025-12-25  
**Sorun:** EKF kararsız davranıyor, jitter ve drift var  
**Çözüm:** RF2O ve IMU fusion'ı optimize etme

---

## 📊 ARAŞTIRMA SONUÇLARI

### Best Practices (Web Araştırması)

1. **IMU Relative Mode:**
   - `imu0_relative: true` → IMU drift'ini azaltır
   - IMU'nun kendi referans frame'ini kullanır

2. **IMU Orientation vs Angular Velocity:**
   - **Orientation (quaternion):** Drift riski var, özellikle PX4 EKF2 output
   - **Angular Velocity (gyro):** Drift yok, daha güvenilir
   - **Öneri:** Sadece angular velocity kullan, orientation kullanma

3. **Process Noise Covariance:**
   - Düşük değerler = daha stabil, daha az jitter
   - Yüksek değerler = daha responsive, ama daha gürültülü

4. **Frequency:**
   - 50 Hz optimal (80 Hz çok yüksek, jitter yaratabilir)

5. **Sensor Timeout:**
   - 0.1 saniye optimal (0.2 çok uzun, kararsızlığa neden olabilir)

---

## 🔍 PX4 VERİ ANALİZİ

### PX4'ten Gelen Veriler

1. **`/fmu/out/sensor_combined`:**
   - `gyro_rad[0..2]`: Angular velocity (rad/s) - **GÜVENİLİR, DRIFT YOK**
   - `accelerometer_m_s2[0..2]`: Linear acceleration - **DRIFT VAR, KULLANMA**

2. **`/fmu/out/vehicle_attitude`:**
   - `q[0..3]`: Quaternion (orientation) - **PX4 EKF2 OUTPUT, DRIFT RİSKİ VAR**

### Önerilen Kullanım

- ✅ **Kullan:** `gyro_rad[2]` (vyaw - angular velocity z-axis)
- ❌ **Kullanma:** `q[0..3]` (orientation - drift riski)
- ❌ **Kullanma:** `accelerometer_m_s2` (linear acceleration - drift kaynağı)

---

## ✅ YAPILAN OPTİMİZASYONLAR

### 1. EKF Config (`ekf.yaml`)

#### Frequency ve Timeout
- **frequency:** 80.0 → **50.0** Hz (daha stabil, daha az jitter)
- **sensor_timeout:** 0.2 → **0.1** saniye (daha hızlı timeout, kararsızlığı önler)
- **history_length:** 0.6 → **0.5** (daha az gecikme, daha responsive)

#### IMU Configuration
- **imu0_relative:** false → **true** (KRİTİK: IMU drift'ini azaltır)
- **imu0_queue_size:** 100 → **50** (daha az buffer, daha güncel veri)
- **imu0_config:** 
  - **ÖNCEKİ:** `[false, false, false, false, false, true, false, false, false, false, false, true, false, false, false]`
    - Orientation (yaw) AÇIK
    - Angular velocity (vyaw) AÇIK
  - **YENİ:** `[false, false, false, false, false, false, false, false, false, false, false, true, false, false, false]`
    - **Orientation (yaw) KAPALI** (drift önleme)
    - **Angular velocity (vyaw) AÇIK** (drift yok)

#### Process Noise Covariance
- **x, y:** 0.03 → **0.05** (daha stabil)
- **yaw:** 0.1 → **0.05** (daha stabil, IMU gyro güvenilir)
- **vx, vy:** 0.05 → **0.08** (RF2O velocity biraz gürültülü)
- **vyaw:** 0.03 → **0.02** (IMU gyro çok güvenilir, daha stabil)

#### Sensor Rejection Thresholds
- **odom0_pose_rejection_threshold:** 30.0 → **20.0** m (daha sıkı)
- **odom0_twist_rejection_threshold:** 1.0 → **0.8** (daha sıkı)
- **imu0_twist_rejection_threshold:** 9999.0 → **5.0** rad/s (gyro için makul limit)

### 2. Covariance Fixer (`cov_fixer.py`)

#### IMU Gyro Covariance
- **gyro z (vyaw):** 0.03² → **0.01²** (IMU gyro çok güvenilir, daha stabil)

#### IMU Orientation Covariance
- **yaw:** 0.05² → **99999.0** (orientation KAPALI, drift önleme)

---

## 🎯 BEKLENEN İYİLEŞMELER

### Önceki Durum:
- ❌ IMU orientation (yaw) kullanılıyordu → drift riski
- ❌ `imu0_relative: false` → IMU drift'i artıyordu
- ❌ Frequency 80 Hz → jitter yaratıyordu
- ❌ Process noise yüksekti → kararsızlık

### Yeni Durum:
- ✅ Sadece IMU angular velocity (vyaw) kullanılıyor → drift yok
- ✅ `imu0_relative: true` → IMU drift'i azaltıldı
- ✅ Frequency 50 Hz → daha stabil
- ✅ Process noise optimize edildi → daha stabil, daha az jitter
- ✅ Covariance değerleri optimize edildi → daha güvenilir

---

## 📋 YENİ FUSION STRATEJİSİ

### RF2O (odom0):
- ✅ **x, y position** → GÜÇLÜ (kullan)
- ✅ **vx, vy velocity** → GÜÇLÜ (kullan)
- ❌ **yaw orientation** → ZAYIF (KAPALI)
- ❌ **vyaw angular velocity** → ZAYIF (KAPALI)

### IMU (imu0):
- ❌ **x, y position** → ZAYIF (KAPALI, RF2O kullanılacak)
- ❌ **yaw orientation** → **KAPALI** (drift riski, sadece gyro kullan)
- ✅ **vyaw angular velocity** → GÜÇLÜ (kullan, drift yok)
- ❌ **linear acceleration** → ZAYIF (KAPALI, drift kaynağı)

### Sonuç:
- **Position:** RF2O'dan (x, y)
- **Velocity:** RF2O'dan (vx, vy)
- **Orientation:** RF2O'dan türetilir (IMU'dan değil, drift önleme)
- **Angular Velocity:** IMU'dan (vyaw, drift yok)

---

## 🧪 TEST EDİLMESİ GEREKENLER

1. **EKF Output Kontrolü:**
   ```bash
   ros2 topic hz /odometry/filtered
   ros2 topic echo /odometry/filtered --once
   ```

2. **TF Kontrolü:**
   ```bash
   ros2 run tf2_ros tf2_echo odom base_link
   ```

3. **RViz'de Görselleştirme:**
   - Robot'un hareketi daha stabil olmalı
   - Jitter azalmalı
   - Drift azalmalı

---

## ⚠️ ÖNEMLİ NOTLAR

1. **IMU Orientation KAPALI:**
   - PX4 `vehicle_attitude` (quaternion) drift'e neden olabilir
   - Sadece `gyro_rad[2]` (vyaw) kullanılıyor
   - Orientation RF2O'dan türetilir

2. **imu0_relative: true:**
   - IMU'nun kendi referans frame'ini kullanır
   - Drift'i azaltır

3. **Process Noise:**
   - Düşük değerler = daha stabil ama daha yavaş response
   - Yüksek değerler = daha responsive ama daha gürültülü
   - Optimize edilmiş değerler: denge noktası

---

**Son Güncelleme:** 2025-12-25  
**Durum:** EKF optimize edildi, test edilmeli
