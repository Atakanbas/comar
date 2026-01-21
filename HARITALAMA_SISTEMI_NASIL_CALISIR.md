# 🗺️ HARİTALAMA SİSTEMİ - DETAYLI AÇIKLAMA

**Tarih:** 2025-12-26  
**Sistem:** ROS2 Humble | 2D LiDAR SLAM | RF2O + IMU Fusion | SLAM Toolbox  
**Durum:** Sistem çalışır vaziyette

---

## 📋 İÇİNDEKİLER

1. [Genel Bakış](#genel-bakış)
2. [Sistem Mimarisi](#sistem-mimarisi)
3. [Veri Akışı (Adım Adım)](#veri-akışı-adım-adım)
4. [Her Bileşenin Ne Yaptığı](#her-bileşenin-ne-yaptığı)
5. [Transform (TF) Zinciri](#transform-tf-zinciri)
6. [Parametreler ve Ayar Mantığı](#parametreler-ve-ayar-mantığı)
7. [Neden Bu Şekilde?](#neden-bu-şekilde)

---

## 🎯 GENEL BAKIŞ

### Sistem Ne Yapıyor?

Bu sistem, robotun **çevresini haritalayarak** ve **kendi konumunu belirleyerek** otonom hareket etmesini sağlar. İki ana görevi var:

1. **Haritalama (Mapping)**: Robotun çevresindeki engelleri ve boş alanları tespit edip bir harita oluşturur
2. **Lokalizasyon (Localization)**: Robotun bu harita içindeki konumunu sürekli olarak belirler

**SLAM (Simultaneous Localization and Mapping)**: Bu iki işlemi aynı anda yapar.

### Kullanılan Sensörler

- **YDLIDAR G2**: 2D LiDAR sensörü (360° tarama, 16m menzil)
- **Pixhawk 6X IMU**: Gyroscope (dönüş hızı ölçümü)

### Kullanılan Algoritmalar

- **RF2O**: Laser odometry (LiDAR'dan hareket tahmini)
- **EKF (Extended Kalman Filter)**: Sensor fusion (RF2O + IMU birleştirme)
- **SLAM Toolbox**: Harita oluşturma ve loop closure

---

## 🏗️ SİSTEM MİMARİSİ

### Genel Akış Şeması

```
┌─────────────────────────────────────────────────────────────┐
│                    HARİTALAMA PİPELİNE                       │
└─────────────────────────────────────────────────────────────┘

1. YDLIDAR G2 (Fiziksel Sensör)
   │
   ├─→ /scan (LaserScan mesajı)
   │
   ├─→ RF2O Laser Odometry
   │   │
   │   ├─→ İki scan'i karşılaştırır
   │   ├─→ Robotun ne kadar hareket ettiğini hesaplar
   │   └─→ /rf2o/odom (Odometry mesajı)
   │       │
   │       └─→ Covariance Fixer
   │           │
   │           └─→ /rf2o/odom_cov (Covariance düzeltilmiş)
   │
   ├─→ PX4 IMU Bridge
   │   │
   │   ├─→ PX4'ten IMU verisini alır
   │   └─→ /imu/data (Imu mesajı)
   │       │
   │       └─→ Covariance Fixer
   │           │
   │           └─→ /imu/data_cov (Covariance düzeltilmiş)
   │
   └─→ SLAM Toolbox
       │
       ├─→ Scan'leri haritaya ekler
       ├─→ Loop closure yapar (aynı yere dönünce)
       └─→ /map (OccupancyGrid - harita)

2. EKF Filter (robot_localization)
   │
   ├─→ RF2O odometry alır (x, y, vx, vy)
   ├─→ IMU verisi alır (vyaw - dönüş hızı)
   ├─→ İkisini birleştirir (sensor fusion)
   └─→ /odometry/filtered + TF: odom → base_link

3. SLAM Toolbox
   │
   ├─→ /scan alır (LaserScan)
   ├─→ TF'den odometry okur (odom → base_link)
   ├─→ Scan'leri haritaya ekler
   ├─→ Loop closure yapar
   └─→ /map + TF: map → odom
```

---

## 🔄 VERİ AKIŞI (ADIM ADIM)

### Adım 1: LiDAR Verisi Toplama

**YDLIDAR G2 Driver** (`ydlidar_ros2_driver_node`)

**Ne yapıyor?**
- LiDAR sensöründen ham veri alır
- Bu veriyi ROS2 mesaj formatına çevirir
- `/scan` topic'ine yayınlar

**Çıktı:**
```yaml
Topic: /scan
Type: sensor_msgs/LaserScan
Frame: laser_frame
Frequency: ~10 Hz
Data:
  - ranges: [mesafe değerleri, metre cinsinden]
  - intensities: [yoğunluk değerleri]
  - angle_min: -π (rad)
  - angle_max: +π (rad)
  - angle_increment: ~0.0087 (rad)  # ~0.5°
```

**Örnek:**
- 720 nokta/360° = her 0.5°'de bir mesafe ölçümü
- Range: 0.1m - 16.0m
- Her 0.1 saniyede bir yeni scan (10 Hz)

---

### Adım 2: Robot Hareket Tahmini (RF2O)

**RF2O Laser Odometry** (`rf2o_laser_odometry_node`)

**Ne yapıyor?**
- İki ardışık scan'i karşılaştırır
- İki scan arasındaki farkı analiz eder
- Robotun ne kadar hareket ettiğini hesaplar (x, y, yaw)
- Robotun hızını hesaplar (vx, vy, vyaw)

**Algoritma:**
1. Önceki scan'i referans alır
2. Yeni scan'i önceki scan'e hizalamaya çalışır (scan matching)
3. Hizalamak için gereken dönüş ve öteleme = robot hareketi

**Çıktı:**
```yaml
Topic: /rf2o/odom
Type: nav_msgs/Odometry
Frame: odom
Child Frame: base_link
Data:
  - pose.position.x, y: Robot konumu (metre)
  - pose.orientation.z (yaw): Robot yönü (radyan)
  - twist.linear.x, y: Robot hızı (m/s)
  - twist.angular.z (vyaw): Dönüş hızı (rad/s)
```

**Önemli Notlar:**
- RF2O **translation (x, y)** için çok iyi → Kullanılıyor ✅
- RF2O **rotation (yaw)** için zayıf → Kullanılmıyor ❌ (IMU kullanılacak)
- RF2O **TF yayınlamıyor** (EKF ile çakışmayı önlemek için)

**Neden TF yayınlamıyor?**
- EKF birden fazla sensörü birleştirir
- Eğer RF2O da TF yayınlarsa, iki farklı `odom → base_link` transform'u olur
- Bu çakışmaya neden olur, SLAM Toolbox karışır

---

### Adım 3: IMU Verisi Toplama

**PX4 IMU Bridge** (`px4_to_imu_bridge`)

**Ne yapıyor?**
- PX4 autopilot'tan IMU verisini alır (MicroXRCE-DDS üzerinden)
- ROS2 Imu mesaj formatına çevirir
- `/imu/data` topic'ine yayınlar

**Çıktı:**
```yaml
Topic: /imu/data
Type: sensor_msgs/Imu
Frame: imu_link
Data:
  - angular_velocity.z (vyaw): Dönüş hızı (rad/s) ⭐
  - orientation: Quaternion (yaw) - KULLANILMIYOR ❌
```

**Önemli Notlar:**
- **Sadece angular_velocity.z (vyaw) kullanılıyor** ✅
- **Orientation (yaw) kullanılmıyor** ❌ (drift riski var)
- PX4'ten gelen quaternion drift'e neden olabilir
- Sadece gyro (dönüş hızı) kullanarak drift minimize edilir

**Neden orientation kullanılmıyor?**
- PX4'ün `vehicle_attitude` topic'i manyetik pusula etkisiyle drift yapabilir
- Gyro (angular velocity) daha güvenilir
- Yaw'ı gyro'dan entegre ederiz, SLAM scan-matching ile drift'i düzeltir

---

### Adım 4: Covariance Düzeltme

**Covariance Fixer** (`cov_fixer.py`)

**Ne yapıyor?**
- RF2O ve IMU mesajlarındaki covariance matrislerini düzeltir
- 0 olan covariance değerlerini makul değerlerle doldurur
- EKF'nin hangi sensöre ne kadar güveneceğini belirler

**Covariance Nedir?**
- Sensörün ne kadar güvenilir olduğunu gösterir
- Düşük covariance = Yüksek güven = EKF daha çok kullan
- Yüksek covariance = Düşük güven = EKF daha az kullan

**RF2O Covariance:**
```python
# Position (x, y) - GÜÇLÜ
pose_cov[0] = 0.02²  # x position (düşük = güvenilir)
pose_cov[7] = 0.02²  # y position (düşük = güvenilir)

# Yaw - ZAYIF (kullanılmıyor)
pose_cov[35] = 999.0  # yaw (çok yüksek = güvenilmez, kullanılmayacak)

# Velocity (vx, vy) - GÜÇLÜ
twist_cov[0] = 0.04²  # vx (düşük = güvenilir)
twist_cov[7] = 0.04²  # vy (düşük = güvenilir)

# Angular velocity (vyaw) - ZAYIF (kullanılmıyor)
twist_cov[35] = 999.0  # vyaw (çok yüksek = güvenilmez, IMU kullanılacak)
```

**IMU Covariance:**
```python
# Gyro z (vyaw) - ÇOK GÜÇLÜ
gyro_cov[8] = 0.01²  # vyaw (çok düşük = çok güvenilir) ⭐

# Orientation (yaw) - KAPALI
ori_cov[8] = 99999.0  # yaw (çok yüksek = kullanılmıyor) ❌
```

**Çıktı:**
- `/rf2o/odom_cov`: Covariance düzeltilmiş RF2O odometry
- `/imu/data_cov`: Covariance düzeltilmiş IMU verisi

---

### Adım 5: Sensor Fusion (EKF)

**EKF Filter** (`ekf_filter_node` - robot_localization)

**Ne yapıyor?**
- RF2O ve IMU verilerini birleştirir (sensor fusion)
- Robotun konumunu ve hızını daha doğru tahmin eder
- `odom → base_link` transform'unu yayınlar

**Fusion Stratejisi:**

**RF2O'dan alınanlar:**
- ✅ x, y (position) - Translation güçlü
- ✅ vx, vy (linear velocity) - Velocity güçlü
- ❌ yaw, vyaw - Rotation zayıf, kullanılmıyor

**IMU'dan alınanlar:**
- ✅ vyaw (angular velocity z) - Gyro çok güvenilir
- ❌ yaw (orientation) - Drift riski, kullanılmıyor
- ❌ x, y, vx, vy - Translation zayıf, kullanılmıyor

**EKF Nasıl Çalışıyor?**

1. **Prediction (Tahmin):**
   - Önceki konum + hız × zaman = Yeni tahmin konumu
   - Önceki yaw + vyaw × zaman = Yeni tahmin yaw'ı

2. **Update (Güncelleme):**
   - RF2O'dan gelen x, y ile tahmini karşılaştırır
   - IMU'dan gelen vyaw ile tahmini karşılaştırır
   - Covariance'lara göre ağırlık verir (düşük covariance = daha çok güven)
   - En iyi tahmini hesaplar (Kalman filter)

3. **Output:**
   - `/odometry/filtered`: Filtrelenmiş odometry
   - TF: `odom → base_link` transform

**Örnek:**
```
RF2O: "Robot 0.1m ileri gitti" (covariance: 0.02² = güvenilir)
IMU: "Robot 0.05 rad/s hızla dönüyor" (covariance: 0.01² = çok güvenilir)

EKF:
  - RF2O'ya %70 güven → x, y'yi RF2O'dan alır
  - IMU'ya %90 güven → vyaw'ı IMU'dan alır
  - İkisini birleştirir → En iyi tahmin
```

**Çıktı:**
```yaml
Topic: /odometry/filtered
Type: nav_msgs/Odometry
Frame: odom
Child Frame: base_link
TF: odom → base_link (50 Hz)
```

**Neden `world_frame: odom`?**
- EKF'nin "world frame"i `odom` (map değil!)
- SLAM Toolbox `map → odom` transform'unu yayınlar
- Bu şekilde EKF ve SLAM birbirine karışmaz

---

### Adım 6: Harita Oluşturma (SLAM Toolbox)

**SLAM Toolbox** (`async_slam_toolbox_node`)

**Ne yapıyor?**
- `/scan` mesajlarını alır
- TF'den robot konumunu okur (`odom → base_link`)
- Scan'leri haritaya ekler
- Loop closure yapar (aynı yere dönünce haritayı düzeltir)
- `/map` topic'ine yayınlar

**SLAM Nasıl Çalışıyor?**

1. **Scan Matching:**
   - Yeni scan'i önceki scan'lere hizalamaya çalışır
   - En iyi hizalamayı bulur (ICP - Iterative Closest Point)
   - Robotun konumunu günceller

2. **Map Update:**
   - Scan'i haritaya ekler
   - Engelleri işaretler (occupied cells)
   - Boş alanları işaretler (free cells)

3. **Loop Closure:**
   - Robot aynı yere dönünce tespit eder
   - Haritayı düzeltir (drift'i azaltır)
   - `map → odom` transform'unu günceller

**Çıktı:**
```yaml
Topic: /map
Type: nav_msgs/OccupancyGrid
Frame: map
Data:
  - resolution: 0.05 m (5 cm grid)
  - width, height: Harita boyutu (pixel)
  - data: [0-100 arası değerler]
    - -1: Bilinmeyen
    - 0: Boş alan (free)
    - 100: Engel (occupied)
TF: map → odom (50 Hz)
```

**Önemli Notlar:**
- SLAM Toolbox **odometry'yi TF'den okur** (topic'ten değil!)
- `odom → base_link` transform'unu sürekli okur
- Bu transform'u kullanarak scan'leri haritaya yerleştirir
- Loop closure yapınca `map → odom` transform'unu günceller

**Neden TF'den okur?**
- EKF zaten sensor fusion yapmış, en iyi odometry'yi üretiyor
- SLAM Toolbox'ın kendi odometry'si yok, EKF'den alır
- Bu şekilde RF2O + IMU fusion'ı kullanır

---

## 🔗 TRANSFORM (TF) ZİNCİRİ

### TF Nedir?

**Transform (TF)**: İki frame (koordinat sistemi) arasındaki dönüşümü tanımlar.

**Örnek:**
- `base_link → laser_frame`: LiDAR'ın robot üzerindeki konumu
- `odom → base_link`: Robotun odometry frame'deki konumu
- `map → odom`: SLAM'in odometry'yi düzeltmesi

### TF Zinciri (Bizim Sistemimizde)

```
map (SLAM Toolbox yayınlar)
  │
  │ Transform: map → odom
  │ (SLAM Toolbox loop closure yapınca güncellenir)
  │
  ↓
odom (EKF yayınlar)
  │
  │ Transform: odom → base_link
  │ (EKF sensor fusion yapınca güncellenir)
  │
  ↓
base_link (Robot base frame)
  │
  ├─→ Transform: base_link → laser_frame
  │   (robot_state_publisher yayınlar - URDF'den)
  │   (SABİT: LiDAR'ın robot üzerindeki konumu)
  │
  └─→ Transform: base_link → imu_link
      (robot_state_publisher yayınlar - URDF'den)
      (SABİT: IMU'nun robot üzerindeki konumu)
```

### Her Transform'u Kim Yayınlıyor?

1. **`map → odom`**: SLAM Toolbox
   - Loop closure yapınca güncellenir
   - Drift'i düzeltir

2. **`odom → base_link`**: EKF Filter
   - Sensor fusion yapınca güncellenir
   - RF2O + IMU birleştirmesi

3. **`base_link → laser_frame`**: robot_state_publisher
   - URDF'den okur
   - SABİT (robot dönse bile değişmez)

4. **`base_link → imu_link`**: robot_state_publisher
   - URDF'den okur
   - SABİT (robot dönse bile değişmez)

### Neden Bu Şekilde?

**`map → odom → base_link` zinciri:**
- `map`: Global harita frame (sabit)
- `odom`: Odometry frame (drift var, ama SLAM düzeltir)
- `base_link`: Robot frame (hareket eder)

**Avantajları:**
- SLAM sadece `map → odom` transform'unu günceller
- EKF sadece `odom → base_link` transform'unu günceller
- Birbirine karışmaz, modüler yapı

---

## ⚙️ PARAMETRELER VE AYAR MANTIĞI

### EKF Parametreleri

**`ekf.yaml`**

#### 1. Frequency (50 Hz)
```yaml
frequency: 50.0
```
- EKF'nin saniyede kaç kez güncelleneceği
- 50 Hz = Her 0.02 saniyede bir güncelleme
- **Neden 50 Hz?** Çok yüksek (80 Hz) jitter yapar, çok düşük (30 Hz) gecikme yapar

#### 2. History Length (0.3 s)
```yaml
history_length: 0.3
```
- EKF'nin ne kadar geçmiş veriyi saklayacağı
- 0.3 s = Son 0.3 saniyedeki verileri kullanır
- **Neden 0.3 s?** Daha az gecikme, daha responsive, drift önleme

#### 3. RF2O Config
```yaml
odom0_config: [
  true,  true,  false,   # x, y, z - RF2O translation GÜÇLÜ
  false, false, false,   # roll, pitch, yaw - RF2O rotation KAPALI
  true,  true,  false,   # vx, vy, vz - RF2O velocity GÜÇLÜ
  false, false, false,   # vroll, vpitch, vyaw - RF2O angular velocity KAPALI
]
```
- **true**: Bu değeri RF2O'dan al, EKF'de kullan
- **false**: Bu değeri RF2O'dan alma, başka kaynaktan al (veya kullanma)

#### 4. IMU Config
```yaml
imu0_config: [
  false, false, false,   # x, y, z - IMU translation KAPALI
  false, false, false,   # roll, pitch, yaw - IMU orientation KAPALI
  false, false, false,   # vx, vy, vz - IMU linear velocity KAPALI
  false, false, true,    # vroll, vpitch, vyaw - SADECE vyaw AÇIK
]
```
- **Sadece vyaw açık**: IMU'dan sadece dönüş hızını al
- **Orientation kapalı**: Yaw orientation drift yapar, kullanma

#### 5. Process Noise Covariance
```yaml
process_noise_covariance: [
  0.05, 0.0, ..., 0.0,   # x (0.05 = orta güven)
  0.0, 0.05, ..., 0.0,   # y (0.05 = orta güven)
  ...
  0.0, ..., 0.015, 0.0,  # vyaw (0.015 = çok güvenilir, IMU gyro)
]
```
- **Düşük değer**: Bu state çok güvenilir, az değişir
- **Yüksek değer**: Bu state az güvenilir, çok değişebilir
- **vyaw = 0.015**: IMU gyro çok güvenilir, drift yok

---

### SLAM Toolbox Parametreleri

**`slam_toolbox.yaml`**

#### 1. Map Update Interval (0.08 s)
```yaml
map_update_interval: 0.08
```
- Haritanın ne sıklıkla güncelleneceği
- 0.08 s = Her 0.08 saniyede bir harita güncelleme (~12.5 Hz)
- **Neden 0.08?** Daha hızlı hizalama, drift önleme, ama crash riski düşük

#### 2. Minimum Travel Thresholds
```yaml
minimum_time_interval: 0.08      # 80ms
minimum_travel_distance: 0.12    # 12cm
minimum_travel_heading: 0.08      # ~4.6°
```
- Robot bu kadar hareket etmeden harita güncellenmez
- **Neden bu değerler?** Çok küçük = crash riski, çok büyük = drift riski
- Orta değerler: Drift önleme + crash önleme dengesi

#### 3. Scan Buffer Size (10)
```yaml
scan_buffer_size: 10
```
- Kaç scan'i hafızada tutacak
- **Neden 10?** Daha fazla (15) = memory crash, daha az (5) = daha az stabil matching

#### 4. Loop Closure Parametreleri
```yaml
loop_search_maximum_distance: 3.0
loop_match_minimum_chain_size: 15
loop_match_maximum_variance_coarse: 2.5
```
- Loop closure ne zaman yapılacak
- **Konservatif değerler**: Yanlış loop closure önleme (map'i büker)

---

## 🤔 NEDEN BU ŞEKİLDE?

### 1. Neden RF2O Rotation Kullanılmıyor?

**Sorun:** RF2O rotation (yaw) zayıf, drift yapar

**Çözüm:** IMU gyro (vyaw) kullan, yaw'ı gyro'dan entegre et

**Sonuç:** Daha doğru yaw tahmini, drift azalır

---

### 2. Neden IMU Orientation Kullanılmıyor?

**Sorun:** PX4'ün `vehicle_attitude` quaternion'ı manyetik pusula etkisiyle drift yapar

**Çözüm:** Sadece gyro (angular velocity) kullan, yaw'ı gyro'dan entegre et

**Sonuç:** Drift minimize edilir, SLAM scan-matching ile düzeltilir

---

### 3. Neden RF2O TF Yayınlamıyor?

**Sorun:** Eğer RF2O da TF yayınlarsa, iki farklı `odom → base_link` transform'u olur

**Çözüm:** RF2O TF yayınlamaz, sadece topic yayınlar. EKF TF yayınlar.

**Sonuç:** Tek bir `odom → base_link` transform'u, çakışma yok

---

### 4. Neden EKF `world_frame: odom`?

**Sorun:** Eğer `world_frame: map` olsaydı, EKF ve SLAM birbirine karışırdı

**Çözüm:** EKF `world_frame: odom`, SLAM `map → odom` transform'unu yayınlar

**Sonuç:** Modüler yapı, birbirine karışmaz

---

### 5. Neden SLAM Toolbox TF'den Odometry Okuyor?

**Sorun:** SLAM Toolbox'ın kendi odometry'si yok

**Çözüm:** EKF'den gelen `odom → base_link` transform'unu okur

**Sonuç:** RF2O + IMU fusion'ı kullanır, daha doğru harita

---

## 📊 ÖZET: SİSTEM NASIL ÇALIŞIYOR?

### 1. LiDAR Scan Alınır
- YDLIDAR G2 → `/scan` (10 Hz)

### 2. Robot Hareketi Tahmin Edilir
- RF2O: İki scan'i karşılaştırır → x, y, vx, vy
- IMU: Gyro okur → vyaw
- Covariance Fixer: Güvenilirlik değerlerini düzeltir

### 3. Sensor Fusion Yapılır
- EKF: RF2O (x, y) + IMU (vyaw) → Birleştirir
- `odom → base_link` transform'unu yayınlar

### 4. Harita Oluşturulur
- SLAM Toolbox: Scan'leri alır, TF'den odometry okur
- Scan'leri haritaya ekler
- Loop closure yapar (drift düzeltir)
- `map → odom` transform'unu yayınlar

### 5. Sonuç
- **Harita**: `/map` topic'inde (OccupancyGrid)
- **Robot Konumu**: `map → odom → base_link` TF zinciri
- **Görselleştirme**: RViz'de harita + robot + scan'ler

---

## 🎯 BEKLENEN DAVRANIŞ

### Doğru Çalışma:
1. **Map sabit kalır** (koyu gri alan)
2. **Robot/odom hareket eder** (robot döndükçe)
3. **LaserScan map üstüne oturur** (saçaklanma yok)
4. **Loop closure yapınca harita düzeltilir** (drift azalır)

### Yanlış Çalışma (Sorunlar):
1. **LaserScan saçaklanıyor** → Yaw drift (EKF/IMU sorunu)
2. **Map oluşmuyor** → SLAM Toolbox çalışmıyor
3. **Robot model görünmüyor** → TF zinciri kopuk
4. **Harita çift oluşuyor** → Loop closure yanlış çalışıyor

---

## 🔧 SORUN GİDERME

### 1. Transform Kontrolü
```bash
bash test_transform_tree.sh
```

### 2. Yaw Drift Testi
```bash
# Robotu döndürürken:
ros2 run tf2_ros tf2_echo odom base_link
# Yaw akıcı artmalı, X-Y sabit kalmalı
```

### 3. Harita Kontrolü
```bash
# Map topic'i geliyor mu?
ros2 topic hz /map

# Map görüntüle
rviz2
# Add → Map → Topic: /map
```

---

**Son Güncelleme:** 2025-12-26  
**Durum:** Sistem çalışır vaziyette, detaylı dokümante edildi ✅
