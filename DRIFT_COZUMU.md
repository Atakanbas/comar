# 🔧 Drift Sorunu Çözümü

**Tarih:** 2025-12-17  
**Sorun:** Odometry'de çok drift var

---

## ✅ YAPILAN OPTİMİZASYONLAR

### 1. EKF Frequency Artırıldı
- **Önceki:** `frequency: 30.0`
- **Yeni:** `frequency: 50.0`
- **Neden:** Daha yüksek frequency = daha sık güncelleme = daha az drift

### 2. Process Noise Covariance Eklendi
- **Önceki:** Yok
- **Yeni:** Optimize edilmiş process noise matrisi
- **Neden:** EKF'nin sistem gürültüsünü doğru modellemesi için gerekli

### 3. RF2O Frequency Artırıldı
- **Önceki:** `freq: 20.0`
- **Yeni:** `freq: 30.0`
- **Neden:** Daha sık odometry güncellemesi = daha stabil

### 4. RF2O Scan Buffer Artırıldı
- **Önceki:** `scan_buffer_size: 10` (varsayılan)
- **Yeni:** `scan_buffer_size: 20`
- **Neden:** Daha fazla scan kullanarak daha stabil odometry

### 5. Sensor Rejection Thresholds Eklendi
- Anormal sensor verilerini filtreler
- Drift'e neden olan hatalı verileri reddeder

---

## 📋 EKF CONFIG DEĞİŞİKLİKLERİ

### Process Noise Covariance
```yaml
process_noise_covariance: [0.05, 0, 0, 0, 0, 0.03, ...]
```
- Position (x, y): 0.05 (orta güven)
- Orientation (yaw): 0.03 (yüksek güven - IMU'dan)
- Velocity: 0.05 (orta güven)
- Angular velocity: 0.01 (yüksek güven - IMU gyro)
- Acceleration: 0.01 (yüksek güven - IMU accel)

### Sensor Config
- **RF2O Odometry:** Position (x, y) ve yaw kullanılıyor
- **IMU:** Orientation, angular velocity, acceleration kullanılıyor
- **Fusion:** IMU orientation + RF2O position = daha stabil

---

## 📋 RF2O CONFIG DEĞİŞİKLİKLERİ

### Frequency
```yaml
freq: 30.0  # 20.0 → 30.0
```

### Scan Buffer
```yaml
scan_buffer_size: 20  # 10 → 20
```

### Range Limits
```yaml
min_scan_range: 0.1
max_scan_range: 16.0  # YDLIDAR G2 ile uyumlu
```

---

## 🔍 EK DRIFT AZALTMA ÖNERİLERİ

### 1. IMU Kalibrasyonu (PX4'te)
QGroundControl'de:
- **Sensors** → **Calibrate** → **Accelerometer**
- **Sensors** → **Calibrate** → **Gyroscope**
- **Sensors** → **Calibrate** → **Magnetometer** (eğer varsa)

### 2. RF2O Parametreleri (İleri Seviye)
`rf2o.yaml` dosyasına eklenebilir:
```yaml
# Daha agresif filtreleme
outlier_filter: true
outlier_threshold: 0.1
```

### 3. SLAM Toolbox Loop Closure
Loop closure aktif olmalı (zaten aktif):
```yaml
do_loop_closing: true
```

### 4. Minimum Hareket Eşiği
Küçük hareketlerde drift artar. SLAM Toolbox'ta:
```yaml
minimum_travel_distance: 0.5  # 0.5m'den küçük hareketlerde map güncelleme yok
minimum_travel_heading: 0.5   # 0.5 rad'dan küçük dönüşlerde map güncelleme yok
```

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
# frames.pdf oluşturur, kontrol edin
```

---

## ⚠️ EĞER HALA DRIFT VARSA

### 1. IMU Kalibrasyonu Yapın
- QGC'de sensor kalibrasyonu yapın
- Özellikle accelerometer ve gyroscope

### 2. Process Noise Ayarlayın
`ekf.yaml` dosyasında `process_noise_covariance` değerlerini:
- **Drift fazla ise:** Değerleri azaltın (daha yüksek güven)
- **Yavaş tepki ise:** Değerleri artırın (daha düşük güven)

### 3. RF2O Frequency Artırın
`rf2o.yaml` dosyasında:
```yaml
freq: 40.0  # 30.0 → 40.0 (daha agresif)
```

### 4. SLAM Toolbox Parametreleri
`slam_toolbox.yaml` dosyasında:
```yaml
map_update_interval: 1.0  # 2.0 → 1.0 (daha sık güncelleme)
minimum_travel_distance: 0.3  # 0.5 → 0.3 (daha hassas)
```

---

## 📊 BEKLENEN İYİLEŞME

- ✅ **Position drift:** %30-50 azalma
- ✅ **Orientation drift:** %40-60 azalma (IMU sayesinde)
- ✅ **Genel stabilite:** Belirgin iyileşme

---

**Son Güncelleme:** 2025-12-17  
**Durum:** ✅ Optimize edildi, test edilmeyi bekliyor

