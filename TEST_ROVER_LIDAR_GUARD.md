# Rover Lidar Guard - Otonom Test Rehberi

## Test Öncesi Hazırlık

### 1. Modülü Başlat ve Parametreleri Ayarla

```bash
# rover_lidar_guard modülünü başlat
rover_lidar_guard start

# Modülü enable et
param set RLG_ENABLE 1

# Debug modunu aç (detaylı log için)
param set RLG_DEBUG 1

# Parametreleri kaydet
param save
```

### 2. Önemli Parametreleri Ayarla

```bash
# Stop threshold (center obstacle için - cm)
param set RLG_STOP_CM_CNT 120

# Clear threshold (hysteresis - cm)
param set RLG_CLR_CM_CNT 250

# Side obstacle threshold (cm)
param set RLG_STOP_CM_SIDE 80

# Timeout (ms) - obstacle data timeout
param set RLG_TIMEOUT_MS 200

# Debounce time (ms) - state transition delay
param set RLG_DEBOUNCE_MS 150

# Mode: 0=straight+brake only, 1=with avoid/steer
param set RLG_MODE 1

# PWM değerleri
param set RLG_PWM_DRIVE_US 900
param set RLG_PWM_STOP_US 800

# Center window half-angle (degrees)
param set RLG_CNTR_HALF_AN 15

# Minimum valid bins
param set RLG_MIN_VAL_BIN 2

# Parametreleri kaydet
param save
```

## Canlı İzleme Komutları

### 1. Obstacle Distance Topic'ini İzle (Lidar Verileri)

```bash
# obstacle_distance topic'ini sürekli izle (10 Hz)
listener obstacle_distance -r 10

# Veya sadece bir kez göster
listener obstacle_distance -n 1

# Veya belirli sayıda mesaj al (örn: 50 mesaj)
listener obstacle_distance -n 50 -r 10
```

**Çıktı Formatı:**
- `distances[72]`: 72 sektörlü mesafe verileri (cm cinsinden)
- `increment`: Her sektörün açısal genişliği (derece)
- `min_distance`, `max_distance`: Sensör aralığı (cm)
- `angle_offset`: Açı offset'i (derece)
- `timestamp`: Mesaj zamanı

### 2. Rover Lidar Guard Modül Durumunu İzle

```bash
# Modül durumunu sürekli göster (her 0.5 saniyede bir)
while true; do rover_lidar_guard status; sleep 0.5; done

# Veya tek seferlik
rover_lidar_guard status
```

**Çıktı:**
- State: DISABLED, DRIVE, BRAKE, AVOID
- PWM Output: Motor PWM değeri (us)
- GPIO Movement: Active/Inactive
- GPIO Brake: Active/Release
- GPIO Direction: Forward/Reverse
- GPIO Steer: Left/Right

### 3. PWM Değerlerini İzle (Actuator Outputs)

```bash
# Actuator outputs topic'ini izle (MAIN6 = channel 5)
listener actuator_outputs -r 10

# Veya sadece bir kez
listener actuator_outputs -n 1
```

**Not:** MAIN6 channel 5 (0-based index) olduğu için `output[5]` değerine bakın.

### 4. Kombine İzleme (Tüm Verileri Birlikte)

```bash
# Tüm verileri birlikte izlemek için script
while true; do
  echo "=== $(date) ==="
  echo "--- Obstacle Distance ---"
  listener obstacle_distance -n 1 2>/dev/null | grep -E "distances\[|increment|min_distance|max_distance"
  echo ""
  echo "--- Rover Lidar Guard Status ---"
  rover_lidar_guard status 2>/dev/null
  echo ""
  echo "--- Actuator Outputs (MAIN6) ---"
  listener actuator_outputs -n 1 2>/dev/null | grep -E "output\[5\]|timestamp"
  echo "================================"
  sleep 1
done
```

## Test Senaryosu

### Senaryo 1: Cismin Önüne Gelmesi

1. **Başlangıç Durumu:**
   ```bash
   # Modül durumunu kontrol et
   rover_lidar_guard status
   # Beklenen: State: DRIVE, PWM: 900 us, Brake: Release
   ```

2. **Cismi Önüne Getir:**
   ```bash
   # obstacle_distance verilerini izle
   listener obstacle_distance -r 10
   # Beklenen: distances[] array'inde center sektörlerde düşük değerler (< RLG_STOP_CM_CNT)
   ```

3. **Modül Tepkisi:**
   ```bash
   # Modül durumunu izle
   while true; do rover_lidar_guard status; sleep 0.2; done
   # Beklenen: State: DRIVE → BRAKE geçişi
   # Beklenen: PWM: 900 us → 800 us
   # Beklenen: GPIO Brake: Release → Active
   ```

### Senaryo 2: Cismin Önünden Gitmesi

1. **Cismi Kaldır:**
   ```bash
   # obstacle_distance verilerini izle
   listener obstacle_distance -r 10
   # Beklenen: distances[] array'inde center sektörlerde yüksek değerler (> RLG_CLR_CM_CNT)
   ```

2. **Modül Tepkisi:**
   ```bash
   # Modül durumunu izle
   while true; do rover_lidar_guard status; sleep 0.2; done
   # Beklenen: State: BRAKE → DRIVE geçişi (hysteresis ile)
   # Beklenen: PWM: 800 us → 900 us (ramp ile)
   # Beklenen: GPIO Brake: Active → Release
   ```

## Hızlı Test Komutları

### Tek Komutla Tüm Verileri İzle

```bash
# Obstacle distance + Modül durumu (her 1 saniyede)
watch -n 1 'echo "=== OBSTACLE DISTANCE ===" && listener obstacle_distance -n 1 2>/dev/null | tail -20 && echo "" && echo "=== ROVER LIDAR GUARD ===" && rover_lidar_guard status 2>/dev/null'
```

### Sadece Önemli Değerleri Göster

```bash
# Center sektörlerdeki mesafe değerlerini göster
listener obstacle_distance -r 5 | grep -E "distances\[3[0-9]\]|distances\[4[0-9]\]"

# Modül state ve PWM değerini göster
rover_lidar_guard status | grep -E "State|PWM Output"
```

## Debug ve Sorun Giderme

### Obstacle Data Gelmiyor mu?

```bash
# Topic'in publish edilip edilmediğini kontrol et
uorb status | grep obstacle_distance

# Topic'i bir kez dinle
listener obstacle_distance -n 1

# Eğer "never published" diyorsa, ROS2/DDS bağlantısını kontrol et
```

### Modül Çalışmıyor mu?

```bash
# Modül durumunu kontrol et
rover_lidar_guard status

# Parametreleri kontrol et
param show RLG_ENABLE
param show RLG_DEBUG

# Modülü yeniden başlat
rover_lidar_guard stop
rover_lidar_guard start
```

### PWM Değerleri Değişmiyor mu?

```bash
# Actuator outputs'u kontrol et
listener actuator_outputs -n 1

# Modül status'ü kontrol et
rover_lidar_guard status

# Parametreleri kontrol et
param show RLG_PWM_DRIVE_US
param show RLG_PWM_STOP_US
```

## Örnek Test Senaryosu

```bash
# 1. Modülü başlat ve ayarla
rover_lidar_guard start
param set RLG_ENABLE 1
param set RLG_DEBUG 1
param set RLG_STOP_CM_CNT 120
param set RLG_CLR_CM_CNT 250
param save

# 2. İki terminal aç (veya iki farklı NSH session):
# Terminal 1: Obstacle distance izle
listener obstacle_distance -r 10

# Terminal 2: Modül durumunu izle
while true; do
  clear
  echo "=== $(date) ==="
  rover_lidar_guard status
  sleep 0.5
done

# 3. Test:
# - Cismi lidarın önüne getir → BRAKE state'e geçmeli
# - Cismi kaldır → DRIVE state'e geçmeli (hysteresis ile)
```

## Beklenen Çıktılar

### Cismin Önüne Geldiğinde:
```
State: BRAKE
PWM Output: 800 us
GPIO Movement: Inactive
GPIO Brake: Active
```

### Cismin Önünden Gittiğinde:
```
State: DRIVE
PWM Output: 900 us (ramp ile)
GPIO Movement: Active
GPIO Brake: Release
```

### Obstacle Distance Örneği:
```
distances[36] = 50   # Center sektör, 50 cm mesafe (obstacle var!)
distances[35] = 45   # Center sektör, 45 cm mesafe
distances[37] = 55   # Center sektör, 55 cm mesafe
```








