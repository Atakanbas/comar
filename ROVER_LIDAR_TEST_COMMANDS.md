# Rover Lidar Guard - Otonom Test Komutları

## 🚀 Hızlı Başlangıç

### 1. Modülü Başlat ve Ayarla

```bash
# Modülü başlat
rover_lidar_guard start

# Enable et
param set RLG_ENABLE 1

# Debug modunu aç
param set RLG_DEBUG 1

# Önemli parametreleri ayarla
param set RLG_STOP_CM_CNT 120      # Stop threshold (cm)
param set RLG_CLR_CM_CNT 250       # Clear threshold (cm) - hysteresis
param set RLG_STOP_CM_SIDE 80      # Side obstacle threshold (cm)
param set RLG_TIMEOUT_MS 200       # Timeout (ms)
param set RLG_MODE 1                # Avoid mode enabled
param set RLG_PWM_DRIVE_US 900      # Drive PWM
param set RLG_PWM_STOP_US 800       # Stop PWM

# Kaydet
param save
```

## 📊 Canlı İzleme Komutları

### Komut 1: Obstacle Distance Topic'ini İzle (Lidar Verileri)

```bash
# Sürekli izle (10 Hz - her 100ms'de bir)
listener obstacle_distance -r 10

# Sadece bir kez göster
listener obstacle_distance -n 1

# Belirli sayıda mesaj al (örn: 100 mesaj, 10 Hz)
listener obstacle_distance -n 100 -r 10
```

**Çıktıda Göreceğiniz:**
- `distances[72]`: 72 sektörlü mesafe array'i (cm)
  - `distances[36]`: Center (0° - forward)
  - `distances[30-42]`: Center window (±15°)
  - `distances[0-29]`: Left side
  - `distances[43-71]`: Right side
- `increment`: Her sektörün açısal genişliği (derece)
- `min_distance`, `max_distance`: Sensör aralığı (cm)
- `timestamp`: Mesaj zamanı

**Örnek Çıktı:**
```
TOPIC: obstacle_distance instance 0 #1
timestamp: 1234567890
frame: 12
sensor_type: 0
distances: [65535, 65535, ..., 150, 120, 100, 80, 60, 50, 45, 50, 60, 80, 100, 120, 150, ..., 65535]
increment: 2.5
min_distance: 5
max_distance: 1000
angle_offset: 0.0
```

### Komut 2: Rover Lidar Guard Modül Durumunu İzle

```bash
# Sürekli izle (her 0.5 saniyede bir)
while true; do clear; echo "=== $(date) ==="; rover_lidar_guard status; sleep 0.5; done

# Veya tek seferlik
rover_lidar_guard status
```

**Çıktıda Göreceğiniz:**
- **State**: DISABLED, DRIVE, BRAKE, AVOID
- **PWM Output**: Motor PWM değeri (800-2000 us)
- **GPIO Movement**: Active (moving) / Inactive (stopped)
- **GPIO Brake**: Active (fren) / Release (normal)
- **GPIO Direction**: Forward / Reverse
- **GPIO Steer**: Left / Right
- **Performance counters**: Cycle time, state changes

**Örnek Çıktı:**
```
Rover Lidar Guard Status:
  Enabled: Yes
  State: BRAKE
  PWM Output: 800 us
  GPIO Movement: Inactive
  GPIO Brake: Active
  GPIO Direction: Forward
  GPIO Steer: Right
rover_lidar_guard: cycle: 1234 events, 50000us elapsed, 40.5us avg
rover_lidar_guard: state_changes: 5 events
```

### Komut 3: PWM Değerlerini İzle (Actuator Outputs)

```bash
# Actuator outputs topic'ini izle (10 Hz)
listener actuator_outputs -r 10

# Sadece bir kez göster
listener actuator_outputs -n 1
```

**Not:** MAIN6 = channel 5 (0-based index), yani `output[5]` değerine bakın.

**Örnek Çıktı:**
```
TOPIC: actuator_outputs instance 0 #1
timestamp: 1234567890
noutputs: 8
output: [0.0, 0.0, 0.0, 0.0, 0.0, 0.9, 0.0, 0.0]  # output[5] = 0.9 (900us normalized)
```

## 🔄 Kombine İzleme (Tüm Verileri Birlikte)

### Tek Komutla Tüm Verileri İzle

```bash
# Obstacle distance + Modül durumu + PWM (her 1 saniyede)
while true; do
  clear
  echo "=========================================="
  echo "=== $(date) ==="
  echo "=========================================="
  echo ""
  echo "--- OBSTACLE DISTANCE (Center Sectors) ---"
  listener obstacle_distance -n 1 2>/dev/null | grep -A5 "distances:" | head -10
  echo ""
  echo "--- ROVER LIDAR GUARD STATUS ---"
  rover_lidar_guard status 2>/dev/null
  echo ""
  echo "--- ACTUATOR OUTPUTS (MAIN6) ---"
  listener actuator_outputs -n 1 2>/dev/null | grep -E "output\[5\]|timestamp"
  echo "=========================================="
  sleep 1
done
```

### Sadece Önemli Değerleri Göster (Kompakt)

```bash
# Center sektörlerdeki mesafe değerlerini + modül durumunu göster
while true; do
  clear
  echo "=== $(date) ==="
  echo ""
  echo "OBSTACLE DISTANCES (Center):"
  listener obstacle_distance -n 1 2>/dev/null | grep -o "distances\[3[0-9]\].*" | head -10
  listener obstacle_distance -n 1 2>/dev/null | grep -o "distances\[4[0-9]\].*" | head -10
  echo ""
  echo "MODULE STATUS:"
  rover_lidar_guard status 2>/dev/null | grep -E "State|PWM|Brake"
  echo ""
  sleep 0.5
done
```

## 🧪 Test Senaryoları

### Senaryo 1: Cismin Önüne Gelmesi

**1. Başlangıç Durumu:**
```bash
rover_lidar_guard status
# Beklenen: State: DRIVE, PWM: 900 us, Brake: Release
```

**2. Cismi Önüne Getir:**
```bash
# Terminal 1: Obstacle distance izle
listener obstacle_distance -r 10

# Beklenen: distances[36] (center) < 120 cm (RLG_STOP_CM_CNT)
# Örnek: distances[36] = 50 cm → obstacle detected!
```

**3. Modül Tepkisini İzle:**
```bash
# Terminal 2: Modül durumunu izle
while true; do clear; rover_lidar_guard status; sleep 0.2; done

# Beklenen Değişiklikler:
# - State: DRIVE → BRAKE
# - PWM: 900 us → 800 us
# - GPIO Brake: Release → Active
# - GPIO Movement: Active → Inactive
```

### Senaryo 2: Cismin Önünden Gitmesi

**1. Cismi Kaldır:**
```bash
# Obstacle distance izle
listener obstacle_distance -r 10

# Beklenen: distances[36] (center) > 250 cm (RLG_CLR_CM_CNT)
# Örnek: distances[36] = 300 cm → obstacle cleared!
```

**2. Modül Tepkisini İzle:**
```bash
# Modül durumunu izle
while true; do clear; rover_lidar_guard status; sleep 0.2; done

# Beklenen Değişiklikler (hysteresis ile):
# - State: BRAKE → DRIVE
# - PWM: 800 us → 900 us (ramp ile, RLG_PWM_RAMP_MS süresince)
# - GPIO Brake: Active → Release
# - GPIO Movement: Inactive → Active
```

## 📈 Detaylı İzleme Komutları

### Center Sektörlerdeki Mesafeleri Göster

```bash
# Center window (±15°) sektörlerini göster (indeks 30-42)
listener obstacle_distance -r 5 | grep -E "distances\[(3[0-9]|4[0-2])\]"
```

### State Değişikliklerini İzle

```bash
# Sadece state değişikliklerini göster
while true; do
  STATE=$(rover_lidar_guard status 2>/dev/null | grep "State:" | awk '{print $3}')
  PWM=$(rover_lidar_guard status 2>/dev/null | grep "PWM Output:" | awk '{print $4}')
  BRAKE=$(rover_lidar_guard status 2>/dev/null | grep "GPIO Brake:" | awk '{print $4}')
  echo "$(date +%H:%M:%S) | State: $STATE | PWM: $PWM | Brake: $BRAKE"
  sleep 0.2
done
```

### Obstacle Distance Array'ini Parse Et

```bash
# Center sektörlerdeki minimum mesafeyi bul
listener obstacle_distance -n 1 2>/dev/null | grep -o "distances\[3[0-9]\].*" | sed 's/.*= //' | sort -n | head -1
```

## 🎯 Hızlı Test Komutları

### Tek Komutla Tüm Test

```bash
# Tüm verileri birlikte göster (her 1 saniyede)
watch -n 1 'echo "=== OBSTACLE DISTANCE ===" && listener obstacle_distance -n 1 2>/dev/null | tail -15 && echo "" && echo "=== ROVER LIDAR GUARD ===" && rover_lidar_guard status 2>/dev/null'
```

### Sadece Değişen Değerleri Göster

```bash
# State ve PWM değerlerini sürekli göster
while true; do
  rover_lidar_guard status 2>/dev/null | grep -E "State|PWM Output|GPIO Brake"
  sleep 0.3
done
```

## 🔍 Debug Komutları

### Obstacle Data Gelmiyor mu?

```bash
# Topic'in var olup olmadığını kontrol et
uorb status | grep obstacle_distance

# Topic'i bir kez dinle
listener obstacle_distance -n 1

# Eğer "never published" diyorsa:
# - ROS2/DDS bağlantısını kontrol et
# - uxrce_dds_client modülünün çalıştığını kontrol et
uxrce_dds_client status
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
param set RLG_ENABLE 1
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
param show RLG_ENABLE
```

## 📋 Örnek Test Senaryosu (Adım Adım)

```bash
# ============================================
# ADIM 1: Modülü Başlat ve Ayarla
# ============================================
rover_lidar_guard start
param set RLG_ENABLE 1
param set RLG_DEBUG 1
param set RLG_STOP_CM_CNT 120
param set RLG_CLR_CM_CNT 250
param set RLG_MODE 1
param save

# ============================================
# ADIM 2: İki Terminal Aç
# ============================================
# Terminal 1: Obstacle distance izle
listener obstacle_distance -r 10

# Terminal 2: Modül durumunu izle
while true; do
  clear
  echo "=== $(date +%H:%M:%S) ==="
  rover_lidar_guard status
  sleep 0.5
done

# ============================================
# ADIM 3: Test Senaryosu
# ============================================
# 3.1. Başlangıç: Cismin önünde değil
#      Beklenen: State: DRIVE, PWM: 900 us

# 3.2. Cismi önüne getir (distances[36] < 120 cm)
#      Beklenen: State: DRIVE → BRAKE
#      Beklenen: PWM: 900 us → 800 us
#      Beklenen: Brake: Release → Active

# 3.3. Cismi kaldır (distances[36] > 250 cm)
#      Beklenen: State: BRAKE → DRIVE (hysteresis)
#      Beklenen: PWM: 800 us → 900 us (ramp ile)
#      Beklenen: Brake: Active → Release
```

## 🎬 Beklenen Çıktılar

### Cismin Önüne Geldiğinde:
```
State: BRAKE
PWM Output: 800 us
GPIO Movement: Inactive
GPIO Brake: Active
GPIO Direction: Forward
GPIO Steer: Right
```

### Cismin Önünden Gittiğinde:
```
State: DRIVE
PWM Output: 900 us (ramp ile artıyor)
GPIO Movement: Active
GPIO Brake: Release
GPIO Direction: Forward
GPIO Steer: Right
```

### Obstacle Distance Örneği (Cisim Var):
```
distances[36] = 50   # Center sektör, 50 cm mesafe (OBSTACLE!)
distances[35] = 45   # Center sektör, 45 cm mesafe
distances[37] = 55   # Center sektör, 55 cm mesafe
```

### Obstacle Distance Örneği (Cisim Yok):
```
distances[36] = 1001  # Center sektör, no obstacle (max_distance + 1)
distances[35] = 1001  # Center sektör, no obstacle
distances[37] = 1001  # Center sektör, no obstacle
```

## 💡 İpuçları

1. **İki Terminal Kullan**: Bir terminalde `listener obstacle_distance`, diğerinde `rover_lidar_guard status` çalıştır
2. **Debug Modu**: `RLG_DEBUG=1` ile detaylı loglar alırsın
3. **State Değişiklikleri**: Debounce time (RLG_DEBOUNCE_MS) nedeniyle state değişiklikleri biraz gecikebilir
4. **Hysteresis**: BRAKE → DRIVE geçişi için RLG_CLR_CM_CNT (250 cm) gerekir, DRIVE → BRAKE için RLG_STOP_CM_CNT (120 cm) yeterli
5. **PWM Ramping**: DRIVE state'e geçerken PWM ramping (RLG_PWM_RAMP_MS) ile smooth acceleration olur

## 🚨 Sorun Giderme

### "never published" Hatası
- ROS2/DDS bağlantısını kontrol et
- `uxrce_dds_client status` ile modül durumunu kontrol et
- Companion computer'da DDS agent'ın çalıştığını kontrol et

### State Değişmiyor
- `RLG_ENABLE=1` olduğunu kontrol et
- `RLG_DEBUG=1` ile debug loglarını aç
- Obstacle data'nın geldiğini kontrol et (`listener obstacle_distance -n 1`)

### PWM Değişmiyor
- Modül state'ini kontrol et (`rover_lidar_guard status`)
- Parametreleri kontrol et (`param show RLG_PWM_*`)
- Actuator outputs'u kontrol et (`listener actuator_outputs -n 1`)








