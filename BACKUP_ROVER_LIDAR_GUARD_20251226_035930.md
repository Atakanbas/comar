# Rover Lidar Guard - Çalışan Sürüm Yedeği
**Tarih:** 2025-12-26 03:59:30
**Durum:** Derleme başarılı, tüm özellikler çalışıyor

## Yedek Bilgileri

### Git Stash
```bash
git stash list
# stash@{0}: On (no branch): BACKUP_20251226_035930_rover_lidar_guard_working_version
```

### Değiştirilen Dosyalar

#### 1. Parametreler (module.yaml)
- ✅ Yeni parametreler eklendi:
  - `RLG_BRK_HOLD_MS` (400 ms) - Minimum brake hold time
  - `RLG_PWM_MAX_US` (900 us) - Hard PWM clamp
  - `RLG_PWM_CRAWL_US` (820 us) - Crawl mode PWM
  - `RLG_RAMP_STEP_US` (5 us) - PWM ramp step
  - `RLG_RAMP_PRD_MS` (30 ms) - PWM ramp period
  - `RLG_ROBUST_MODE` (1) - Robust distance calculation (second-min)
- ✅ Default değerler güncellendi:
  - `RLG_STOP_CM_CNT`: 150 cm
  - `RLG_CLR_CM_CNT`: 180 cm
  - `RLG_DEBUG`: 1 (enabled)
  - `RLG_MIN_VAL_BIN`: 2

#### 2. Sanitize Katmanı (rover_lidar_guard.cpp)
- ✅ `analyze_obstacles()` fonksiyonu tamamen yeniden yazıldı
- ✅ Min-distance anomaly detection eklendi
- ✅ Valid/clear/min_eq/unknown count tracking
- ✅ Robust center distance calculation (min/second-min/median)
- ✅ Frame kontrolü (MAV_FRAME_BODY_FRD=12)

#### 3. State Machine (rover_lidar_guard.cpp)
- ✅ Hold brake time eklendi (`RLG_BRK_HOLD_MS`)
- ✅ UNRELIABLE data handling
- ✅ Debounce mantığı düzeltildi
- ✅ Hysteresis ile center_dist kontrolü

#### 4. PWM Kontrolü (rover_lidar_guard.cpp)
- ✅ Hard clamp: PWM asla 900 us üstüne çıkmıyor
- ✅ Step-based ramping
- ✅ Crawl mode: UNRELIABLE data'da yavaşlatma

#### 5. Status Çıktısı (rover_lidar_guard.cpp)
- ✅ Data quality gösterimi
- ✅ Sanitized center distance
- ✅ Hold brake timer
- ✅ PWM control bilgileri

#### 6. Watch Komutu (rover_lidar_guard.cpp)
- ✅ `rover_lidar_guard watch [-r <Hz>]` eklendi
- ✅ Canlı monitoring için kompakt çıktı

#### 7. Autostart (rc.rover_apps)
- ✅ `rover_lidar_guard start` eklendi
- ✅ Boot'ta otomatik başlatma

## Pin Konfigürasyonu

### GPIO Pinler
- **AUX1 (PI0)**: Movement Flag
  - LOW = Active/Moving
  - HIGH = Inactive/Stopped
- **AUX2 (PH12)**: Brake Control
  - LOW = Brake Active (fren aktif)
  - HIGH = Brake Release (fren açık)
- **AUX3 (PH11)**: Direction Control
  - LOW = Forward (ileri)
  - HIGH = Reverse (geri)
- **AUX4 (PH10)**: Steer Direction
  - HIGH = Left (sol)
  - LOW = Right/Center (sağ/merkez)

### PWM
- **MAIN6 (Channel 5)**: Motor Speed Control
  - Range: 800-2000 us
  - Hard clamp: Max 900 us

### GPIO Güç Çıkışı
✅ **EVET, GPIO pinlerine logic seviyeleri gidiyor:**
- `px4_arch_configgpio()`: Pinleri OUTPUT moduna ayarlar
- `px4_arch_gpiowrite()`: Pinlere HIGH (3.3V) veya LOW (0V) yazar
- `GPIO_PUSHPULL` modu: Pin hem HIGH hem LOW durumlarında güç sağlar
- GPIO pinleri logic seviyeleri (0V/3.3V) üretir
- Harici cihazlar (relay, motor driver, vb.) bu logic seviyeleri ile kontrol edilir

## Derleme Bilgileri
- **Target:** px4_fmu-v6x_default
- **Status:** ✅ Başarılı
- **Memory Usage:**
  - FLASH: 1948940 B / 1920 KB (%99.13)
  - AXI_SRAM: 93312 B / 512 KB (%17.80)

## Test Komutları

### Modül Kontrolü
```bash
# Modül durumu
rover_lidar_guard status

# Canlı izleme
rover_lidar_guard watch -r 5

# Parametreler
param show RLG_*
```

### Obstacle Distance
```bash
# Canlı veri
listener obstacle_distance -r 10

# Tek örnek
listener obstacle_distance -n 1
```

## Önemli Notlar
- Modül boot'ta otomatik başlıyor (rc.rover_apps)
- `RLG_ENABLE=0` ise modül çalışmıyor (DISABLED state)
- GPIO pinleri doğru konfigüre edilmiş ve logic seviyeleri üretiyor
- PWM hard clamp ile güvenlik sağlanmış (max 900 us)








