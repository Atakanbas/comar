# Rover Lidar Guard Modülü - Detaylı Teknik Rapor

## 📋 İçindekiler
1. [Sistem Mimarisi](#sistem-mimarisi)
2. [Veri Akışı](#veri-akışı)
3. [obstacle_distance Veri Formatı](#obstacle_distance-veri-formatı)
4. [Parametreler ve Açıklamaları](#parametreler-ve-açıklamaları)
5. [State Machine Mantığı](#state-machine-mantığı)
6. [Obstacle Detection Algoritması](#obstacle-detection-algoritması)
7. [PWM ve GPIO Kontrolü](#pwm-ve-gpio-kontrolü)
8. [Yapılan Değişiklikler ve Düzeltmeler](#yapılan-değişiklikler-ve-düzeltmeler)
9. [Mevcut Sorunlar ve Çözümler](#mevcut-sorunlar-ve-çözümler)

---

## 🏗️ Sistem Mimarisi

### Genel Bakış
```
┌─────────────────────┐
│ Companion Computer  │
│   (ROS2 Node)       │
│  - Lidar okuma      │
│  - 7-sector mapping │
│  - DDS publish      │
└──────────┬──────────┘
           │ DDS (uXRCE-DDS)
           │ Serial: /dev/ttyS4 (TELEM2)
           ▼
┌─────────────────────┐
│   PX4 Autopilot     │
│  ┌────────────────┐ │
│  │ uxrce_dds_     │ │
│  │ client         │ │
│  │ (DDS → uORB)   │ │
│  └───────┬────────┘ │
│          │ uORB     │
│          ▼          │
│  ┌────────────────┐ │
│  │ rover_lidar_   │ │
│  │ guard          │ │
│  │ (uORB → PWM/   │ │
│  │  GPIO)         │ │
│  └───────┬────────┘ │
└──────────┼──────────┘
           │
           ▼
┌─────────────────────┐
│   Hardware Outputs  │
│  - PWM: MAIN6       │
│  - GPIO: AUX1-4     │
└─────────────────────┘
```

### Modül Konumu
- **Kaynak Kodu**: `/home/ati/PX4-Autopilot/src/modules/rover_lidar_guard/`
- **Ana Dosyalar**:
  - `rover_lidar_guard.cpp` - Ana modül implementasyonu
  - `rover_lidar_guard.h` - Header dosyası
  - `rover_lidar_guard_pins.h` - Hardware pin tanımları
  - `module.yaml` - Parametre tanımları
  - `CMakeLists.txt` - Build konfigürasyonu
  - `Kconfig` - Build sistem entegrasyonu

---

## 📡 Veri Akışı

### 1. Companion Computer → PX4 (DDS üzerinden)

**Companion Computer Tarafı:**
```python
# ROS2 Node örneği
import rclpy
from px4_msgs.msg import ObstacleDistance

# Lidar'dan 7-sector veri okuma (150° FOV)
lidar_data = read_lidar()  # [sector0, sector1, ..., sector6]

# 7-sector → 72-bin mapping (150° FOV)
obstacle_msg = ObstacleDistance()
obstacle_msg.angle_offset = -75.0  # 150° FOV için: -75° to +75°
obstacle_msg.increment = 5.0      # Her bin 5°
obstacle_msg.min_distance = 10     # Minimum mesafe (cm)
obstacle_msg.max_distance = 1600  # Maksimum mesafe (cm)
obstacle_msg.distances = map_7sector_to_72bin(lidar_data)  # 72 element array

# DDS üzerinden publish
dds_publisher.publish(obstacle_msg)
```

**PX4 Tarafı (uxrce_dds_client):**
- DDS topic: `/fmu/out/obstacle_distance` (subscription)
- uORB topic: `obstacle_distance` (publication)
- Transport: Serial `/dev/ttyS4` (TELEM2 port)

### 2. PX4 İçi Veri Akışı

**uORB Subscription:**
```cpp
// rover_lidar_guard.cpp
uORB::Subscription _obstacle_distance_sub{ORB_ID(obstacle_distance)};

// Her cycle'da (50 Hz):
obstacle_distance_s obstacle_data;
if (_obstacle_distance_sub.update(&obstacle_data)) {
    // Yeni veri geldi
    _last_obstacle_data_time = obstacle_data.timestamp;
}
```

**Veri İşleme:**
1. **Timeout Kontrolü**: Son veri gelişinden itibaren `RLG_TIMEOUT_MS` süresi geçti mi?
2. **Obstacle Analysis**: Center ve side obstacle detection
3. **State Machine Update**: Mevcut state'e göre geçiş mantığı
4. **Output Update**: PWM ve GPIO çıkışları güncelle

---

## 📊 obstacle_distance Veri Formatı

### uORB Topic Yapısı
```cpp
struct obstacle_distance_s {
    uint64_t timestamp;        // PX4 timestamp (microseconds)
    uint16_t distances[72];    // Mesafe dizisi (cm)
    float increment;           // Bin açı aralığı (degrees)
    float angle_offset;        // İlk bin açısı (degrees)
    uint16_t min_distance;     // Minimum mesafe (cm)
    uint16_t max_distance;     // Maksimum mesafe (cm)
    uint8_t frame;             // Frame ID
    uint8_t sensor_type;       // Sensor tipi
};
```

### Veri Yorumlama

**Örnek Veri:**
```
angle_offset: -90.0°  (İlk bin -90° açısında)
increment: 5.0°       (Her bin 5° aralık)
distances[0]: 46 cm   (-90° açısında 46 cm mesafe)
distances[1]: 46 cm   (-85° açısında 46 cm mesafe)
...
distances[18]: 10 cm  (0° açısında 10 cm mesafe) ← CENTER BIN
...
distances[35]: 65535  (UINT16_MAX = geçersiz/unknown)
```

**Center Bin Hesaplama:**
```cpp
// 0° (forward direction) için bin index:
int center_bin = (int)((0.0f - angle_offset) / increment + 0.5f);

// Örnek: angle_offset = -90°, increment = 5°
// center_bin = (0 - (-90)) / 5 = 18
// distances[18] = center mesafe
```

**Geçersiz Değerler:**
- `UINT16_MAX` (65535): Unknown/geçersiz mesafe
- `max_distance + 1`: "No obstacle" marker
- `0`: Geçersiz (min_distance'den küçük olamaz)

**Geçerli Değerler:**
- `min_distance` ile `max_distance` arası: Gerçek mesafe (cm)
- Örnek: `min_distance = 10`, `max_distance = 1600`
- `distances[i] = 10` → 10 cm mesafe (obstacle çok yakın!)

---

## ⚙️ Parametreler ve Açıklamaları

### Enable/Disable Parametreleri

#### `RLG_ENABLE` (int32, default: 0)
- **Açıklama**: Modülü aktif/pasif eder
- **Değerler**:
  - `0` = Disabled (modül çalışmaz, DISABLED state)
  - `1` = Enabled (modül aktif, DRIVE state'e geçebilir)
- **Kullanım**: `param set RLG_ENABLE 1`

#### `RLG_DEBUG` (int32, default: 0)
- **Açıklama**: Debug log çıktısını aktif/pasif eder
- **Değerler**:
  - `0` = Debug log kapalı
  - `1` = Debug log açık (her cycle'da PX4_INFO çıktısı)
- **Kullanım**: `param set RLG_DEBUG 1`
- **Çıktı Formatı**:
  ```
  RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(250cm@bin18) | Side=0 | DataValid=1
  ```

### PWM Parametreleri

#### `RLG_PWM_DRIVE_US` (int32, default: 900)
- **Açıklama**: DRIVE state'te motor PWM değeri (microseconds)
- **Range**: 800-2000 us
- **Kullanım**: Motor hızını kontrol eder
- **Not**: 800 us = stop, 900 us = minimum hareket, 2000 us = maksimum hız

#### `RLG_PWM_STOP_US` (int32, default: 800)
- **Açıklama**: BRAKE/DISABLED state'te motor PWM değeri (microseconds)
- **Range**: 800-2000 us
- **Kullanım**: Motoru durdurur (800 us = stop PWM)

#### `RLG_PWM_RAMP_MS` (int32, default: 0)
- **Açıklama**: DRIVE state'e geçişte PWM ramping süresi (milliseconds)
- **Range**: 0-5000 ms
- **Kullanım**:
  - `0` = Ramping yok, PWM direkt hedef değere çıkar
  - `> 0` = Linear ramping (800 us → 900 us arası yavaşça artar)
- **Örnek**: `RLG_PWM_RAMP_MS = 500` → 500 ms içinde 800 us'den 900 us'e çıkar

### Obstacle Detection Parametreleri

#### `RLG_STOP_CM_CNT` (int32, default: 120)
- **Açıklama**: Center window için stop threshold (centimeters)
- **Range**: 20-1000 cm
- **Kullanım**: Center window'da obstacle mesafesi bu değerin altındaysa → BRAKE state
- **Örnek**: `RLG_STOP_CM_CNT = 120` → 120 cm'den yakın obstacle varsa brake

#### `RLG_CLR_CM_CNT` (int32, default: 250)
- **Açıklama**: Center window için clear threshold (centimeters) - Hysteresis
- **Range**: 50-2000 cm
- **Kullanım**: BRAKE state'ten DRIVE state'e geçiş için obstacle mesafesi bu değerin üstünde olmalı
- **Hysteresis Mantığı**:
  - DRIVE → BRAKE: `distance < RLG_STOP_CM_CNT` (120 cm)
  - BRAKE → DRIVE: `distance >= RLG_CLR_CM_CNT` (250 cm)
  - Bu sayede rapid oscillation önlenir

#### `RLG_STOP_CM_SIDE` (int32, default: 80)
- **Açıklama**: Side sectors için avoid threshold (centimeters)
- **Range**: 20-1000 cm
- **Kullanım**: Side window'da obstacle mesafesi bu değerin altındaysa → AVOID state (mode enabled ise)

#### `RLG_CNTR_HALF_AN` (int32, default: 15)
- **Açıklama**: Center window yarı açı genişliği (degrees)
- **Range**: 5-45 degrees
- **Kullanım**: Center window = `[-RLG_CNTR_HALF_AN, +RLG_CNTR_HALF_AN]`
- **Örnek**: `RLG_CNTR_HALF_AN = 15` → Center window = [-15°, +15°] (30° toplam)

#### `RLG_MIN_VAL_BIN` (int32, default: 3)
- **Açıklama**: Center window'da minimum geçerli bin sayısı
- **Range**: 1-20
- **Kullanım**: Center obstacle detection için en az bu kadar geçerli bin olmalı
- **Örnek**: `RLG_MIN_VAL_BIN = 3` → En az 3 geçerli bin varsa obstacle detection yapılır

### Timing Parametreleri

#### `RLG_TIMEOUT_MS` (int32, default: 200)
- **Açıklama**: Obstacle data timeout süresi (milliseconds)
- **Range**: 50-5000 ms
- **Kullanım**: Son veri gelişinden itibaren bu süre geçerse timeout
- **Fail-Safe**: `RLG_FAIL_NO_DATA = 1` ise timeout'ta BRAKE state

#### `RLG_DEBOUNCE_MS` (int32, default: 150)
- **Açıklama**: State transition debounce süresi (milliseconds)
- **Range**: 0-2000 ms
- **Kullanım**: State değişikliklerinde bu süre beklenir (noise önleme)
- **Örnek**: `RLG_DEBOUNCE_MS = 150` → State değişikliği 150 ms sonra onaylanır

### Failsafe Parametreleri

#### `RLG_FAIL_NO_DATA` (int32, default: 0)
- **Açıklama**: Data timeout'ta failsafe aktif/pasif
- **Değerler**:
  - `0` = Timeout'ta failsafe yok (son state'te kalır)
  - `1` = Timeout'ta BRAKE state (güvenlik için)

### Mode Parametreleri

#### `RLG_MODE` (int32, default: 0)
- **Açıklama**: Avoid mode aktif/pasif
- **Değerler**:
  - `0` = Avoid mode kapalı (sadece center obstacle detection)
  - `1` = Avoid mode açık (side obstacle detection aktif)

### Hardware Parametreleri

#### `RLG_BRK_ACT_LVL` (int32, default: 0)
- **Açıklama**: Brake GPIO active level
- **Değerler**:
  - `0` = Low active (0 = brake active, 1 = brake release)
  - `1` = High active (1 = brake active, 0 = brake release)
- **Kullanım**: Hardware brake kontrolü için

---

## 🔄 State Machine Mantığı

### State Tanımları
```cpp
enum class RLGState {
    DISABLED,  // Modül kapalı
    DRIVE,     // Normal sürüş (obstacle yok)
    BRAKE,     // Obstacle tespit edildi (dur)
    AVOID      // Side obstacle tespit edildi (yön değiştir)
};
```

### State Transition Diyagramı
```
                    ┌──────────┐
                    │ DISABLED │
                    └─────┬────┘
                          │ RLG_ENABLE=1 && !center_obstacle
                          ▼
                    ┌──────────┐
                    │  DRIVE   │◄─────────┐
                    └─────┬────┘          │
                          │               │
        center_obstacle   │               │ !center_obstacle &&
                          │               │ distance >= RLG_CLR_CM_CNT
                          ▼               │
                    ┌──────────┐          │
                    │  BRAKE   │──────────┘
                    └──────────┘
                          │
        side_obstacle &&  │
        RLG_MODE=1        │
                          ▼
                    ┌──────────┐
                    │  AVOID   │
                    └──────────┘
```

### State Transition Mantığı

#### DISABLED → DRIVE
```cpp
if (RLG_ENABLE == 1 && !center_obstacle_detected) {
    if (debounce_time geçti) {
        state = DRIVE;
    }
}
```

#### DRIVE → BRAKE
```cpp
if (center_obstacle_detected) {
    if (debounce_time geçti) {
        state = BRAKE;
    }
}
```

#### DRIVE → AVOID
```cpp
if (side_obstacle_detected && RLG_MODE == 1) {
    if (debounce_time geçti) {
        state = AVOID;
    }
}
```

#### BRAKE → DRIVE
```cpp
if (!center_obstacle_detected) {
    // Hysteresis kontrolü
    if (distance >= RLG_CLR_CM_CNT) {
        if (debounce_time geçti) {
            state = DRIVE;
        }
    }
}
```

**ÖNEMLİ**: BRAKE → DRIVE geçişi için **hysteresis** kullanılır:
- DRIVE → BRAKE: `distance < RLG_STOP_CM_CNT` (120 cm)
- BRAKE → DRIVE: `distance >= RLG_CLR_CM_CNT` (250 cm)
- Bu sayede rapid oscillation önlenir (obstacle 120-250 cm arasında olsa bile)

#### AVOID → DRIVE
```cpp
if (!side_obstacle_detected) {
    if (debounce_time geçti) {
        state = DRIVE;
    }
}
```

#### AVOID → BRAKE
```cpp
if (center_obstacle_detected) {
    if (debounce_time geçti) {
        state = BRAKE;
    }
}
```

### Debounce Mekanizması
```cpp
hrt_abstime debounce_time = RLG_DEBOUNCE_MS * 1000; // microseconds

if (_prev_state != current_state || (now - _state_change_time) >= debounce_time) {
    // State değişikliği onaylandı
    _state = new_state;
    _state_change_time = now;
    _prev_state = current_state;
}
```

**Amaç**: Noise ve rapid state changes'i önlemek

---

## 🔍 Obstacle Detection Algoritması

### Center Obstacle Detection

#### 1. Center Window Hesaplama
```cpp
// Center bin index (0° forward direction)
int center_bin = (int)((0.0f - angle_offset) / increment + 0.5f);

// Center window: [-RLG_CNTR_HALF_AN, +RLG_CNTR_HALF_AN]
int half_window_bins = (int)(RLG_CNTR_HALF_AN / increment + 0.5f);
int start_bin = center_bin - half_window_bins;
int end_bin = center_bin + half_window_bins;

// Clamp to valid range [0, 71]
start_bin = max(0, start_bin);
end_bin = min(71, end_bin);
```

**Örnek**:
- `angle_offset = -90°`, `increment = 5°`, `RLG_CNTR_HALF_AN = 15°`
- `center_bin = (0 - (-90)) / 5 = 18`
- `half_window_bins = 15 / 5 = 3`
- `start_bin = 18 - 3 = 15`
- `end_bin = 18 + 3 = 21`
- Center window: bins [15, 16, 17, 18, 19, 20, 21] (7 bins, 30° toplam)

#### 2. Geçerli Bin Filtreleme
```cpp
for (int i = start_bin; i <= end_bin; i++) {
    uint16_t dist = obstacle_data.distances[i];

    // Geçerli değer kontrolü
    if (dist != UINT16_MAX &&                    // Unknown değil
        dist != (max_distance + 1) &&            // "No obstacle" marker değil
        dist > 0) {                              // 0'dan büyük
        center_bins[num_bins++] = dist;
    }
}
```

**Geçersiz Değerler**:
- `UINT16_MAX` (65535): Unknown/geçersiz
- `max_distance + 1`: "No obstacle" marker
- `0`: Geçersiz

**Geçerli Değerler**:
- `min_distance` ile `max_distance` arası: Gerçek mesafe
- Örnek: `distances[18] = 10` → 10 cm mesafe (obstacle çok yakın!)

#### 3. Minimum Bin Sayısı Kontrolü
```cpp
if (num_bins < RLG_MIN_VAL_BIN) {
    return false; // Yeterli geçerli bin yok
}
```

#### 4. Obstacle Tespiti
```cpp
for (int i = 0; i < num_bins; i++) {
    if (center_bins[i] > 0 &&
        center_bins[i] < RLG_STOP_CM_CNT) {
        return true; // Obstacle tespit edildi!
    }
}
```

**Örnek**:
- `RLG_STOP_CM_CNT = 120 cm`
- `center_bins[2] = 10 cm` → `10 < 120` → **BRAKE!**
- `center_bins[2] = 250 cm` → `250 >= 120` → **DRIVE**

### Side Obstacle Detection

#### 1. Side Window Hesaplama
```cpp
// Left side: [start_bin - 1, ..., fov_start_bin]
// Right side: [end_bin + 1, ..., fov_end_bin]

// FOV: 150° (-75° to +75°)
int fov_start_bin = (int)((-75.0f - angle_offset) / increment + 0.5f);
int fov_end_bin = (int)((75.0f - angle_offset) / increment + 0.5f);
```

#### 2. Side Obstacle Tespiti
```cpp
// Left side
for (int i = fov_start_bin; i < start_bin; i++) {
    uint16_t dist = obstacle_data.distances[i];
    if (dist != UINT16_MAX &&
        dist != (max_distance + 1) &&
        dist > 0 &&
        dist < RLG_STOP_CM_SIDE) {
        return true; // Left side obstacle
    }
}

// Right side
for (int i = end_bin + 1; i <= fov_end_bin; i++) {
    uint16_t dist = obstacle_data.distances[i];
    if (dist != UINT16_MAX &&
        dist != (max_distance + 1) &&
        dist > 0 &&
        dist < RLG_STOP_CM_SIDE) {
        return true; // Right side obstacle
    }
}
```

---

## ⚡ PWM ve GPIO Kontrolü

### PWM Kontrolü

#### Hardware
- **PWM Channel**: `MAIN6` (Pixhawk 6X)
- **Range**: 800-2000 microseconds
- **Default Values**:
  - DRIVE: 900 us
  - BRAKE/DISABLED: 800 us

#### PWM Ramping
```cpp
// DRIVE state'e geçişte
if (RLG_PWM_RAMP_MS > 0) {
    // Linear interpolation
    float progress = elapsed / ramp_time;
    current_pwm = stop_pwm + (drive_pwm - stop_pwm) * progress;
} else {
    // Ramping yok, direkt hedef değer
    current_pwm = drive_pwm;
}
```

**Örnek**:
- `RLG_PWM_RAMP_MS = 500`
- `RLG_PWM_STOP_US = 800`
- `RLG_PWM_DRIVE_US = 900`
- 500 ms içinde: 800 us → 900 us (linear)

#### State-Based PWM
```cpp
switch (state) {
    case DISABLED:
        target_pwm = RLG_PWM_STOP_US;  // 800 us
        break;
    case DRIVE:
        target_pwm = RLG_PWM_DRIVE_US; // 900 us
        break;
    case BRAKE:
        target_pwm = RLG_PWM_STOP_US;  // 800 us
        break;
    case AVOID:
        target_pwm = RLG_PWM_DRIVE_US; // 900 us
        break;
}
```

### GPIO Kontrolü

#### Hardware Pins (Pixhawk 6X)
- **AUX1**: Movement flag (GPIO)
- **AUX2**: Brake control (GPIO)
- **AUX3**: Direction (GPIO) - Forward/Reverse
- **AUX4**: Steer (GPIO) - Left/Right

#### GPIO State Logic

**DISABLED State**:
```cpp
gpio_movement = INACTIVE;
gpio_brake = (RLG_BRK_ACT_LVL == 0) ? ACTIVE : RELEASE;
```

**DRIVE State**:
```cpp
gpio_movement = ACTIVE;
gpio_brake = (RLG_BRK_ACT_LVL == 0) ? RELEASE : ACTIVE;
```

**BRAKE State**:
```cpp
gpio_movement = INACTIVE;
gpio_brake = (RLG_BRK_ACT_LVL == 0) ? ACTIVE : RELEASE;
```

**AVOID State**:
```cpp
gpio_movement = ACTIVE;
gpio_brake = (RLG_BRK_ACT_LVL == 0) ? RELEASE : ACTIVE;
gpio_steer = RIGHT; // Simplified - always steer right
```

---

## 🔧 Yapılan Değişiklikler ve Düzeltmeler

### 1. Min Distance Filtresi Kaldırıldı
**Sorun**: `min_distance` (10 cm) değerleri geçersiz olarak filtreleniyordu.
**Çözüm**: `min_distance` değerleri artık geçerli mesafe olarak kabul ediliyor.
```cpp
// ÖNCE (YANLIŞ):
if (dist > obstacle_data.min_distance) { ... }

// SONRA (DOĞRU):
if (dist > 0) { ... }  // 10 cm değeri geçerli!
```

### 2. PWM Ramping Düzeltmesi
**Sorun**: DRIVE state'e geçişte PWM ramping başlamıyordu.
**Çözüm**: State değişikliğini takip etmek için `last_state_for_output` static değişkeni eklendi.
```cpp
static RLGState last_state_for_output = RLGState::DISABLED;

if (last_state_for_output != RLGState::DRIVE) {
    // State just changed to DRIVE - start ramping
    if (RLG_PWM_RAMP_MS > 0) {
        _pwm_ramp_start_time = now;
        _pwm_ramping = true;
    }
}
last_state_for_output = _state;
```

### 3. Hysteresis Eklendi (BRAKE → DRIVE)
**Sorun**: BRAKE → DRIVE geçişi rapid oscillation'a neden oluyordu.
**Çözüm**: `RLG_CLR_CM_CNT` parametresi ile hysteresis eklendi.
```cpp
// BRAKE → DRIVE geçişi için
if (!center_obstacle_detected) {
    // Hysteresis: distance >= RLG_CLR_CM_CNT olmalı
    if (distance >= RLG_CLR_CM_CNT) {
        state = DRIVE;
    }
}
```

### 4. Center Bin Hesaplama Düzeltmesi
**Sorun**: `angle_offset` kullanılmıyordu, center bin yanlış hesaplanıyordu.
**Çözüm**: `angle_offset` kullanılarak center bin doğru hesaplanıyor.
```cpp
int center_bin = (int)((0.0f - obstacle_data.angle_offset) / obstacle_data.increment + 0.5f);
```

### 5. Geçersiz Değer Filtreleme
**Sorun**: `UINT16_MAX` ve `max_distance + 1` değerleri obstacle olarak algılanıyordu.
**Çözüm**: Bu değerler filtreleniyor.
```cpp
if (dist != UINT16_MAX &&
    dist != (obstacle_data.max_distance + 1) &&
    dist > 0) {
    // Geçerli mesafe
}
```

---

## ⚠️ Mevcut Sorunlar ve Çözümler

### Sorun 1: Brake Tutarsız Çalışıyor
**Belirtiler**:
- El lidarın önüne konulduğunda brake bazen geliyor, bazen gelmiyor
- State sürekli değişiyor (DRIVE ↔ BRAKE)

**Olası Nedenler**:
1. **Debounce süresi yetersiz**: `RLG_DEBOUNCE_MS` artırılmalı
2. **Center window çok dar**: `RLG_CNTR_HALF_AN` artırılmalı
3. **Stop threshold çok yüksek**: `RLG_STOP_CM_CNT` düşürülmeli
4. **Veri gelişi tutarsız**: Companion computer tarafında veri mapping sorunu

**Çözüm Önerileri**:
```bash
# Debounce süresini artır
param set RLG_DEBOUNCE_MS 300

# Center window'u genişlet
param set RLG_CNTR_HALF_AN 20

# Stop threshold'u düşür (daha hassas)
param set RLG_STOP_CM_CNT 100
```

### Sorun 2: Engel Çekilince Yoluna Devam Etmiyor
**Belirtiler**:
- BRAKE state'te kalıyor
- DRIVE state'e geçmiyor

**Olası Nedenler**:
1. **Hysteresis çok yüksek**: `RLG_CLR_CM_CNT` düşürülmeli
2. **Center obstacle detection hala true**: Veri hala obstacle gösteriyor
3. **Debounce süresi çok uzun**: `RLG_DEBOUNCE_MS` düşürülmeli

**Çözüm Önerileri**:
```bash
# Clear threshold'u düşür (daha kolay clear)
param set RLG_CLR_CM_CNT 150

# Debounce süresini düşür (daha hızlı geçiş)
param set RLG_DEBOUNCE_MS 100
```

### Sorun 3: PWM Hep 800 us (DRIVE State'te)
**Belirtiler**:
- DRIVE state'te PWM 800 us (900 us olmalı)

**Olası Nedenler**:
1. **PWM ramping bitmemiş**: Ramping süresi çok uzun
2. **State değişikliği algılanmıyor**: `last_state_for_output` güncellenmiyor
3. **Target PWM yanlış**: `RLG_PWM_DRIVE_US` kontrol edilmeli

**Çözüm Önerileri**:
```bash
# Ramping'i kapat (direkt 900 us)
param set RLG_PWM_RAMP_MS 0

# Drive PWM'i kontrol et
param show RLG_PWM_DRIVE_US
param set RLG_PWM_DRIVE_US 900
```

### Sorun 4: angle_offset Yanlış (-90° yerine -75° olmalı)
**Belirtiler**:
- `listener obstacle_distance` çıktısında `angle_offset: -90.0`
- 150° FOV için `-75.0` olmalı

**Neden**: Companion computer tarafında `angle_offset` yanlış set ediliyor.

**Çözüm**: Companion computer ROS2 node'unda:
```python
obstacle_msg.angle_offset = -75.0  # 150° FOV için: -75° to +75°
```

---

## 📝 Test Senaryoları

### Test 1: Center Obstacle Detection
1. Modülü başlat: `rover_lidar_guard start`
2. Enable et: `param set RLG_ENABLE 1`
3. Debug aç: `param set RLG_DEBUG 1`
4. Elini lidarın önüne koy (10-20 cm mesafe)
5. Beklenen: State = BRAKE, PWM = 800 us, Brake = Active
6. Elini çek
7. Beklenen: State = DRIVE, PWM = 900 us, Brake = Release

### Test 2: Hysteresis Kontrolü
1. `RLG_STOP_CM_CNT = 120`, `RLG_CLR_CM_CNT = 250` ayarla
2. Obstacle'ı 100 cm mesafeye koy → BRAKE
3. Obstacle'ı 150 cm mesafeye çek → Hala BRAKE (hysteresis)
4. Obstacle'ı 250 cm mesafeye çek → DRIVE

### Test 3: PWM Ramping
1. `RLG_PWM_RAMP_MS = 500` ayarla
2. BRAKE → DRIVE geçişi yap
3. Beklenen: PWM 800 us → 900 us (500 ms içinde linear)

### Test 4: Timeout Kontrolü
1. `RLG_TIMEOUT_MS = 200`, `RLG_FAIL_NO_DATA = 1` ayarla
2. Companion computer'ı kapat (veri gelmeyi durdur)
3. Beklenen: 200 ms sonra BRAKE state

---

## 🔍 Debug Komutları

### NSH Terminal Komutları
```bash
# Modül durumu
rover_lidar_guard status

# Parametreleri kontrol et
param show RLG_*

# Obstacle distance verisini izle
listener obstacle_distance -r 10

# Debug log'u aç
param set RLG_DEBUG 1

# Modülü başlat/durdur
rover_lidar_guard start
rover_lidar_guard stop
```

### Debug Log Çıktısı
```
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(250cm@bin18) | Side=0 | DataValid=1
RLG: State=BRAKE | PWM=800 | Movement=Inactive | Brake=Active | Center=1(10cm@bin18) | Side=0 | DataValid=1
```

**Açıklama**:
- `State`: Mevcut state (DISABLED/DRIVE/BRAKE/AVOID)
- `PWM`: Mevcut PWM değeri (us)
- `Movement`: GPIO movement durumu
- `Brake`: GPIO brake durumu
- `Center`: Center obstacle detected (0/1), mesafe (cm), bin index
- `Side`: Side obstacle detected (0/1)
- `DataValid`: Veri geçerli mi (0/1)

---

## 📚 Referanslar

### İlgili Dosyalar
- `/home/ati/PX4-Autopilot/src/modules/rover_lidar_guard/rover_lidar_guard.cpp`
- `/home/ati/PX4-Autopilot/src/modules/rover_lidar_guard/rover_lidar_guard.h`
- `/home/ati/PX4-Autopilot/src/modules/rover_lidar_guard/module.yaml`
- `/home/ati/PX4-Autopilot/OBSTACLE_DISTANCE_FORMAT.md`
- `/home/ati/PX4-Autopilot/LIDAR_7_SECTOR_MAPPING.md`
- `/home/ati/PX4-Autopilot/COMPANION_COMPUTER_SETUP_PROMPT.md`

### uORB Topics
- `obstacle_distance`: Companion computer'dan gelen obstacle verisi
- `actuator_armed`: Arming durumu (şu an kullanılmıyor)

### Hardware
- **Pixhawk 6X**: FMU-V6X board
- **PWM**: MAIN6 channel
- **GPIO**: AUX1-4 pins
- **Serial**: TELEM2 port (/dev/ttyS4) for DDS

---

## 📅 Son Güncelleme
- **Tarih**: 2025-01-XX
- **Versiyon**: 1.0
- **Yazar**: PX4 Development Team

---

**Not**: Bu rapor, `rover_lidar_guard` modülünün mevcut implementasyonunu detaylıca açıklamaktadır. Sorunlar ve çözümler test edilerek doğrulanmalıdır.








