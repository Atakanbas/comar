# Rover Lidar Guard - 150° FOV Optimizasyonu

## 📋 Genel Bakış

Modül, **150° FOV (Field of View)** ve **7 sektörlü lidar verisi** için optimize edilmiştir. Companion computer tarafında 7 sektörlü veri 72 elemanlı PX4 array formatına çevrilir ve modül bu veriyi otonom olarak işler.

## 🎯 Sistem Mimarisi

```
[7 Sektörlü Lidar] → [Companion Computer Mapping] → [72 Elemanlı Array] → [PX4 DDS] → [rover_lidar_guard] → [Otonom Kontrol]
```

## 📐 Veri Formatı

### Companion Computer Çıktısı (PX4 Input)

```yaml
frame: 12                    # MAV_FRAME_BODY_FRD
sensor_type: 0              # LASER
distances: [72 eleman]      # uint16_t array, cm cinsinden
increment: 5.0              # Her bin 5° genişliğinde
min_distance: 10            # Minimum 10 cm
max_distance: 1600          # Maksimum 1600 cm
angle_offset: -75.0         # 150° FOV: -75° ile +75° arası
```

### 150° FOV Mapping

- **angle_offset = -75°**: İlk geçerli bin (-75° yönünde)
- **Valid bins**: 3-30 (150° FOV içinde)
- **Center bin**: 15 (0° yönünde, tam ön)
- **Invalid bins**: 0-2 ve 31-71 (65535 = bilinmeyen)

### 7 Sektör → 72 Bin Mapping

| Sektör | Açı Aralığı | Bin Index'leri | Açıklama |
|--------|-------------|----------------|----------|
| 0 | -75° ile -53.6° | 3-6 | Sol taraf |
| 1 | -53.6° ile -32.1° | 7-10 | Sol-orta |
| 2 | -32.1° ile -10.7° | 11-14 | Sol-ön |
| 3 | -10.7° ile +10.7° | 15-18 | **ÖN/CENTER** ⭐ |
| 4 | +10.7° ile +32.1° | 19-22 | Sağ-ön |
| 5 | +32.1° ile +53.6° | 23-26 | Sağ-orta |
| 6 | +53.6° ile +75° | 27-30 | Sağ taraf |

## 🔧 Modül Optimizasyonları

### 1. Center Obstacle Detection

Modül, **center bin (15)** ve **±15° window** içindeki sektörleri kontrol eder:

```cpp
// Center bin hesaplama
center_bin = (0° - angle_offset) / increment
center_bin = (0 - (-75)) / 5 = 15

// Center window: bin 12-18 (±15°)
start_bin = 15 - 3 = 12
end_bin = 15 + 3 = 18
```

**Kural**: Herhangi bir center bin'de mesafe < `RLG_STOP_CM_CNT` (120 cm) → **BRAKE**

### 2. Side Obstacle Detection

Modül, **center window dışındaki geçerli bin'leri** kontrol eder:

- **Left side**: Bin 3-11 (center window'dan önce, geçerli veri varsa)
- **Right side**: Bin 19-30 (center window'dan sonra, geçerli veri varsa)

**Önemli**: 65535 (bilinmeyen) değerleri otomatik olarak ignore edilir.

**Kural**: Herhangi bir side bin'de mesafe < `RLG_STOP_CM_SIDE` (80 cm) → **AVOID** (eğer `RLG_MODE=1`)

### 3. Otonom Çalışma

Modül, **otonom olarak** şu şekilde çalışır:

1. **Enable edildiğinde**: Direkt **DRIVE** state'ine geçer
2. **Obstacle yoksa**: **DRIVE** state'inde kalır, PWM verir (900 us)
3. **Center obstacle**: **BRAKE** state'ine geçer, PWM durur (800 us)
4. **Side obstacle**: **AVOID** state'ine geçer (eğer mode=1)
5. **Obstacle gidince**: Tekrar **DRIVE** state'ine geçer

### 4. Timeout Yönetimi

- **Fail-safe kapalı** (`RLG_FAIL_NO_DATA=0`): Timeout olsa bile son state'te kalır (otonom için)
- **Fail-safe açık** (`RLG_FAIL_NO_DATA=1`): Timeout'ta **BRAKE** (güvenlik için)

## 📊 Debug Log Formatı

Debug modu açıkken (`RLG_DEBUG=1`) sürekli loglar:

```
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(500cm@bin15) | Side=0 | DataValid=1
RLG: State=BRAKE | PWM=800 | Movement=Inactive | Brake=Active | Center=1(50cm@bin15) | Side=0 | DataValid=1
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(300cm@bin15) | Side=0 | DataValid=1
```

**Format**: `Center=X(Ycm@binZ)`
- `X`: Obstacle detected (1) veya yok (0)
- `Y`: Center bin'deki mesafe (cm)
- `Z`: Center bin index'i (15 = 0°)

## ⚙️ Önerilen Parametreler

```bash
# NSH terminalinde
param set RLG_ENABLE 1
param set RLG_DEBUG 1
param set RLG_CNTR_HALF_AN 15      # Center window ±15°
param set RLG_STOP_CM_CNT 120      # Ön tarafta 120 cm'de dur
param set RLG_CLR_CM_CNT 250       # 250 cm'de tekrar sür (hysteresis)
param set RLG_STOP_CM_SIDE 80      # Yan tarafta 80 cm'de dur
param set RLG_PWM_DRIVE_US 900     # Sürüş PWM'i
param set RLG_PWM_STOP_US 800      # Durma PWM'i
param set RLG_PWM_RAMP_MS 0        # Ramping kapalı (direkt PWM)
param set RLG_FAIL_NO_DATA 0       # Timeout'ta durma (otonom için)
param set RLG_MODE 1                # Avoid mode açık
param set RLG_TIMEOUT_MS 200       # 200ms timeout
param set RLG_DEBOUNCE_MS 150      # 150ms debounce
param save
```

## 🧪 Test Senaryoları

### Senaryo 1: Ön tarafta engel

**Companion computer verisi:**
```python
sector_7 = [300, 250, 200, 50, 180, 220, 280]  # Sektör 3 = 50cm
```

**Beklenen:**
- `distances[15]` = 50 cm (center bin)
- Modül: **BRAKE** state'ine geçer
- PWM: 800 us
- GPIO Brake: Active

### Senaryo 2: Sol tarafta engel

**Companion computer verisi:**
```python
sector_7 = [30, 250, 200, 150, 180, 220, 280]  # Sektör 0 = 30cm
```

**Beklenen:**
- `distances[3-6]` = 30 cm (sol taraf)
- Modül: **AVOID** state'ine geçer (eğer `RLG_MODE=1`)
- PWM: 900 us (sürüş devam)
- GPIO Steer: Sağa yönelme

### Senaryo 3: Engelsiz yol

**Companion computer verisi:**
```python
sector_7 = [500, 500, 500, 500, 500, 500, 500]  # Hepsi 5m+
```

**Beklenen:**
- Tüm bin'ler > 120 cm
- Modül: **DRIVE** state'inde kalır
- PWM: 900 us
- GPIO Movement: Active

## 🔍 Sorun Giderme

### Problem: Modül BRAKE'a geçmiyor

**Kontrol:**
```bash
# Center bin mesafesini kontrol et
listener obstacle_distance -n 1
# distances[15] değerini kontrol et (< 120 cm olmalı)

# Debug logları kontrol et
param set RLG_DEBUG 1
# "Center=1(Xcm@bin15)" görünmeli
```

### Problem: Side obstacle tespit edilmiyor

**Kontrol:**
```bash
# Side bin'leri kontrol et
listener obstacle_distance -n 1
# distances[3-11] (sol) veya distances[19-30] (sağ) < 80 cm olmalı

# Mode açık mı?
param show RLG_MODE
# RLG_MODE = 1 olmalı
```

### Problem: PWM 800 us'de kalıyor

**Kontrol:**
```bash
# State'i kontrol et
rover_lidar_guard status
# State: DRIVE olmalı

# PWM ramping kapalı mı?
param show RLG_PWM_RAMP_MS
# RLG_PWM_RAMP_MS = 0 olmalı

# Target PWM'i kontrol et
# DRIVE state'inde _target_pwm = RLG_PWM_DRIVE_US (900) olmalı
```

## 📝 Özet

Modül artık:

1. ✅ **150° FOV** için optimize edildi
2. ✅ **7 sektörlü veri** formatını destekliyor (companion computer mapping ile)
3. ✅ **65535 değerlerini** otomatik ignore ediyor (150° FOV dışı)
4. ✅ **Otonom çalışıyor**: Enable edildiğinde direkt DRIVE'a geçiyor
5. ✅ **Sürekli debug logları** veriyor (RLG_DEBUG=1)
6. ✅ **Center bin (15)** ve mesafeyi logluyor

**Companion computer tarafında**: `COMPANION_COMPUTER_SETUP_PROMPT.md` dosyasını takip edin.

**PX4 tarafında**: Bu dokümantasyondaki parametreleri ayarlayın ve test edin.








