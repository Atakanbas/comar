# Rover Lidar Guard - Test Plan ve Komutlar

## 🔍 1. Veri Akışı Kontrolü

### Gerçek Veri Akıyor mu?
```bash
# Update rate kontrol et
listener obstacle_distance -r 10

# uORB topic rate kontrol et
uorb top
```

**Beklenen Çıktı:**
- `listener obstacle_distance` çıktısında "seconds ago" sürekli küçük olmalı (< 1 saniye)
- Eğer "seconds ago" sürekli büyüyorsa → **PX4'e yeni veri gelmiyor**
- Bu durumda `rover_lidar_guard` timeout/failsafe yüzünden fren yapıyor olabilir

**Sorun Tespiti:**
- `listener obstacle_distance` çıktısında "1188 seconds ago" gibi büyük değerler varsa
- ROS2→PX4 MicroXRCE hattını düzeltmeden guard doğru çalışmaz

---

## ⚙️ 2. Parametre Ayarları (Başlangıç Seti)

```bash
# Modülü enable et
param set RLG_ENABLE 1

# Forward field of view (sadece ön koniyi kullan)
param set RLG_FOV_DEG 60          # ±30° forward cone

# Stop thresholds
param set RLG_STOP_CM_CNT 80     # 0.8 m (center)
param set RLG_STOP_CM_SIDE 60    # 0.6 m (side, daha toleranslı)

# Clear thresholds (hysteresis - STOP'tan büyük olmalı)
param set RLG_CLR_CM_CNT 110     # 1.1 m (center clear)
param set RLG_CLR_CM_SIDE 90     # 0.9 m (side clear)

# Timing
param set RLG_DEBOUNCE_MS 250    # Debounce süresi (spike önleme)
param set RLG_TIMEOUT_MS 200     # Data timeout

# Data validation
param set RLG_MIN_VAL_BIN 3      # Minimum valid bin sayısı (forward cone'da)

# Failsafe
param set RLG_FAIL_NO_DATA 1    # Timeout'ta brake (güvenlik için)

# Debug
param set RLG_DEBUG 1            # Debug log açık

# Parametreleri kaydet
param save
```

**Hız Ayarları:**
- **Yüksek hız** için: `RLG_STOP_CM_CNT = 120-150`, `RLG_CLR_CM_CNT = 150-200`
- **Düşük hız** için: `RLG_STOP_CM_CNT = 60-80`, `RLG_CLR_CM_CNT = 90-120`

---

## 🧪 3. Test Senaryoları

### Test 1: Veri Akışı Kontrolü
```bash
# Modülü başlat
rover_lidar_guard start

# Veri akışını izle
listener obstacle_distance -r 10

# Beklenen: "seconds ago" sürekli küçük (< 1 s)
```

### Test 2: Engel Yokken Fren Yapmamalı
```bash
# Robot sabit, önünde 2 m boşluk
rover_lidar_guard status

# Beklenen:
# - State: DRIVE
# - PWM: 900 us (RLG_PWM_DRIVE_US)
# - Brake: Release
# - Center: 0 (obstacle yok)
```

### Test 3: Engel Gelince Fren (Debounce ile)
```bash
# 70 cm mesafeye engel koy
# RLG_STOP_CM_CNT=80 ise debounce sonrası frenlemeli

# Beklenen (250 ms debounce sonrası):
# - State: BRAKE
# - PWM: 800 us (RLG_PWM_STOP_US)
# - Brake: Active
# - Center: 1 (obstacle detected)
```

### Test 4: Engel Çekilince Fren Bırakma (Hysteresis ile)
```bash
# Engeli 1.2 m mesafeye çek
# RLG_CLR_CM_CNT=110 ise fren bırakmalı

# Beklenen (250 ms debounce sonrası):
# - State: DRIVE
# - PWM: 900 us
# - Brake: Release
# - Center: 0 (obstacle cleared)
```

**Not:** Hysteresis sayesinde:
- DRIVE → BRAKE: `distance < 80 cm`
- BRAKE → DRIVE: `distance >= 110 cm`
- 80-110 cm arasında state değişmez (oscillation önleme)

### Test 5: Data Timeout (Kontrollü Failsafe)
```bash
# ROS2 node'u kapat (obstacle_distance yayını durdur)
# RLG_FAIL_NO_DATA=1 ise TIMEOUT_MS (200 ms) sonrası frenlemeli

# Beklenen (200 ms sonra):
# - State: BRAKE
# - PWM: 800 us
# - Brake: Active
# - DataAge: > 200 ms
```

---

## 🔧 4. Debug Komutları

### Modül Durumu
```bash
rover_lidar_guard status
```

### Debug Log (Sürekli)
```bash
# Debug log açıkken sürekli çıktı:
# RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(250cm@bin18) | Side=0 | DataAge=5ms | Valid=1
```

### Obstacle Distance Verisi
```bash
# Tek seferlik
listener obstacle_distance -n 1

# Sürekli (10 Hz)
listener obstacle_distance -r 10
```

### uORB Topic Rate
```bash
uorb top
```

### Parametre Kontrolü
```bash
# Tüm RLG parametreleri
param show RLG_*

# Belirli parametre
param show RLG_STOP_CM_CNT
param show RLG_CLR_CM_CNT
```

---

## ⚠️ 5. Sorun Giderme

### Sorun: "kafasına göre fren"
**Kontrol Listesi:**
1. ✅ Veri akışı var mı? (`listener obstacle_distance -r 10`)
2. ✅ Data age küçük mü? (< 200 ms)
3. ✅ Debounce yeterli mi? (`RLG_DEBOUNCE_MS = 250`)
4. ✅ Hysteresis çalışıyor mu? (`RLG_CLR_CM_CNT > RLG_STOP_CM_CNT`)
5. ✅ Valid bin sayısı yeterli mi? (`RLG_MIN_VAL_BIN = 3`)

### Sorun: Engel çekilince yoluna devam etmiyor
**Kontrol:**
- `RLG_CLR_CM_CNT` değeri çok yüksek olabilir → Düşür
- `RLG_DEBOUNCE_MS` çok uzun olabilir → Kısalt
- Debug log'da `Center=1` hala görünüyor mu? → Veri kontrol et

### Sorun: Unknown (65535) bin'ler fren sebebi oluyor
**Kontrol:**
- Kod `UINT16_MAX` (65535) değerlerini filtreliyor mu?
- `get_center_window_bins` fonksiyonu sadece valid bin'leri sayıyor mu?

### Sorun: Forward cone'da yeterli valid yoksa "no data" failsafe çalışmıyor
**Kontrol:**
- `RLG_MIN_VAL_BIN = 3` ayarlı mı?
- `get_center_window_bins` yeterli valid bin bulamazsa `false` dönüyor mu?

---

## 📊 6. Kabul Kriterleri

### ✅ PX4 Tarafı "Tamam" Kriterleri:

1. **Veri Akışı:**
   - ✅ `listener obstacle_distance` sürekli güncel (seconds ago küçük)
   - ✅ Update rate > 5 Hz

2. **Engel Yokken:**
   - ✅ Fren yapmıyor
   - ✅ State: DRIVE
   - ✅ PWM: 900 us

3. **Engel Gelince:**
   - ✅ Debounce sonrası (250 ms) frenliyor
   - ✅ State: BRAKE
   - ✅ PWM: 800 us
   - ✅ Brake: Active

4. **Engel Kalkınca:**
   - ✅ Hysteresis ile (distance >= RLG_CLR_CM_CNT) fren bırakıyor
   - ✅ State: DRIVE
   - ✅ PWM: 900 us

5. **Invalid Data:**
   - ✅ Unknown (65535) bin'leri fren sebebi olmuyor
   - ✅ Sadece forward cone'da yeterli valid yoksa "no data" failsafe çalışıyor

---

## 🔍 7. Fren Çatışması Kontrolü

### Aynı anda birden fazla modül PWM set ediyor mu?

```bash
# Actuator output'ları kim publish ediyor?
uorb top | grep actuator

# Collision prevention aktif mi?
param show CP_*

# Failsafe modları kontrol et
param show NAV_*
param show COM_*
```

**Eğer başka modül PWM'i override ediyorsa:**
- Collision prevention parametrelerini kapat (test için)
- Failsafe modlarını kontrol et
- `rover_lidar_guard` dışında PWM set eden modül var mı?

---

## 📝 8. Test Log Örneği

```
nsh> rover_lidar_guard start
INFO [rover_lidar_guard] Rover Lidar Guard initialized

nsh> param set RLG_DEBUG 1
nsh> param set RLG_ENABLE 1

# Engel yokken
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(250cm@bin18) | Side=0 | DataAge=5ms | Valid=1

# Engel gelince (70 cm)
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=1(70cm@bin18) | Side=0 | DataAge=5ms | Valid=1
# ... 250 ms debounce sonrası ...
RLG: State=BRAKE | PWM=800 | Movement=Inactive | Brake=Active | Center=1(70cm@bin18) | Side=0 | DataAge=5ms | Valid=1

# Engel çekilince (120 cm)
RLG: State=BRAKE | PWM=800 | Movement=Inactive | Brake=Active | Center=0(120cm@bin18) | Side=0 | DataAge=5ms | Valid=1
# ... 250 ms debounce sonrası ...
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(120cm@bin18) | Side=0 | DataAge=5ms | Valid=1
```

---

## 🎯 Sonuç

Bu test planı ile `rover_lidar_guard` modülünün:
- ✅ Stale/invalid/outlier verileri doğru yorumladığını
- ✅ "Kafasına göre fren" sorununu çözdüğünü
- ✅ Hysteresis + debounce ile stable çalıştığını
- ✅ Forward cone'da yeterli valid bin kontrolü yaptığını
- ✅ Data timeout'ta kontrollü failsafe çalıştığını

doğrulayabilirsiniz.








