# Rover Lidar Guard - Canlı İzleme Komutları

## 🎯 Hızlı Başlangıç

### Terminal 1: Debug Log (Sürekli Çıktı)
```bash
# NSH terminalinde:
param set RLG_DEBUG 1
rover_lidar_guard start
```

**Çıktı (her 20ms'de bir):**
```
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(250cm@bin18) | Side=0 | DataAge=5ms | Valid=1
RLG: State=BRAKE | PWM=800 | Movement=Inactive | Brake=Active | Center=1(70cm@bin18) | Side=0 | DataAge=5ms | Valid=1
```

### Terminal 2: Obstacle Distance (Canlı)
```bash
# NSH terminalinde:
listener obstacle_distance -r 10
```

**Çıktı (10 Hz):**
```
TOPIC: obstacle_distance instance 0 #1
obstacle_distance
    timestamp: 1234567890 (0.005 seconds ago)
    increment: 5.00000
    angle_offset: -90.00000
    distances: [46, 46, 10, 28, 10, 36, 41, 49, 10, 10, ...]
    min_distance: 10
    max_distance: 1600
```

### Terminal 3: Modül Durumu (Sürekli)
```bash
# NSH terminalinde (her 0.5 saniyede bir):
# Not: NSH'de while loop çalışmaz, manuel tekrarlayın veya debug log kullanın
rover_lidar_guard status
```

---

## 🔄 Tek Komutla Canlı İzleme (Debug Log)

**En kolay yöntem - Debug log açık:**

```bash
# 1. Debug log'u aç
param set RLG_DEBUG 1

# 2. Modülü başlat
rover_lidar_guard start

# 3. Enable et
param set RLG_ENABLE 1

# Artık sürekli çıktı göreceksin (her 20ms'de bir):
# RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(250cm@bin18) | Side=0 | DataAge=5ms | Valid=1
```

**Çıktı Açıklaması:**
- `State`: DRIVE/BRAKE/AVOID/DISABLED
- `PWM`: Mevcut PWM değeri (us)
- `Movement`: Active/Inactive
- `Brake`: Active/Release
- `Center`: 0/1 (obstacle yok/var), mesafe (cm), bin index
- `Side`: 0/1 (side obstacle yok/var)
- `DataAge`: Veri yaşı (ms) - küçük olmalı (< 200ms)
- `Valid`: 0/1 (veri geçerli mi)

---

## 📊 Obstacle Distance Canlı İzleme

### Sürekli İzleme (10 Hz)
```bash
listener obstacle_distance -r 10
```

### Tek Seferlik Okuma
```bash
listener obstacle_distance -n 1
```

### Önemli Alanlar:
- `timestamp`: Veri zamanı
- `angle_offset`: İlk bin açısı (-90° veya -75°)
- `increment`: Bin açı aralığı (5°)
- `distances[18]`: Center bin (0° forward) - **EN ÖNEMLİSİ**
- `distances[0-17]`: Sol taraf
- `distances[19-35]`: Sağ taraf (180° FOV için)
- `65535`: Unknown/geçersiz değer

---

## 🚗 Rover Durumu Canlı İzleme

### Modül Durumu
```bash
rover_lidar_guard status
```

**Çıktı:**
```
Rover Lidar Guard Status:
  Enabled: Yes
  State: DRIVE
  PWM Output: 900 us
  GPIO Movement: Active
  GPIO Brake: Release
  GPIO Direction: Forward
  GPIO Steer: Right
rover_lidar_guard: cycle: 1234 events, 123456us elapsed, 100.00us avg, min 50us max 200us 10.00us rms
rover_lidar_guard: state_changes: 5 events
```

### Parametre Kontrolü
```bash
# Tüm parametreler
param show RLG_*

# Önemli parametreler
param show RLG_ENABLE
param show RLG_STOP_CM_CNT
param show RLG_CLR_CM_CNT
param show RLG_DEBOUNCE_MS
```

---

## 🎬 Senaryo Bazlı İzleme

### Senaryo 1: Engel Yokken (Normal Sürüş)
**Beklenen Çıktı:**
```
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(250cm@bin18) | Side=0 | DataAge=5ms | Valid=1
```

**Kontrol:**
- ✅ State: DRIVE
- ✅ PWM: 900 us
- ✅ Brake: Release
- ✅ Center: 0 (obstacle yok)
- ✅ DataAge: < 200ms

### Senaryo 2: Engel Gelince (Fren)
**Beklenen Çıktı:**
```
# İlk: Obstacle tespit edildi ama henüz debounce süresi geçmedi
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=1(70cm@bin18) | Side=0 | DataAge=5ms | Valid=1

# 250ms sonra: Debounce geçti, BRAKE state
RLG: State=BRAKE | PWM=800 | Movement=Inactive | Brake=Active | Center=1(70cm@bin18) | Side=0 | DataAge=5ms | Valid=1
```

**Kontrol:**
- ✅ Center: 1 (obstacle var)
- ✅ Mesafe: < RLG_STOP_CM_CNT (80cm)
- ✅ Debounce sonrası: State=BRAKE

### Senaryo 3: Engel Çekilince (Fren Bırakma)
**Beklenen Çıktı:**
```
# İlk: Obstacle temizlendi ama hysteresis kontrolü
RLG: State=BRAKE | PWM=800 | Movement=Inactive | Brake=Active | Center=0(120cm@bin18) | Side=0 | DataAge=5ms | Valid=1

# Mesafe >= RLG_CLR_CM_CNT (110cm) ve debounce sonrası: DRIVE
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(120cm@bin18) | Side=0 | DataAge=5ms | Valid=1
```

**Kontrol:**
- ✅ Center: 0 (obstacle yok)
- ✅ Mesafe: >= RLG_CLR_CM_CNT (110cm)
- ✅ Debounce sonrası: State=DRIVE

---

## ⚠️ Sorun Tespiti

### Sorun: "kafasına göre fren"
**Kontrol Listesi:**
1. ✅ DataAge küçük mü? (< 200ms)
   - `DataAge=1188ms` → **SORUN**: Veri gelmiyor!
   - `DataAge=5ms` → ✅ OK

2. ✅ Valid=1 mi?
   - `Valid=0` → Veri geçersiz/stale

3. ✅ Center değeri tutarlı mı?
   - Sürekli 0↔1 değişiyorsa → Debounce yetersiz
   - `param set RLG_DEBOUNCE_MS 300` dene

4. ✅ Mesafe değerleri mantıklı mı?
   - `Center=1(10cm@bin18)` → Obstacle çok yakın, BRAKE normal
   - `Center=1(250cm@bin18)` → **SORUN**: 250cm > 80cm, BRAKE olmamalı!

### Sorun: DataAge büyük
**Çözüm:**
```bash
# ROS2 node'unu kontrol et (companion computer tarafı)
# MicroXRCE-DDS bağlantısını kontrol et
uxrce_dds_client status
```

### Sorun: State sürekli değişiyor
**Çözüm:**
```bash
# Debounce süresini artır
param set RLG_DEBOUNCE_MS 500

# Hysteresis'i kontrol et
param show RLG_STOP_CM_CNT
param show RLG_CLR_CM_CNT
# RLG_CLR_CM_CNT > RLG_STOP_CM_CNT olmalı!
```

---

## 🔧 Hızlı Komutlar

### Tümünü Aç (Tek Seferde)
```bash
param set RLG_ENABLE 1
param set RLG_DEBUG 1
rover_lidar_guard start
```

### Tümünü Kapat
```bash
rover_lidar_guard stop
param set RLG_ENABLE 0
param set RLG_DEBUG 0
```

### Durumu Kontrol Et
```bash
rover_lidar_guard status
param show RLG_ENABLE
param show RLG_DEBUG
```

### Obstacle Distance Kontrol
```bash
listener obstacle_distance -n 1
```

---

## 📝 Örnek Canlı İzleme Senaryosu

```bash
# Terminal 1: Debug log açık
nsh> param set RLG_DEBUG 1
nsh> rover_lidar_guard start
nsh> param set RLG_ENABLE 1

# Çıktı (sürekli):
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(250cm@bin18) | Side=0 | DataAge=5ms | Valid=1
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(250cm@bin18) | Side=0 | DataAge=5ms | Valid=1
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(250cm@bin18) | Side=0 | DataAge=5ms | Valid=1

# Engel gelince (70cm):
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=1(70cm@bin18) | Side=0 | DataAge=5ms | Valid=1
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=1(70cm@bin18) | Side=0 | DataAge=5ms | Valid=1
# ... 250ms debounce sonrası ...
RLG: State=BRAKE | PWM=800 | Movement=Inactive | Brake=Active | Center=1(70cm@bin18) | Side=0 | DataAge=5ms | Valid=1
RLG: State=BRAKE | PWM=800 | Movement=Inactive | Brake=Active | Center=1(70cm@bin18) | Side=0 | DataAge=5ms | Valid=1

# Engel çekilince (120cm):
RLG: State=BRAKE | PWM=800 | Movement=Inactive | Brake=Active | Center=0(120cm@bin18) | Side=0 | DataAge=5ms | Valid=1
# ... 250ms debounce + hysteresis (120cm >= 110cm) sonrası ...
RLG: State=DRIVE | PWM=900 | Movement=Active | Brake=Release | Center=0(120cm@bin18) | Side=0 | DataAge=5ms | Valid=1
```

---

## 🎯 Özet

**En kolay canlı izleme:**
1. `param set RLG_DEBUG 1` → Debug log aç
2. `rover_lidar_guard start` → Modülü başlat
3. `param set RLG_ENABLE 1` → Enable et
4. Artık sürekli çıktı göreceksin!

**Obstacle distance için:**
- `listener obstacle_distance -r 10` → 10 Hz rate ile izle

**Modül durumu için:**
- `rover_lidar_guard status` → Detaylı durum








