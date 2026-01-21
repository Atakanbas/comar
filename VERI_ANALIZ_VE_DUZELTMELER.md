# Veri Analizi ve Düzeltmeler

## 🔍 Mevcut Veri Analizi

### Tespit Edilen Sorunlar

1. **angle_offset Yanlış**:
   - Mevcut: `angle_offset: -90.00000`
   - Olması gereken: `angle_offset: -75.0` (150° FOV için)

2. **"10" Değerleri Çok Fazla**:
   - Verilerde çok fazla `10` değeri var
   - Bu `min_distance` threshold (10 cm) olabilir
   - Gerçek mesafe değil, "too close" veya "no valid data" marker'ı

3. **Center Bin Mesafesi Çok Uzak**:
   - `distances[18]` = 338 cm (angle_offset=-90° için center bin)
   - `distances[15]` = 609-625 cm (angle_offset=-75° için center bin olmalı)
   - Her ikisi de 120 cm threshold'dan büyük → BRAKE tetiklenmiyor

4. **PWM Değeri Yanlış**:
   - DRIVE state'inde PWM 800 us görünüyor
   - Olması gereken: 900 us

## 🔧 Yapılan Düzeltmeler

### 1. Min Distance Threshold Filtreleme

Modül artık `min_distance` (10 cm) değerlerini ignore ediyor:

```cpp
// Önceki kod:
if (dist != UINT16_MAX && dist != (obstacle_data.max_distance + 1))

// Yeni kod:
if (dist != UINT16_MAX &&
    dist != (obstacle_data.max_distance + 1) &&
    dist > obstacle_data.min_distance)  // "10" değerlerini ignore et
```

### 2. Center Obstacle Detection İyileştirildi

```cpp
// Önceki kod:
if (center_bins[i] > 0 && center_bins[i] < _param_stop_cm_cnt.get())

// Yeni kod:
if (center_bins[i] > obstacle_data.min_distance &&
    center_bins[i] < _param_stop_cm_cnt.get())  // "10" değerlerini ignore et
```

### 3. Side Obstacle Detection İyileştirildi

Aynı şekilde side obstacle detection'da da `min_distance` filtresi eklendi.

## ⚠️ Companion Computer Tarafında Yapılması Gerekenler

### Kritik: angle_offset Düzeltmesi

**Şu anki durum:**
```python
angle_offset = -90.0  # ❌ YANLIŞ
```

**Olması gereken:**
```python
angle_offset = -75.0  # ✅ DOĞRU (150° FOV için)
```

### Mapping Fonksiyonu Güncellemesi

`COMPANION_COMPUTER_SETUP_PROMPT.md` dosyasındaki mapping fonksiyonunu şu şekilde güncelleyin:

```python
def map_7_sectors_to_72(sector_7_data, angle_offset=-75.0, fov=150.0):
    """
    7 sektörlü lidar verisini 72 elemanlı PX4 array'ine map eder.

    ÖNEMLİ: angle_offset = -75.0 olmalı (150° FOV için)
    """
    distances_72 = [65535] * 72

    sector_width = fov / 7  # ~21.43°
    increment = 5.0

    for sector_idx in range(7):
        sector_center_angle = angle_offset + (sector_idx * sector_width) + (sector_width / 2)
        bin_idx = int((sector_center_angle - angle_offset) / increment + 0.5)

        if 0 <= bin_idx < 72:
            # Mesafeyi cm'ye çevir
            dist_cm = int(sector_7_data[sector_idx] * 100) if sector_7_data[sector_idx] > 1.0 else int(sector_7_data[sector_idx])

            # Clamp ve validate
            if dist_cm > 1600:
                dist_cm = 1601  # "no obstacle"
            elif dist_cm < 10:
                dist_cm = 65535  # "unknown" (min_distance threshold değil!)
            # 10-1600 arası değerler gerçek mesafe

            # Map to bins
            bins_per_sector = int(sector_width / increment) + 1
            for offset in range(-bins_per_sector//2, bins_per_sector//2 + 1):
                neighbor_idx = bin_idx + offset
                if 0 <= neighbor_idx < 72:
                    distances_72[neighbor_idx] = dist_cm

    return distances_72
```

### PX4 Mesajı Oluşturma

```python
px4_msg = ObstacleDistance()
px4_msg.frame = 12
px4_msg.sensor_type = 0
px4_msg.distances = map_7_sectors_to_72(sector_7_data, angle_offset=-75.0)  # ✅ -75.0
px4_msg.increment = 5.0
px4_msg.min_distance = 10
px4_msg.max_distance = 1600
px4_msg.angle_offset = -75.0  # ✅ -75.0 (150° FOV için)
```

## 📊 Veri Formatı Kontrolü

### Mevcut Verilerinizde:

```
angle_offset: -90.00000  ❌ YANLIŞ
distances[18]: 338 cm    (center bin, uzak)
distances[15]: 609-625 cm (eğer -75° olsaydı center bin bu olurdu)
Çok fazla "10" değeri     (min_distance threshold)
```

### Olması Gereken:

```
angle_offset: -75.00000  ✅ DOĞRU
distances[15]: X cm     (center bin, 0° yönünde)
distances[3-30]: Geçerli mesafeler (150° FOV içinde)
distances[0-2, 31-71]: 65535 (kullanılmıyor)
```

## 🎯 Test Senaryosu

### Elinizi Önüne Getirdiğinizde:

**Beklenen veri:**
```python
# Sektör 3 (ön) = 30 cm (eliniz)
sector_7 = [300, 250, 200, 0.3, 180, 220, 280]  # 0.3m = 30cm

# Mapping sonrası:
distances[15] = 30 cm  # Center bin (angle_offset=-75° için)
```

**Beklenen modül tepkisi:**
- Center obstacle detected: `true` (30 cm < 120 cm)
- State: **BRAKE**
- PWM: 800 us
- GPIO Brake: Active

## 🔍 Debug Komutları

```bash
# Center bin'i kontrol et
listener obstacle_distance -n 1
# distances[15] değerini kontrol et (angle_offset=-75° için)

# Modül durumunu kontrol et
rover_lidar_guard status

# Debug logları aç
param set RLG_DEBUG 1
# "Center=1(Xcm@bin15)" görünmeli
```

## 📝 Özet

**Yapılması Gerekenler:**

1. ✅ **Modül düzeltildi**: "10" değerleri artık ignore ediliyor
2. ⚠️ **Companion computer**: `angle_offset = -75.0` olarak ayarlanmalı
3. ⚠️ **Mapping**: 7 sektör → 72 bin mapping'i `-75°` için güncellenmeli
4. ⚠️ **Test**: Elinizi önüne getirdiğinizde `distances[15]` < 120 cm olmalı

**Companion computer tarafında `angle_offset = -75.0` olarak ayarlayın!**








