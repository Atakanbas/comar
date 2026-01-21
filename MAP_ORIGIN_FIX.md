# 🗺️ Harita Origin ve Ortada Başlama Düzeltmesi

**Tarih:** 2025-12-26  
**Sorun:** Harita RViz'de köşeden başlıyor, ortada başlamalı ve genişleyebilmeli  
**Yedek:** `backups/map_origin_fix_20251226_030107/`

---

## 📋 YAPILAN DEĞİŞİKLİKLER

### 1. Map Start Pose Eklendi

**Yeni Parametre:**
```yaml
map_start_pose: [25.0, 25.0, 0.0]  # Harita ortada başlar (50x50m harita için ortada)
```

**Açıklama:**
- `map_start_pose: [x, y, theta]` - Robot'un başlangıç pozisyonu (harita frame'inde)
- `x: 25.0` - Robot haritanın ortasında başlar (50m harita için 25m)
- `y: 25.0` - Robot haritanın ortasında başlar (50m harita için 25m)
- `theta: 0.0` - Robot 0° açıyla başlar (ileri yön)

**Neden:**
- SLAM Toolbox haritayı (0,0) origin'inden başlatır
- Robot köşede başlarsa, harita da köşede başlar
- Robot ortada başlarsa, harita ortada başlar
- Harita genişledikçe ortada kalır

---

## ✅ BEKLENEN SONUÇ

### 1. Harita Ortada Başlar

- ✅ **Robot ortada başlar:** (25, 25) pozisyonunda
- ✅ **Harita ortada başlar:** Robot'un etrafında genişler
- ✅ **RViz'de ortada görünür:** Harita ekranın ortasında

---

### 2. Harita Genişleyebilir

- ✅ **Otomatik genişleme:** SLAM Toolbox haritayı otomatik genişletir
- ✅ **Sınırsız genişleme:** Harita robot hareket ettikçe genişler
- ✅ **Grid alanı yeterli:** 50x50m başlangıç alanı yeterli

---

### 3. RViz Görünümü

**Önceki:**
- Harita köşede başlıyor
- Robot köşede görünüyor
- Harita genişledikçe köşeden devam ediyor

**Yeni:**
- Harita ortada başlıyor
- Robot ortada görünüyor
- Harita genişledikçe ortada kalıyor

---

## 🔍 DOĞRULAMA

### 1. Robot Başlangıç Pozisyonu

```bash
# Robot'un başlangıç pozisyonunu kontrol et
ros2 topic echo /odometry/filtered --once | grep -E "position|x|y"

# Beklenen: x ≈ 25.0, y ≈ 25.0 (harita frame'inde)
```

### 2. Map Origin Kontrolü

```bash
# Map origin'i kontrol et
ros2 topic echo /map --once | grep -E "origin|info"

# Beklenen: Origin haritanın ortasında (veya yakınında)
```

### 3. RViz Görünümü

**RViz'de:**
1. Fixed Frame = map
2. Harita ortada görünmeli
3. Robot ortada görünmeli
4. Harita genişledikçe ortada kalmalı

---

## 📊 PARAMETRE AÇIKLAMASI

### map_start_pose

**Format:** `[x, y, theta]`

- **x:** Robot'un başlangıç x pozisyonu (metre)
- **y:** Robot'un başlangıç y pozisyonu (metre)
- **theta:** Robot'un başlangıç açısı (radyan)

**Örnek Değerler:**
- `[25.0, 25.0, 0.0]` - 50x50m harita için ortada (önerilen)
- `[50.0, 50.0, 0.0]` - 100x100m harita için ortada
- `[10.0, 10.0, 0.0]` - 20x20m harita için ortada

**Not:** Harita boyutuna göre değeri ayarlayabilirsiniz. 50x50m yeterli başlangıç alanı sağlar.

---

## 🎯 ÖZET

### Yapılan Değişiklik

1. ✅ **map_start_pose eklendi:** `[25.0, 25.0, 0.0]` (harita ortada başlar)

### Beklenen Sonuç

- ✅ **Harita ortada başlar:** Robot (25, 25) pozisyonunda
- ✅ **Harita genişleyebilir:** Otomatik genişleme aktif
- ✅ **RViz'de ortada görünür:** Harita ekranın ortasında

---

## 🔧 İSTEĞE BAĞLI AYARLAR

### Harita Boyutunu Değiştirmek İsterseniz

Eğer daha büyük/kücük bir başlangıç alanı istiyorsanız:

```yaml
# 100x100m harita için
map_start_pose: [50.0, 50.0, 0.0]

# 20x20m harita için
map_start_pose: [10.0, 10.0, 0.0]
```

**Not:** Harita otomatik olarak genişler, başlangıç boyutu sadece görünüm için önemli.

---

**Son Güncelleme:** 2025-12-26  
**Durum:** Harita origin ve ortada başlama parametreleri eklendi ✅
