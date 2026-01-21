# 🔍 YDLIDAR SDK DETAYLI ANALİZ RAPORU

**Tarih:** 2025-12-17  
**Hedef:** YDLIDAR G2 için doğru parametreleri bulmak

---

## 📋 SDK DOKÜMANTASYONU ANALİZİ

### 1. Dataset.md - G2 Parametreleri (RESMİ KAYNAK)

**Kaynak:** `src/YDLidar-SDK/doc/Dataset.md`

| Parametre | Değer | Açıklama |
|-----------|-------|----------|
| **Model** | 15 | G2 model numarası |
| **Baudrate** | 230400 | ✅ Doğru (kullanıcı onayladı) |
| **SampleRate(K)** | 5 | ❌ Bizim kullandığımız: 9 (YANLIŞ!) |
| **Range(m)** | 0.28~16 | ❌ Bizim kullandığımız: 0.1~12 (YANLIŞ!) |
| **Frequency(HZ)** | 5~12 | ✅ Doğru (10.0 kullanıyoruz) |
| **Intensity(bit)** | true(8) | ❌ Bizim kullandığımız: false (YANLIŞ!) |
| **SingleChannel** | false | ✅ Doğru |
| **Voltage(V)** | 4.8~5.2 | Hardware gereksinimi |

**ÖNEMLİ BULGU:** G2 için `sample_rate: 5` olmalı, `9` değil!

---

### 2. Enum Analizi - Lidar Type

**Kaynak:** `src/YDLidar-SDK/core/common/ydlidar_def.h`

```cpp
typedef enum {
  TYPE_TOF = 0,           // TG series
  TYPE_TRIANGLE = 1,      // S2、S2 Pro、S4、G4、G6、G2、Tmini and other triangular protocol
  TYPE_TOF_NET = 2,       // T series
  TYPE_GS = 3,            // GS series
  TYPE_SCL = 4,           // SCL series
  ...
} LidarTypeID;
```

**ÖNEMLİ BULGU:** G2, `TYPE_TRIANGLE (1)` içinde listeleniyor! `TYPE_SCL (4)` değil!

---

### 3. GS Test Örneği Analizi

**Kaynak:** `src/YDLidar-SDK/examples/gs_test2.cpp`

GS serisi için kullanılan parametreler:
- `lidar_type: TYPE_GS (3)`
- `sample_rate: 4` (isSingleChannel ? 3 : 4)
- `frequency: 28.0` (çok yüksek!)
- `intensity: true`
- `intensity_bit: 8`
- `support_motor_dtr: true`
- `fixed_resolution: false`

**NOT:** GS serisi G2'den farklı! G2 için Dataset.md'deki değerler kullanılmalı.

---

### 4. UDEV Kuralları

**Kaynak:** `src/YDLidar-SDK/doc/howto/how_to_create_a_udev_rules.md`

**Önerilen UDEV kuralı formatı:**
```bash
SUBSYSTEM=="tty", KERNELS=="1-1:1.0", SYMLINK+="ydlidar", MODE="0666", GROUP:="dialout"
```

**Mevcut kuralımız:**
```bash
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0001", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"
```

**Durum:** ✅ UDEV kuralı doğru görünüyor (idVendor/idProduct/serial kullanıyoruz)

---

## 🚨 TESPİT EDİLEN HATALAR

### Hata 1: Sample Rate
- **Mevcut:** `sample_rate: 9`
- **Doğru:** `sample_rate: 5` (Dataset.md)
- **Etki:** Scan modu başlatılamıyor olabilir

### Hata 2: Intensity
- **Mevcut:** `intensity: false`
- **Doğru:** `intensity: true` (Dataset.md)
- **Etki:** Intensity verisi alınamıyor

### Hata 3: Intensity Bit
- **Mevcut:** Yok (kullanılmıyor)
- **Doğru:** `intensity_bit: 8` (Dataset.md)
- **Etki:** Intensity bit sayısı yanlış

### Hata 4: Range
- **Mevcut:** `range_min: 0.1`, `range_max: 12.0`
- **Doğru:** `range_min: 0.28`, `range_max: 16.0` (Dataset.md)
- **Etki:** Range filtreleme yanlış olabilir

### Hata 5: Lidar Type
- **Mevcut:** `lidar_type: 4` (TYPE_SCL)
- **Doğru:** `lidar_type: 1` (TYPE_TRIANGLE - enum'da G2 burada)
- **Etki:** Yanlış protokol kullanılıyor olabilir

---

## ✅ DÜZELTİLEN PARAMETRELER

### Config Dosyası: `ydlidar_g2.yaml`

```yaml
ydlidar_ros2_driver_node:
  ros__parameters:
    port: /dev/ydlidar_g2
    frame_id: laser_frame
    baudrate: 230400       # ✅ Dataset.md: G2 için 230400
    lidar_type: 1          # ✅ TYPE_TRIANGLE (enum'da G2 burada)
    device_type: 0         # ✅ Serial
    sample_rate: 5          # ✅ Dataset.md: G2 için 5 (9 değil!)
    abnormal_check_count: 4
    fixed_resolution: true
    reversion: false
    inverted: false
    auto_reconnect: true
    isSingleChannel: false  # ✅ Dataset.md: G2 için false
    intensity: true         # ✅ Dataset.md: G2 için true(8)
    intensity_bit: 8       # ✅ Dataset.md: G2 için 8 (YENİ EKLENDİ)
    support_motor_dtr: true
    angle_max: 180.0
    angle_min: -180.0
    range_max: 16.0        # ✅ Dataset.md: G2 için 16.0 (12.0 değil!)
    range_min: 0.28        # ✅ Dataset.md: G2 için 0.28 (0.1 değil!)
    frequency: 10.0        # ✅ Dataset.md: G2 için 5~12 Hz
    invalid_range_is_inf: false
```

---

## 🔧 KURULUM GEREKSİNİMLERİ

### 1. UDEV Kuralları ✅
- Mevcut: `/etc/udev/rules.d/99-ydlidar.rules`
- Format: idVendor/idProduct/serial kullanıyor
- Durum: ✅ Doğru görünüyor

### 2. Dialout Grubu ✅
- Kullanıcı dialout grubunda
- Durum: ✅ Tamam

### 3. Port İzinleri ✅
- MODE="0666" ayarlanmış
- Durum: ✅ Tamam

### 4. SDK Kurulumu ✅
- SDK build edilmiş ve install edilmiş
- Library path: `/usr/local/lib/`
- `ldconfig` çalıştırılmış
- Durum: ✅ Tamam

---

## 📊 TEST SONUÇLARI ANALİZİ

### Type 1 (TYPE_TRIANGLE)
- Health code: -1 ❌
- Baseplate info: Fail ❌
- Scan mode: Failed ❌

### Type 3 (TYPE_GS)
- Health code: ✅ "Lidar running correctly! The health status good"
- Baseplate info: Fail ❌
- Scan mode: Failed ❌

**ÖNEMLİ:** Type 3'te health status "good" görünüyor ama scan mode yine başlamıyor!

---

## 🎯 ÖNERİLEN ÇÖZÜM

### 1. Parametreleri Düzelt (YAPILDI ✅)
- `lidar_type: 1` (TYPE_TRIANGLE)
- `sample_rate: 5` (9 değil!)
- `intensity: true`
- `intensity_bit: 8`
- `range_min: 0.28`
- `range_max: 16.0`

### 2. Test Programını Güncelle (YAPILDI ✅)
- `test_g2_simple.cpp` güncellendi
- Yeni parametrelerle derlendi

### 3. Config Dosyasını Güncelle (YAPILDI ✅)
- `ydlidar_g2.yaml` güncellendi
- Paket rebuild edildi

### 4. Test Et
```bash
cd ~/px4_lidar_slam_ws
bash test_ydlidar_type.sh
```

Veya direkt:
```bash
cd ~/px4_lidar_slam_ws/src/YDLidar-SDK
./test_g2_simple /dev/ydlidar_g2 230400 1
```

---

## ⚠️ EĞER HALA ÇALIŞMAZSA

### Hardware Kontrolü
1. **Güç:** Lidar'a 4.8~5.2V gidiyor mu? (LED yanıyor mu?)
2. **Kablo:** USB kablosu sağlam mı? Farklı kablo deneyin
3. **USB Port:** Farklı USB portu deneyin
4. **Firmware:** Lidar firmware versiyonu uyumlu mu?

### Alternatif Test
```bash
# Port'u direkt test et
cat /dev/ydlidar_g2 | hexdump -C | head -20

# Eğer veri geliyorsa, port çalışıyor demektir
```

---

## 📚 KAYNAKLAR

1. **Dataset.md:** `src/YDLidar-SDK/doc/Dataset.md` - Resmi parametreler
2. **Enum:** `src/YDLidar-SDK/core/common/ydlidar_def.h` - Lidar type enum
3. **GS Test:** `src/YDLidar-SDK/examples/gs_test2.cpp` - GS serisi örneği
4. **UDEV:** `src/YDLidar-SDK/doc/howto/how_to_create_a_udev_rules.md` - UDEV kuralları

---

**Rapor Tarihi:** 2025-12-17  
**Hazırlayan:** AI Assistant  
**Durum:** Parametreler düzeltildi, test edilmeyi bekliyor

