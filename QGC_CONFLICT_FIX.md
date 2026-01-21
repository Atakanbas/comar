# 🔧 QGC HARİTALAMA ÇAKIŞMASI ÇÖZÜMÜ

## 🔍 Sorun Analizi

**Problem:** QGroundControl açılınca haritalama işlemine balta vuruyor.

**Olası Nedenler:**
1. **PX4 kaynak kullanımı:** QGC PX4'ten sürekli veri çekiyor → MicroXRCEAgent veri alamıyor
2. **MAVLink çakışması:** QGC MAVLink kullanıyor, MicroXRCEAgent uXRCE-DDS kullanıyor
3. **CPU/RAM kullanımı:** QGC GUI uygulaması sistem kaynaklarını tüketiyor
4. **PX4 parametre değişikliği:** QGC açıkken parametreleri değiştiriyorsa bağlantı bozulabilir
5. **Port çakışması:** QGC yanlışlıkla TELEM2'ye bağlanmaya çalışıyorsa çakışma olur

---

## ✅ Çözümler

### 1. QGC Bağlantı Ayarları (Öncelikli)

**QGC'de TELEM2'yi kapat:**
1. QGC → **Parameters** → **Search:** `MAV_1_CONFIG`
2. **Değer:** `0` (Disable) - TELEM2'de MAVLink kapalı olmalı
3. **Apply** → **Reboot PX4**

**QGC'de sadece USB kullan:**
- QGC **sadece** `/dev/ttyACM0` (Pixhawk USB) üzerinden bağlanmalı
- TELEM2 portunu QGC'de **devre dışı bırak**

**Kontrol:**
```bash
# QGC açıkken port kullanımını kontrol et
lsof /dev/ttyACM0 /dev/px4_telem2 2>&1

# QGC sadece ttyACM0 kullanmalı, px4_telem2 kullanmamalı
```

---

### 2. QGC Veri Hızını Düşür

**QGC → Settings → Comm Links:**
- **Data Rate:** Düşük (örn. 57600 veya 115200)
- **Heartbeat Rate:** Düşük (örn. 1 Hz)

**Neden:** QGC çok fazla veri çekerse PX4 kaynaklarını tüketir, MicroXRCEAgent veri alamaz.

---

### 3. QGC'yi Haritalama Sırasında Kapat

**En basit çözüm:**
- Haritalama yaparken QGC'yi kapat
- Haritalama bittikten sonra QGC'yi aç

**Alternatif:** QGC'yi arka planda çalıştır (daha az kaynak kullanır)

---

### 4. PX4 Parametrelerini Sabitle

**QGC açıkken parametreleri değiştirme:**
- Haritalama sırasında QGC'de parametre değiştirme
- Parametreleri önceden ayarla, sonra haritalama yap

**Kritik parametreler:**
- `UXRCE_DDS_CFG = 102` (TELEM2)
- `SER_TEL2_BAUD = 921600`
- `MAV_1_CONFIG = 0` (TELEM2'de MAVLink kapalı)

---

### 5. MicroXRCEAgent Önceliği Artır

**Script'e ekle:**
```bash
# MicroXRCEAgent'ı yüksek öncelikle başlat
sudo nice -n -10 MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
```

**Neden:** MicroXRCEAgent'a daha fazla CPU önceliği verir, QGC'den daha önce veri alır.

---

## 🧪 Test Senaryoları

### Test 1: QGC Kapalı
```bash
# QGC'yi kapat
pkill -f QGroundControl

# Haritalama başlat
bash baslat_sistem.sh

# IMU verisi kontrol et
ros2 topic hz /imu/data_cov
```

**Beklenen:** IMU verisi düzgün gelmeli (≥50 Hz)

### Test 2: QGC Açık (USB)
```bash
# QGC'yi aç (sadece USB bağlantısı)
# Haritalama başlat
bash baslat_sistem.sh

# IMU verisi kontrol et
ros2 topic hz /imu/data_cov
```

**Beklenen:** IMU verisi gelmeli ama daha düşük Hz olabilir

### Test 3: QGC Açık (TELEM2)
```bash
# QGC'yi aç (TELEM2 bağlantısı)
# Haritalama başlat
bash baslat_sistem.sh

# IMU verisi kontrol et
ros2 topic hz /imu/data_cov
```

**Beklenen:** IMU verisi gelmeyebilir veya çok düşük Hz (ÇAKIŞMA!)

---

## 📋 Hızlı Çözüm Checklist

- [ ] QGC'de `MAV_1_CONFIG = 0` (TELEM2'de MAVLink kapalı)
- [ ] QGC sadece USB (`/dev/ttyACM0`) kullanıyor
- [ ] QGC veri hızı düşük (57600 veya 115200)
- [ ] Haritalama sırasında QGC'yi kapat (veya arka planda çalıştır)
- [ ] PX4 parametreleri önceden ayarlanmış
- [ ] MicroXRCEAgent yüksek öncelikle çalışıyor

---

## 🎯 Önerilen Çözüm

**En pratik çözüm:**
1. QGC'yi haritalama sırasında kapat
2. Haritalama bittikten sonra QGC'yi aç
3. VEYA QGC'yi sadece USB üzerinden bağla, TELEM2'yi kullanma

**Kalıcı çözüm:**
1. QGC'de `MAV_1_CONFIG = 0` ayarla
2. QGC veri hızını düşür
3. MicroXRCEAgent'a yüksek öncelik ver

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Port çakışması yok:** QGC `/dev/ttyACM0`, MicroXRCEAgent `/dev/px4_telem2` kullanıyor
2. **Ama kaynak çakışması var:** QGC PX4'ten veri çekerken MicroXRCEAgent veri alamayabilir
3. **Çözüm:** QGC'yi haritalama sırasında kapat veya veri hızını düşür

---

## 📝 Sonuç

QGC haritalamaya balta vuruyor çünkü:
- PX4 kaynaklarını tüketiyor
- MicroXRCEAgent veri alamıyor
- IMU verisi gelmiyor veya düşük Hz

**Çözüm:** QGC'yi haritalama sırasında kapat veya QGC ayarlarını optimize et.




