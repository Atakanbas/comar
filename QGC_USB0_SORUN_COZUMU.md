# 🔧 QGC USB0 Sorunu - Çözüm

**Tarih:** 2025-12-25  
**Sorun:** QGC `/dev/ttyUSB0` kullanıyor (YDLIDAR ile çakışıyor)

---

## 🔍 SORUN ANALİZİ

### Neden QGC USB0 Kullanıyor?

**Olası Nedenler:**

1. **QGC Auto-Connect:**
   - QGC otomatik olarak tüm serial portları tarıyor
   - `/dev/ttyUSB0` bulunca otomatik bağlanıyor
   - Bu, TELEM2 portunu taramasından kaynaklanabilir

2. **QGC'de Eski Bağlantı Ayarı:**
   - QGC'de `/dev/ttyUSB0` için eski bir bağlantı ayarı var
   - QGC bu ayarı hatırlıyor ve otomatik bağlanıyor

3. **MAV_1_CONFIG Yanlış:**
   - `MAV_1_CONFIG != 0` ise TELEM2'de MAVLink açık
   - QGC TELEM2'yi MAVLink portu olarak görüyor
   - QGC TELEM2'ye bağlanmaya çalışıyor

4. **QGC Comm Links Ayarları:**
   - QGC → Settings → Comm Links'te `/dev/ttyUSB0` tanımlı
   - QGC bu bağlantıyı otomatik açıyor

---

## ✅ ÇÖZÜMLER

### Çözüm 1: QGC Comm Links Ayarları (Öncelikli)

**QGC → Settings → Comm Links:**

1. **Tüm bağlantıları kontrol et:**
   - Comm Links listesini aç
   - `/dev/ttyUSB0` veya `/dev/ttyUSB1` bağlantısı var mı?

2. **ttyUSB* bağlantılarını KALDIR:**
   - `/dev/ttyUSB0` bağlantısını bul
   - **Remove** veya **Delete** et
   - `/dev/ttyUSB1` bağlantısı varsa onu da kaldır

3. **Sadece USB bağlantısı bırak:**
   - `/dev/ttyACM2` (veya `/dev/ttyACM0`, `/dev/ttyACM1`) bağlantısını aktif tut
   - Diğer tüm bağlantıları kaldır

---

### Çözüm 2: MAV_1_CONFIG Kontrolü

**QGC → Parameters → Search: `MAV_1_CONFIG`**

1. **Değer kontrolü:**
   - `MAV_1_CONFIG = 0` olmalı (TELEM2'de MAVLink kapalı)
   - Eğer `0` değilse: `0` yap

2. **Apply ve Reboot:**
   - **Apply** butonuna tıkla
   - PX4'ü **reboot** et

**Neden:** `MAV_1_CONFIG != 0` ise QGC TELEM2'yi MAVLink portu olarak görüyor ve bağlanmaya çalışıyor.

---

### Çözüm 3: QGC Auto-Connect Ayarları

**QGC → Settings → Comm Links:**

1. **Auto Connect:**
   - Açık olabilir (tüm portları tarıyor)
   - Sadece USB portlarını (`/dev/ttyACM*`) taramalı
   - `/dev/ttyUSB*` portlarını taramamalı

2. **Manuel Bağlantı:**
   - Auto Connect'i kapat
   - Sadece `/dev/ttyACM2` bağlantısını manuel aç

---

### Çözüm 4: QGC'yi Yeniden Başlat

**QGC'yi temiz başlat:**

1. **QGC'yi kapat:**
   ```bash
   pkill -f QGroundControl
   ```

2. **QGC'yi aç:**
   - QGC'yi yeniden başlat
   - Settings → Comm Links'i kontrol et
   - Sadece USB (`/dev/ttyACM*`) bağlantısı seç

---

## 🧪 KONTROL

### Port Kullanımı Kontrolü:
```bash
# QGC hangi portları kullanıyor?
lsof /dev/ttyACM* /dev/ttyUSB* 2>&1 | grep -E "QGround|qground"
```

**Beklenen:**
- QGC sadece `/dev/ttyACM*` kullanmalı ✅
- QGC `/dev/ttyUSB*` kullanmamalı ❌

---

## 📋 CHECKLIST

- [ ] **QGC → Settings → Comm Links:**
  - [ ] `/dev/ttyUSB0` bağlantısını kaldır
  - [ ] `/dev/ttyUSB1` bağlantısını kaldır
  - [ ] Sadece `/dev/ttyACM*` bağlantısı bırak

- [ ] **QGC → Parameters:**
  - [ ] `MAV_1_CONFIG = 0` (TELEM2'de MAVLink kapalı)
  - [ ] PX4'ü reboot et

- [ ] **QGC → Settings → Comm Links:**
  - [ ] Auto Connect: Sadece USB portlarını taramalı
  - [ ] Veya Auto Connect'i kapat, manuel bağlan

- [ ] **QGC'yi yeniden başlat:**
  - [ ] QGC'yi kapat
  - [ ] QGC'yi aç
  - [ ] Port kullanımını kontrol et

---

## ⚠️ ÖNEMLİ NOTLAR

1. **QGC ttyUSB* kullanmamalı:**
   - `/dev/ttyUSB0` → YDLIDAR için
   - `/dev/ttyUSB1` → PX4 TELEM2 için

2. **QGC sadece ttyACM* kullanmalı:**
   - `/dev/ttyACM0`, `/dev/ttyACM1`, `/dev/ttyACM2`, vb.
   - Bunlar Pixhawk'ın USB portları

3. **MAV_1_CONFIG = 0:**
   - TELEM2'de MAVLink kapalı
   - QGC TELEM2'ye bağlanmaya çalışmaz

---

## 🎯 SONUÇ

**QGC `/dev/ttyUSB0` kullanıyorsa → ÇAKIŞMA VAR!** ❌

**Çözüm:**
1. QGC → Settings → Comm Links → `/dev/ttyUSB0` bağlantısını kaldır
2. QGC → Parameters → `MAV_1_CONFIG = 0`
3. QGC'yi yeniden başlat

---

**Son Güncelleme:** 2025-12-25  
**Durum:** QGC USB0 sorunu çözüm rehberi hazır

