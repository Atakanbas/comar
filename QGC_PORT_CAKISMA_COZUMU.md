# ⚠️ QGC PORT ÇAKIŞMASI - ÇÖZÜM

**Tarih:** 2025-12-25  
**Sorun:** QGC hem `/dev/ttyACM2` hem de `/dev/ttyUSB0` kullanıyor!

---

## 🔍 SORUN TESPİTİ

### Mevcut Durum:
```
QGC:        /dev/ttyACM2 ✅ (doğru - sorun yok)
QGC:        /dev/ttyUSB0 ❌ (YANLIŞ - YDLIDAR ile çakışıyor!)
YDLIDAR:    /dev/ttyUSB0 ❌ (QGC ile çakışıyor!)
```

**Sorun:** QGC yanlışlıkla YDLIDAR'ın portunu (`/dev/ttyUSB0`) kullanıyor!

---

## ✅ ÇÖZÜM

### QGC → Settings → Comm Links

1. **Tüm bağlantıları kontrol et:**
   - QGC birden fazla bağlantı açmış olabilir
   - Her bağlantıyı kontrol et

2. **ttyUSB0 bağlantısını KAPAT:**
   - `/dev/ttyUSB0` bağlantısını bul
   - **Disconnect** veya **Remove** et
   - Bu port YDLIDAR için ayrılmış!

3. **Sadece ttyACM2 kullan:**
   - `/dev/ttyACM2` bağlantısını **aktif** tut
   - Bu Pixhawk'ın USB portu (doğru)

---

## 📋 DOĞRU PORT EŞLEMESİ

### Beklenen:
```
QGC:        /dev/ttyACM2 ✅ (sadece bu)
YDLIDAR:    /dev/ttyUSB0 ✅
PX4 TELEM2: /dev/ttyUSB1 ✅
```

**Çakışma YOK!** ✅

---

## 🧪 KONTROL

### Port Kullanımı Kontrolü:
```bash
# QGC hangi portları kullanıyor?
lsof /dev/ttyACM* /dev/ttyUSB* 2>&1 | grep -E "QGround|qground"
```

**Beklenen:**
- QGC sadece `/dev/ttyACM2` kullanmalı ✅
- QGC `/dev/ttyUSB0` veya `/dev/ttyUSB1` kullanmamalı ❌

---

## ⚠️ ÖNEMLİ NOTLAR

1. **QGC ttyACM* kullanabilir:** `/dev/ttyACM0`, `/dev/ttyACM1`, `/dev/ttyACM2`, vb. ✅
2. **QGC ttyUSB* kullanmamalı:** `/dev/ttyUSB0`, `/dev/ttyUSB1` ❌
3. **ttyUSB* portları:**
   - `/dev/ttyUSB0` → YDLIDAR için
   - `/dev/ttyUSB1` → PX4 TELEM2 için

---

## 🎯 SONUÇ

**QGC `/dev/ttyACM2` kullanıyorsa → SORUN YOK!** ✅

**AMA QGC `/dev/ttyUSB0` da kullanıyorsa → ÇAKIŞMA VAR!** ❌

**Çözüm:** QGC'de `/dev/ttyUSB0` bağlantısını kapat, sadece `/dev/ttyACM2` kullan.

---

**Son Güncelleme:** 2025-12-25  
**Durum:** Port çakışması tespit edildi, çözüm rehberi hazır

