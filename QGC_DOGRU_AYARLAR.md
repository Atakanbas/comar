# ✅ QGC DOĞRU AYARLAR

**Tarih:** 2025-12-25  
**Durum:** Auto-connect kapalı, sadece Pixhawk USB bağlantısı

---

## ✅ DOĞRU QGC AYARLARI

### QGC → Settings → Comm Links

#### 1. Auto Connect
- **Durum:** KAPALI ✅
- **Neden:** Tüm portları taramasın, sadece manuel seçilen bağlantıyı kullansın

#### 2. Bağlantılar (Comm Links)

**Aktif Bağlantılar:**
- ✅ **Pixhawk USB:** `/dev/ttyACM2` (veya `/dev/ttyACM0`, `/dev/ttyACM1`, vb.)
  - **Type:** Serial
  - **Port:** `/dev/ttyACM2` (Pixhawk USB)
  - **Baudrate:** 57600 (düşük - kaynak tüketimini azaltmak için)

**Kaldırılması Gereken Bağlantılar:**
- ❌ `/dev/ttyUSB0` → **KALDIR** (YDLIDAR için)
- ❌ `/dev/ttyUSB1` → **KALDIR** (PX4 TELEM2 için)
- ❌ Diğer tüm `/dev/ttyUSB*` bağlantıları → **KALDIR**

---

## 📋 CHECKLIST

- [ ] **Auto Connect:** KAPALI ✅
- [ ] **Pixhawk USB bağlantısı:** Aktif (`/dev/ttyACM*`) ✅
- [ ] **ttyUSB0 bağlantısı:** YOK ❌
- [ ] **ttyUSB1 bağlantısı:** YOK ❌
- [ ] **Diğer ttyUSB* bağlantıları:** YOK ❌

---

## 🧪 KONTROL

### Port Kullanımı:
```bash
# QGC hangi portları kullanıyor?
lsof /dev/ttyACM* /dev/ttyUSB* 2>&1 | grep -E "QGround|qground"
```

**Beklenen:**
- QGC sadece `/dev/ttyACM*` kullanmalı ✅
- QGC `/dev/ttyUSB*` kullanmamalı ❌

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Auto Connect KAPALI:**
   - QGC otomatik port taraması yapmaz
   - Sadece manuel seçilen bağlantıyı kullanır

2. **Sadece Pixhawk USB:**
   - QGC sadece `/dev/ttyACM*` (Pixhawk USB) kullanmalı
   - `/dev/ttyUSB*` portlarını kullanmamalı

3. **Port Eşlemesi:**
   - QGC: `/dev/ttyACM*` (Pixhawk USB) ✅
   - YDLIDAR: `/dev/ttyUSB0` ✅
   - PX4 TELEM2: `/dev/ttyUSB1` ✅

---

## 🎯 SONUÇ

**Auto Connect KAPALI + Sadece Pixhawk USB = DOĞRU!** ✅

Bu ayarlarla:
- ✅ QGC sadece Pixhawk USB'ye bağlanır
- ✅ QGC ttyUSB* portlarını kullanmaz
- ✅ Port çakışması olmaz
- ✅ YDLIDAR ve PX4 TELEM2 çalışabilir

---

**Son Güncelleme:** 2025-12-25  
**Durum:** QGC doğru ayarlar rehberi hazır

