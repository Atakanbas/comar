# ✅ QGC ttyACM Portları - Sorun Yok!

**Tarih:** 2025-12-25  
**Soru:** QGC `/dev/ttyACM2` kullanıyorsa sorun olur mu?

---

## ✅ CEVAP: SORUN YOK!

### Port Tipleri

#### ttyACM* Portları (Pixhawk USB)
- **Kullanım:** Pixhawk'ın USB portları
- **Örnekler:** `/dev/ttyACM0`, `/dev/ttyACM1`, `/dev/ttyACM2`, vb.
- **QGC:** Bu portlardan **herhangi birini** kullanabilir ✅
- **Bizim Sistem:** Bu portları **kullanmıyoruz** ✅
- **Çakışma:** **YOK!** ✅

#### ttyUSB* Portları (USB-Serial Adaptörleri)
- **Kullanım:** USB-Serial adaptörleri (TTL, CP2102, PL2303, vb.)
- **Örnekler:** `/dev/ttyUSB0`, `/dev/ttyUSB1`, vb.
- **YDLIDAR:** `/dev/ttyUSB1` (CP2102 adaptörü)
- **PX4 TELEM2:** `/dev/ttyUSB0` (PL2303 TTL adaptörü)
- **QGC:** Bu portları **KULLANMAMALI** ❌
- **Çakışma:** **VAR!** ❌ (QGC ttyUSB* kullanırsa)

---

## 🔍 PORT EŞLEMESİ

### Doğru Durum:
```
QGC:        /dev/ttyACM0, /dev/ttyACM1, /dev/ttyACM2, vb. ✅
YDLIDAR:    /dev/ttyUSB1 (CP2102)                        ✅
PX4 TELEM2: /dev/ttyUSB0 (PL2303 TTL)                    ✅
```

**Çakışma YOK!** ✅

---

### Yanlış Durum:
```
QGC:        /dev/ttyUSB0 veya /dev/ttyUSB1  ❌
YDLIDAR:    /dev/ttyUSB1                   ✅
PX4 TELEM2: /dev/ttyUSB0                   ✅
```

**Çakışma VAR!** ❌ (QGC yanlış port kullanıyor)

---

## ✅ KONTROL

### QGC Port Kontrolü:
```bash
# QGC hangi portu kullanıyor?
lsof /dev/ttyACM* /dev/ttyUSB* 2>&1 | grep -E "QGround|qground"
```

**Beklenen:**
- QGC sadece `/dev/ttyACM*` kullanmalı ✅
- QGC `/dev/ttyUSB*` kullanmamalı ❌

---

## 📋 ÖZET

### QGC ttyACM2 Kullanıyorsa:
- ✅ **SORUN YOK!**
- ✅ QGC doğru portu kullanıyor
- ✅ Bizim sistemimizle çakışma yok

### QGC ttyUSB* Kullanıyorsa:
- ❌ **SORUN VAR!**
- ❌ QGC yanlış portu kullanıyor
- ❌ YDLIDAR veya PX4 TELEM2 ile çakışma var

---

## 🎯 SONUÇ

**QGC `/dev/ttyACM2` kullanıyorsa → SORUN YOK!** ✅

QGC'nin hangi `/dev/ttyACM*` portunu kullandığı önemli değil:
- `/dev/ttyACM0` ✅
- `/dev/ttyACM1` ✅
- `/dev/ttyACM2` ✅
- `/dev/ttyACM3` ✅
- vb.

**Önemli olan:** QGC'nin `/dev/ttyUSB*` portlarını kullanmaması!

---

**Son Güncelleme:** 2025-12-25  
**Durum:** QGC ttyACM* portları sorun değil ✅

