# 🔧 PORT ÇAKIŞMASI ÇÖZÜMÜ

**Tarih:** 2025-12-25  
**Sorun:** QGC ve YDLIDAR aynı portu kullanıyor!

---

## 🔍 SORUN TESPİTİ

### Mevcut Durum:
```
/dev/ydlidar_g2 → /dev/ttyUSB0  ❌
QGC → /dev/ttyUSB0              ❌ (YANLIŞ!)
```

**Sorun:** QGC yanlışlıkla LiDAR portunu kullanıyor!

---

## ✅ DOĞRU PORT EŞLEMESİ

### Beklenen:
```
YDLIDAR: /dev/ydlidar_g2 → /dev/ttyUSB1  ✅
QGC:     /dev/ttyACM0 (Pixhawk USB)     ✅
PX4:     /dev/px4_telem2 → /dev/ttyUSB0 (TTL) ✅
```

---

## 🔧 ÇÖZÜM

### 1. QGC Bağlantı Ayarları

**QGC → Settings → Comm Links:**

1. **Sadece USB kullan:**
   - QGC **sadece** `/dev/ttyACM0` (Pixhawk USB) üzerinden bağlanmalı
   - `/dev/ttyUSB0` veya `/dev/ttyUSB1` kullanmamalı

2. **Auto Connect:** Açık (yeniden bağlanma için)

3. **Data Rate:** 57600 (düşük)

---

### 2. Port Eşlemesi Kontrolü

**Kontrol:**
```bash
# YDLIDAR portu
ls -la /dev/ydlidar_g2
# Beklenen: /dev/ydlidar_g2 -> ttyUSB1

# PX4 portu
ls -la /dev/px4_telem2
# Beklenen: /dev/px4_telem2 -> ttyUSB0

# Port kullanımı
lsof /dev/ydlidar_g2 /dev/px4_telem2 /dev/ttyACM0
```

**Beklenen:**
- YDLIDAR: `/dev/ydlidar_g2` → `/dev/ttyUSB1`
- PX4: `/dev/px4_telem2` → `/dev/ttyUSB0`
- QGC: `/dev/ttyACM0` (sadece)

---

### 3. UDEV Kuralları

**Eğer port eşlemesi yanlışsa:**

```bash
# UDEV kurallarını kontrol et
cat /etc/udev/rules.d/*ydlidar* /etc/udev/rules.d/*px4*

# YDLIDAR için:
# SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0001", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"

# PX4 için:
# SUBSYSTEM=="tty", ATTRS{idVendor}=="067b", ATTRS{idProduct}=="2303", SYMLINK+="px4_telem2", MODE="0666", GROUP="dialout"
```

**UDEV kurallarını yeniden yükle:**
```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

**Cihazları yeniden tak:**
- LiDAR'ı çıkar-tak
- TTL adaptörünü çıkar-tak
- Port'ları kontrol et: `ls -la /dev/ydlidar_g2 /dev/px4_telem2`

---

## 🧪 TEST

### Test 1: Port Kontrolü
```bash
# Port eşlemesi
ls -la /dev/ydlidar_g2 /dev/px4_telem2

# Port kullanımı
lsof /dev/ydlidar_g2 /dev/px4_telem2 /dev/ttyACM0
```

**Beklenen:**
- YDLIDAR: `/dev/ttyUSB1`
- PX4: `/dev/ttyUSB0`
- QGC: `/dev/ttyACM0` (sadece)

---

### Test 2: QGC Bağlantısı
```bash
# QGC'yi aç
# QGC → Settings → Comm Links
# Sadece USB bağlantısı seçilmeli (/dev/ttyACM0)
# ttyUSB0 veya ttyUSB1 seçilmemeli
```

---

## ⚠️ ÖNEMLİ NOTLAR

1. **QGC sadece USB kullanmalı:** `/dev/ttyACM0` (Pixhawk USB)
2. **QGC ttyUSB portlarını kullanmamalı:** `/dev/ttyUSB0` veya `/dev/ttyUSB1`
3. **Port eşlemesi:**
   - YDLIDAR: `/dev/ttyUSB1`
   - PX4: `/dev/ttyUSB0`
   - QGC: `/dev/ttyACM0`

---

**Son Güncelleme:** 2025-12-25  
**Durum:** Port çakışması tespit edildi, çözüm rehberi hazır

