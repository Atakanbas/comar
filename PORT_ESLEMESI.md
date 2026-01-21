# 📋 PORT EŞLEMESİ DOKÜMANTASYONU

**Tarih:** 2025-12-17  
**Doğrulama:** dmesg çıktısı ile doğrulandı

---

## 🔌 USB CİHAZLARI VE PORT EŞLEMESİ

### 1. Pixhawk 6X USB (QGC Portu)
- **Port:** `/dev/ttyACM0`
- **UDEV Symlink:** Yok (QGC direkt ttyACM0 kullanıyor)
- **idVendor:** `3185`
- **idProduct:** `0035`
- **Product:** `PX4 FMU v6X.x`
- **Manufacturer:** `Auterion`
- **SerialNumber:** `0`
- **Kullanım:** QGroundControl bağlantısı

**dmesg çıktısı:**
```
usb 1-3.1: New USB device found, idVendor=3185, idProduct=0035
usb 1-3.1: Product: PX4 FMU v6X.x
usb 1-3.1: Manufacturer: Auterion
cdc_acm 1-3.1:1.0: ttyACM0: USB ACM device
```

---

### 2. YDLIDAR G2
- **Port:** `/dev/ttyUSB1`
- **UDEV Symlink:** `/dev/ydlidar_g2` → `/dev/ttyUSB1` ✅
- **idVendor:** `10c4`
- **idProduct:** `ea60`
- **SerialNumber:** `0001`
- **Product:** `CP2102 USB to UART Bridge Controller`
- **Manufacturer:** `Silicon Labs`
- **Kullanım:** YDLIDAR G2 LiDAR sensörü
- **Baudrate:** 230400
- **Sök-Tak Sırası:** İKİNCİ (Lidar sonra takıldı)
- **⚠️ KRİTİK:** Bu ayarlar çalışıyor - DEĞİŞTİRİLMEYECEK!

**dmesg çıktısı:**
```
usb 1-3.3: New USB device found, idVendor=10c4, idProduct=ea60
usb 1-3.3: Product: CP2102 USB to UART Bridge Controller
usb 1-3.3: Manufacturer: Silicon Labs
usb 1-3.3: SerialNumber: 0001
cp210x 1-3.3:1.0: cp210x converter now attached to ttyUSB1
```

**UDEV Kuralı:**
```bash
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0001", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"
```

**Config Dosyası:** `src/enelsis_bringup/config/ydlidar_g2.yaml`
- Port: `/dev/ydlidar_g2` (SABİT - değiştirilmeyecek!)

---

### 3. Pixhawk TELEM2 (uXRCE-DDS) - TTL Adaptörü
- **Port:** `/dev/ttyUSB0`
- **UDEV Symlink:** `/dev/px4_telem2` → `/dev/ttyUSB0` ✅
- **idVendor:** `067b`
- **idProduct:** `2303`
- **Product:** `USB-Serial Controller`
- **Manufacturer:** `Prolific Technology Inc.`
- **Kullanım:** Pixhawk TELEM2 portu üzerinden uXRCE-DDS iletişimi (MicroXRCEAgent)
- **Baudrate:** 921600
- **Sök-Tak Sırası:** İLK (TTL adaptörü önce takıldı)

**dmesg çıktısı:**
```
usb 1-2: New USB device found, idVendor=067b, idProduct=2303
usb 1-2: Product: USB-Serial Controller
usb 1-2: Manufacturer: Prolific Technology Inc.
pl2303 1-2:1.0: pl2303 converter detected
usb 1-2: pl2303 converter now attached to ttyUSB0
```

**UDEV Kuralı:**
```bash
SUBSYSTEM=="tty", ATTRS{idVendor}=="067b", ATTRS{idProduct}=="2303", SYMLINK+="px4_telem2", MODE="0666", GROUP="dialout"
```

**MicroXRCEAgent Komutu:**
```bash
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
```

---

## ✅ DOĞRULAMA

```bash
# UDEV symlink'leri kontrol et
ls -la /dev/ydlidar_g2 /dev/px4_telem2

# Çıktı:
# lrwxrwxrwx 1 root root 7 Ara 17 12:38 /dev/ydlidar_g2 -> ttyUSB1
# lrwxrwxrwx 1 root root 7 Ara 17 10:56 /dev/px4_telem2 -> ttyUSB0
```

---

## 📝 ÖNEMLİ NOTLAR

1. **QGC Portu:** QGroundControl `/dev/ttyACM0` kullanıyor (Pixhawk USB). Bu port MicroXRCEAgent veya YDLIDAR tarafından kullanılmıyor, çakışma yok.

2. **YDLIDAR Portu:** `/dev/ydlidar_g2` (symlink) → `/dev/ttyUSB1` (fiziksel port)
   - ⚠️ **KRİTİK:** Lidar ayarları çalışıyor - PORT VE AYARLAR DEĞİŞTİRİLMEYECEK!
   - Config: `ydlidar_g2.yaml` - Port sabit: `/dev/ydlidar_g2`

3. **PX4 TELEM2 Portu:** `/dev/px4_telem2` (symlink) → `/dev/ttyUSB0` (fiziksel port)
   - MicroXRCEAgent bu portu kullanıyor: `--dev /dev/px4_telem2 -b 921600`
   - Sök-Tak sırası: İLK (TTL adaptörü önce takıldı)

4. **Port Çakışması:** Yok ✅
   - QGC: `/dev/ttyACM0` (Pixhawk USB)
   - YDLIDAR: `/dev/ttyUSB1` (CP2102) → `/dev/ydlidar_g2`
   - PX4 TELEM2: `/dev/ttyUSB0` (PL2303) → `/dev/px4_telem2`

5. **Sök-Tak Sırası (Önemli!):**
   - **İLK:** TTL adaptörü (PX4 TELEM2) → `/dev/ttyUSB0` → `/dev/px4_telem2`
   - **İKİNCİ:** YDLIDAR G2 → `/dev/ttyUSB1` → `/dev/ydlidar_g2`

---

## 🔧 UDEV KURALLARI YENİDEN OLUŞTURMA

Eğer port eşlemesi değişirse:

```bash
cd ~/px4_lidar_slam_ws
bash udev_olustur_manuel.sh
```

Script, bağlı cihazları otomatik tespit eder ve UDEV kuralları oluşturur.

---

**Son Güncelleme:** 2025-12-17  
**Doğrulayan:** dmesg çıktısı

