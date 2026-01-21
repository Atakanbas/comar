# 🔌 Port Bağlantıları ve QGC/PC Tarafı Detaylı Rehber

**Tarih:** 2025-12-23  
**Sistem:** PX4 + ROS2 + YDLIDAR G2 + MicroXRCE-DDS

---

## 📋 İÇİNDEKİLER

1. [Fiziksel Bağlantılar](#fiziksel-bağlantılar)
2. [QGC Tarafı (PX4 İçinde)](#qgc-tarafı-px4-içinde)
3. [PC Tarafı (Linux)](#pc-tarafı-linux)
4. [Port Eşlemesi](#port-eşlemesi)
5. [UDEV Kuralları](#udev-kuralları)
6. [Komutlar ve Kullanım](#komutlar-ve-kullanım)
7. [Sorun Giderme](#sorun-giderme)

---

## 🔌 FİZİKSEL BAĞLANTILAR

### 1. Pixhawk 6X USB (QGC Bağlantısı)

**Fiziksel:** Pixhawk USB portu → PC USB portu  
**Kablo:** USB-A to USB-C (veya Micro-USB, model'e göre)

**Kullanım:**
- QGroundControl bağlantısı
- Parametre ayarlama
- Firmware yükleme
- MAVLink Console erişimi

**Özellikler:**
- **Protokol:** USB CDC/ACM
- **Hız:** USB 2.0
- **Güç:** Pixhawk'a güç sağlar (USB'den)

---

### 2. Pixhawk TELEM2 (uXRCE-DDS Bağlantısı)

**Fiziksel:** Pixhawk TELEM2 portu → TTL-USB Adaptörü → PC USB portu  
**Kablo:** 4-pin TTL kablosu (GND, 5V, TX, RX)

**Kullanım:**
- MicroXRCE-DDS iletişimi
- PX4 → ROS2 veri köprüsü
- IMU, sensor, actuator verileri

**Özellikler:**
- **Protokol:** Serial (TTL)
- **Baudrate:** 921600
- **Voltaj:** 3.3V TTL
- **Pinout:**
  - GND → GND
  - 5V → 5V (opsiyonel, USB'den güç alıyorsa gerekmez)
  - TX → RX (adaptör tarafında)
  - RX → TX (adaptör tarafında)

**TTL-USB Adaptörü:**
- **Chipset:** PL2303 (Prolific Technology Inc.)
- **USB ID:** `067b:2303`
- **PC Port:** `/dev/ttyUSB2` (veya `/dev/ttyUSB0`)

---

### 3. YDLIDAR G2 (LiDAR Sensörü)

**Fiziksel:** YDLIDAR G2 → USB kablosu → PC USB portu  
**Kablo:** USB-A to USB-C (veya Micro-USB)

**Kullanım:**
- 2D LiDAR tarama
- SLAM için mesafe verisi
- RF2O odometry için scan verisi

**Özellikler:**
- **Protokol:** USB Serial (CP2102)
- **Baudrate:** 230400
- **USB ID:** `10c4:ea60` (Silicon Labs CP2102)
- **Serial Number:** `0001`
- **PC Port:** `/dev/ttyUSB1`

---

## 🖥️ QGC TARAFI (PX4 İÇİNDE)

### Port Yapısı

PX4 içinde (NuttX OS) port'lar şu şekilde eşleşir:

| PX4 Port | Linux Device (PX4 içinde) | Fiziksel Bağlantı | Kullanım |
|----------|---------------------------|-------------------|---------|
| **USB** | `/dev/ttyACM0` | Pixhawk USB portu | QGC bağlantısı |
| **TELEM1** | `/dev/ttyS1` | TELEM1 portu | Genellikle boş |
| **TELEM2** | `/dev/ttyS4` | TELEM2 portu | **uXRCE-DDS** |
| **GPS** | `/dev/ttyS0` | GPS portu | GPS (varsa) |

**Bizim Kullanım:**
- **TELEM2** → `/dev/ttyS4` → TTL-USB Adaptörü → PC `/dev/ttyUSB2`

**NOT:** Port numarası (`ttyS2`, `ttyS4` vb.) PX4 firmware versiyonuna ve konfigürasyonuna göre değişebilir. Doğru port'u bulmak için PX4 boot log'una bakın (`dmesg | grep ttyS` veya `dmesg | grep UXRCE-DDS`).

---

### uXRCE-DDS Client (PX4 Tarafı)

**Komut:** `uxrce_dds_client`

**Durum Kontrolü:**
```bash
# QGC → MAVLink Console → nsh
uxrce_dds_client status
```

**Beklenen Çıktı:**
```
INFO  [uxrce_dds_client] Running, connected  ✅
INFO  [uxrce_dds_client] Using transport:     serial  ✅
INFO  [uxrce_dds_client] timesync converged: true  ✅
uxrce_dds_client: cycle: XXX events  ✅ (0 değil!)
```

**Manuel Başlatma:**
```bash
# QGC → MAVLink Console → nsh
uxrce_dds_client stop
uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600
```

**Parametreler:**
- `-t serial` → SERIAL transport modu (MUTLAKA!)
- `-d /dev/ttyS4` → TELEM2 portu (PX4 içinde) - **Port numarası değişebilir!**
- `-b 921600` → Baudrate (MicroXRCEAgent ile aynı olmalı)

**Port Bulma:**
PX4 boot log'unda doğru port'u bulun:
```bash
# QGC → MAVLink Console → nsh
dmesg | grep UXRCE-DDS
# Çıktı: "Starting UXRCE-DDS Client on /dev/ttyS4"
```

**Otomatik Başlatma (Reboot Sonrası):**
PX4 parametreleri doğru ayarlanırsa, reboot sonrası otomatik başlar:
- `UXRCE_DDS_CFG = 102` (TELEM2)
- `SER_TEL2_BAUD = 921600`
- `MAV_1_CONFIG = 0`

---

### PX4 Parametreleri

**QGC → Parameters → Search:**

| Parametre | Değer | Açıklama |
|-----------|-------|----------|
| `UXRCE_DDS_CFG` | `102` | TELEM2 portunu kullan (101=TELEM1, 102=TELEM2) |
| `SER_TEL2_BAUD` | `921600` | TELEM2 baudrate (MicroXRCEAgent ile aynı) |
| `MAV_1_CONFIG` | `0` | MAVLink'i devre dışı bırak (TELEM2'de) |
| `UXRCE_DDS_DOM_ID` | `0` | DDS domain ID (varsayılan) |

**Parametreleri Ayarlama:**
1. QGC → Parameters
2. Arama kutusuna parametre adını yaz
3. Değeri değiştir
4. **PX4'ü REBOOT et** (değişikliklerin aktif olması için)

---

## 💻 PC TARAFI (LINUX)

### Port Yapısı

Linux'ta (PC tarafında) port'lar şu şekilde eşleşir:

| Fiziksel Cihaz | Linux Device | UDEV Symlink | Kullanım |
|----------------|--------------|--------------|----------|
| **Pixhawk USB** | `/dev/ttyACM0` | Yok | QGC bağlantısı |
| **TTL-USB Adaptörü** | `/dev/ttyUSB2` | `/dev/px4_telem2` | **MicroXRCEAgent** |
| **YDLIDAR G2** | `/dev/ttyUSB1` | `/dev/ydlidar_g2` | YDLIDAR driver |

**NOT:** Port numaraları (`ttyUSB0`, `ttyUSB1`, `ttyUSB2`) sök-tak sırasına göre değişebilir. Bu yüzden **UDEV symlink'leri kullanılır!**

---

### Port Kontrolü

**Mevcut Port'ları Listele:**
```bash
# Serial by-id (kalıcı isimler):
ls -l /dev/serial/by-id/

# Çıktı:
# lrwxrwxrwx 1 root root 13 ... usb-Auterion_PX4_FMU_v6X.x_0-if00 -> ../../ttyACM0
# lrwxrwxrwx 1 root root 13 ... usb-Prolific_Technology_Inc._USB-Serial_Controller-if00-port0 -> ../../ttyUSB2
# lrwxrwxrwx 1 root root 13 ... usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0 -> ../../ttyUSB1

# UDEV symlink'leri:
ls -la /dev/px4_telem2 /dev/ydlidar_g2

# Çıktı:
# lrwxrwxrwx 1 root root 7 ... /dev/px4_telem2 -> ttyUSB2
# lrwxrwxrwx 1 root root 7 ... /dev/ydlidar_g2 -> ttyUSB1

# Gerçek port'u bul:
readlink -f /dev/px4_telem2
# Çıktı: /dev/ttyUSB2
```

---

### MicroXRCEAgent (PC Tarafı)

**Komut:**
```bash
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

**Parametreler:**
- `serial` → SERIAL transport modu
- `--dev /dev/px4_telem2` → Port (UDEV symlink kullanılır)
- `-b 921600` → Baudrate (PX4 ile aynı olmalı)
- `-v 6` → Verbose level (debug için)

**NOT:** `--discovery` flag'i **SERIAL transport'ta desteklenmiyor**, kullanılmaz!

**Başlatma (Script ile):**
```bash
cd ~/px4_lidar_slam_ws
bash agent_hemen_baslat.sh
```

**Kontrol:**
```bash
# Agent çalışıyor mu?
ps aux | grep MicroXRCEAgent

# Port kullanımı:
sudo lsof /dev/ttyUSB2

# Agent log:
tail -f ~/px4_lidar_slam_ws/logs/microxrce_agent_*.log
```

---

### YDLIDAR Driver (PC Tarafı)

**ROS2 Node:** `ydlidar_ros2_driver_node`

**Config:** `src/enelsis_bringup/config/ydlidar_g2.yaml`
```yaml
ydlidar_ros2_driver_node:
  ros__parameters:
    port: /dev/ydlidar_g2  # UDEV symlink kullanılır
    frame_id: laser_frame
    baudrate: 230400
    # ...
```

**Topic:** `/scan` (sensor_msgs/msg/LaserScan)

---

## 🔗 PORT EŞLEMESİ

### Tam Eşleme Tablosu

| Fiziksel | PC (Linux) | UDEV Symlink | PX4 (NuttX) | Kullanım |
|----------|------------|--------------|-------------|---------|
| Pixhawk USB | `/dev/ttyACM0` | Yok | `/dev/ttyACM0` | QGC |
| TTL-USB Adaptörü | `/dev/ttyUSB2` | `/dev/px4_telem2` | `/dev/ttyS4` | uXRCE-DDS |
| YDLIDAR G2 | `/dev/ttyUSB1` | `/dev/ydlidar_g2` | - | LiDAR |

**Önemli:**
- PC tarafında **UDEV symlink'leri** kullanılır (port numaraları değişse bile)
- PX4 tarafında **port numarası değişebilir** (`/dev/ttyS2`, `/dev/ttyS4` vb.) - boot log'una bakın!
- Baudrate'ler **uyumlu** olmalı (her iki tarafta da 921600)

---

## 🔧 UDEV KURALLARI

### YDLIDAR G2 UDEV Kuralı

**Dosya:** `/etc/udev/rules.d/99-ydlidar-g2.rules`

**İçerik:**
```bash
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0001", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"
```

**Açıklama:**
- `idVendor="10c4"` → Silicon Labs
- `idProduct="ea60"` → CP2102 chipset
- `serial="0001"` → Serial number (cihaza özel)
- `SYMLINK+="ydlidar_g2"` → `/dev/ydlidar_g2` symlink'i oluştur
- `MODE="0666"` → Herkes okuyabilir/yazabilir
- `GROUP="dialout"` → dialout grubuna ekle

---

### PX4 TELEM2 UDEV Kuralı

**Dosya:** `/etc/udev/rules.d/99-px4-telem2.rules`

**İçerik:**
```bash
SUBSYSTEM=="tty", ATTRS{idVendor}=="067b", ATTRS{idProduct}=="2303", SYMLINK+="px4_telem2", MODE="0666", GROUP="dialout"
```

**Açıklama:**
- `idVendor="067b"` → Prolific Technology Inc.
- `idProduct="2303"` → PL2303 chipset
- `SYMLINK+="px4_telem2"` → `/dev/px4_telem2` symlink'i oluştur
- `MODE="0666"` → Herkes okuyabilir/yazabilir
- `GROUP="dialout"` → dialout grubuna ekle

---

### UDEV Kurallarını Uygulama

**1. Kural dosyalarını oluştur:**
```bash
sudo nano /etc/udev/rules.d/99-ydlidar-g2.rules
sudo nano /etc/udev/rules.d/99-px4-telem2.rules
```

**2. UDEV'i yeniden yükle:**
```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

**3. Cihazları çıkar-tak et** (symlink'lerin oluşması için)

**4. Kontrol et:**
```bash
ls -la /dev/ydlidar_g2 /dev/px4_telem2
readlink -f /dev/ydlidar_g2  # /dev/ttyUSB1 olmalı
readlink -f /dev/px4_telem2  # /dev/ttyUSB2 olmalı
```

**Otomatik Script:**
```bash
cd ~/px4_lidar_slam_ws
bash udev_olustur_manuel.sh
```

---

## 📝 KOMUTLAR VE KULLANIM

### QGC Tarafı Komutları

**MAVLink Console'a Erişim:**
1. QGC → **Analyze Tools** → **MAVLink Console**
2. Console'da: `nsh` yazın

**uXRCE-DDS Kontrolü:**
```bash
# Durum kontrolü
uxrce_dds_client status

# Durdur
uxrce_dds_client stop

# Port'u bul (boot log'undan)
dmesg | grep UXRCE-DDS
# Çıktı: "Starting UXRCE-DDS Client on /dev/ttyS4"

# Manuel başlat (SERIAL) - PORT NUMARASINI KONTROL EDİN!
uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600

# Parametre kontrolü
param show UXRCE_DDS_CFG      # 102 olmalı
param show SER_TEL2_BAUD     # 921600 olmalı
param show MAV_1_CONFIG      # 0 olmalı
```

---

### PC Tarafı Komutları

**Port Kontrolü:**
```bash
# Port'ları listele
ls -l /dev/serial/by-id/
ls -la /dev/px4_telem2 /dev/ydlidar_g2

# Gerçek port'u bul
readlink -f /dev/px4_telem2
readlink -f /dev/ydlidar_g2

# Port kullanımı
sudo lsof /dev/ttyUSB2
sudo fuser /dev/ttyUSB2
```

**MicroXRCEAgent:**
```bash
# Başlat
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6

# Durdur
sudo pkill -9 -f MicroXRCEAgent

# Kontrol
ps aux | grep MicroXRCEAgent
```

**ROS2 Topic Kontrolü:**
```bash
# PX4 topic'leri
ros2 topic list | grep fmu

# Örnek topic'ler:
# /fmu/out/vehicle_attitude
# /fmu/out/sensor_combined
# /fmu/out/vehicle_odometry
```

---

## 🔍 SORUN GİDERME

### Sorun 1: Port Bulunamıyor

**Belirtiler:**
```bash
ls: cannot access '/dev/px4_telem2': No such file or directory
```

**Çözüm:**
1. Cihaz bağlı mı kontrol et: `ls -l /dev/serial/by-id/`
2. UDEV kuralı var mı: `ls /etc/udev/rules.d/99-*.rules`
3. UDEV'i yeniden yükle: `sudo udevadm control --reload-rules && sudo udevadm trigger`
4. Cihazı çıkar-tak et

---

### Sorun 2: Port Erişim Hatası

**Belirtiler:**
```
Permission denied
Could not open port
```

**Çözüm:**
1. Kullanıcıyı dialout grubuna ekle:
   ```bash
   sudo usermod -a -G dialout $USER
   newgrp dialout
   ```
2. Port izinlerini kontrol et:
   ```bash
   ls -la /dev/px4_telem2
   # Beklenen: crw-rw-rw- veya crw-rw----
   ```
3. Port'u kullanan process var mı:
   ```bash
   sudo fuser /dev/ttyUSB2
   sudo fuser -k /dev/ttyUSB2  # Durdur
   ```

---

### Sorun 3: Port Numarası Değişti

**Belirtiler:**
- Daha önce `/dev/ttyUSB0` idi, şimdi `/dev/ttyUSB2`
- Symlink'ler çalışmıyor

**Çözüm:**
1. UDEV symlink'leri kullan (port numarası değişse bile çalışır):
   ```bash
   # YANLIŞ:
   MicroXRCEAgent serial --dev /dev/ttyUSB2 -b 921600
   
   # DOĞRU:
   MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
   ```
2. Symlink'i kontrol et:
   ```bash
   readlink -f /dev/px4_telem2
   # Hangi port'a işaret ediyor gösterir
   ```

---

### Sorun 4: QGC "disconnected" Durumu

**Belirtiler:**
```
INFO  [uxrce_dds_client] Running, disconnected
INFO  [uxrce_dds_client] cycle: 0 events
```

**Çözüm:**
1. PX4'ü reboot et (önerilen)
2. Manuel başlatma sırasını kontrol et (PX4 önce, PC sonra)
3. Baudrate uyumunu kontrol et (her ikisi de 921600)
4. Port'ları temizle:
   ```bash
   sudo fuser -k /dev/ttyUSB2
   ```

---

### Sorun 5: Agent Log Çok Kısa

**Belirtiler:**
- Agent log'unda sadece "running..." mesajı var
- Bağlantı kurulmuyor

**Çözüm:**
1. Agent'ı foreground'da test et:
   ```bash
   bash agent_detayli_test.sh
   ```
2. QGC tarafını kontrol et:
   ```bash
   uxrce_dds_client status
   ```
3. Başlatma sırasını kontrol et (PX4 önce, PC sonra)

---

## 📊 ÖZET TABLO

| Özellik | QGC Tarafı | PC Tarafı |
|---------|------------|-----------|
| **Port** | `/dev/ttyS4` (TELEM2) - **Port numarası değişebilir!** | `/dev/px4_telem2` → `/dev/ttyUSB2` |
| **Baudrate** | 921600 | 921600 |
| **Komut** | `uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600` | `MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600` |
| **Transport** | `serial` | `serial` |
| **Başlatma** | PX4 reboot sonrası otomatik (veya manuel) | Script ile manuel |
| **Kontrol** | `uxrce_dds_client status` | `ps aux \| grep MicroXRCEAgent` |
| **Port Bulma** | `dmesg \| grep UXRCE-DDS` | `readlink -f /dev/px4_telem2` |

---

**Son Güncelleme:** 2025-12-23  
**Durum:** ✅ Rehber hazır


