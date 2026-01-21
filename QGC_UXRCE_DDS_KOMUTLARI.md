# 📋 QGroundControl'de uxrce_dds_client Komutları

**Tarih:** 2025-12-17

---

## 🔧 QGroundControl MAVLink Console'a Erişim

### Adım 1: MAVLink Console'u Açın

1. QGroundControl'ü açın
2. Üst menüden: **Analyze Tools** → **MAVLink Console**
   - Veya kısayol: `Ctrl+Alt+C`
3. Console penceresi açılacak

### Adım 2: NSH Shell'e Geçin

Console'da şunu yazın:
```
nsh
```

Artık NSH (NuttX Shell) komut satırındasınız.

---

## 📝 uxrce_dds_client Komutları

### Durum Kontrolü

```bash
uxrce_dds_client status
```

**Beklenen çıktı (bağlantı kurulmuşsa):**
```
INFO  [uxrce_dds_client] Running, connected
INFO  [uxrce_dds_client] Using transport:     serial
INFO  [uxrce_dds_client] timesync converged: true
```

**Sorunlu durum:**
```
INFO  [uxrce_dds_client] Running, disconnected  # ❌ Bağlantı yok
INFO  [uxrce_dds_client] timesync converged: false  # ❌ Senkronizasyon yok
```

---

### Manuel Başlatma

Eğer uxrce_dds_client çalışmıyorsa:

**⚠️ ÖNEMLİ UYARI:** `uxrce_dds_client start` komutu **UDP modunda başlatabilir**!
- Bu komut bazen parametreleri okumuyor ve varsayılan UDP modunda başlatıyor
- **ÖNERİLEN:** PX4'ü reboot edin, otomatik SERIAL modunda başlamalı

**Önce parametreleri kontrol edin:**
```bash
# Port kontrolü (102 = TELEM2 olmalı)
param show UXRCE_DDS_CFG

# Baudrate kontrolü (921600 olmalı)
param show SER_TEL2_BAUD
```

**Eğer yanlışsa, düzeltin:**
```bash
param set UXRCE_DDS_CFG 102
param set SER_TEL2_BAUD 921600
param set MAV_1_CONFIG 0
param set UXRCE_DDS_DOM_ID 0
reboot  # ÖNEMLİ: Reboot edin!
```

**Reboot sonrası:**
- PX4 reboot sonrası `uxrce_dds_client` **otomatik SERIAL modunda başlamalı**
- MicroXRCEAgent'ı başlatın: `sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6`
- **NOT:** `--discovery` flag'i SERIAL transport'ta desteklenmiyor, kullanılmıyor
- Durum kontrolü: `uxrce_dds_client status` → `Using transport: serial` olmalı

**Manuel başlatma (SERIAL transport ile):**
```bash
# DOĞRU: SERIAL transport belirtilerek başlat
uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600

# Parametreler:
#   -t serial  → SERIAL transport modu
#   -d /dev/ttyS2  → TELEM2 portu (PX4 içinde)
#   -b 921600  → Baudrate (MicroXRCEAgent ile aynı)

# YANLIŞ: Parametresiz start (UDP modunda başlatabilir)
# uxrce_dds_client start  ❌
```

---

### Durdurma

```bash
uxrce_dds_client stop
```

---

### Yeniden Başlatma

```bash
uxrce_dds_client stop
uxrce_dds_client start
```

Veya tek satırda:
```bash
uxrce_dds_client stop && uxrce_dds_client start
```

---

## ⚙️ Parametre Kontrolü

NSH shell'de parametreleri kontrol edebilirsiniz:

```bash
# UXRCE_DDS_CFG kontrolü (102 = TELEM2 olmalı)
param show UXRCE_DDS_CFG

# SER_TEL2_BAUD kontrolü (921600 olmalı)
param show SER_TEL2_BAUD

# MAV_1_CONFIG kontrolü (0 olmalı - TELEM2'de MAVLink kapalı)
param show MAV_1_CONFIG

# UXRCE_DDS_DOM_ID kontrolü (0 olmalı)
param show UXRCE_DDS_DOM_ID
```

---

## 🔄 Parametre Değiştirme

Parametreleri NSH shell'den de değiştirebilirsiniz:

```bash
# UXRCE_DDS_CFG = 102 (TELEM2)
param set UXRCE_DDS_CFG 102

# SER_TEL2_BAUD = 921600
param set SER_TEL2_BAUD 921600

# MAV_1_CONFIG = 0 (TELEM2'de MAVLink kapalı)
param set MAV_1_CONFIG 0

# UXRCE_DDS_DOM_ID = 0
param set UXRCE_DDS_DOM_ID 0
```

**ÖNEMLİ:** Parametreleri değiştirdikten sonra Pixhawk'ı **REBOOT** edin!

```bash
reboot
```

---

## 📊 Bağlantı Durumu Kontrolü

### 1. uxrce_dds_client Status

```bash
uxrce_dds_client status
```

### 2. ROS2 Topic Kontrolü (PC'de)

```bash
source /opt/ros/humble/setup.bash
ros2 topic list | grep fmu
```

**Beklenen topic'ler:**
- `/fmu/out/vehicle_attitude`
- `/fmu/out/sensor_combined`
- `/fmu/out/vehicle_odometry`
- `/fmu/out/vehicle_status`
- vb.

---

## ⚠️ Sorun Giderme

### Sorun 1: "disconnected" Durumu

**Neden:**
- PX4 parametreleri yanlış
- MicroXRCEAgent çalışmıyor
- Baudrate uyumsuzluğu

**Çözüm:**
1. Parametreleri kontrol edin (yukarıdaki tabloya göre)
2. Pixhawk'ı REBOOT edin
3. MicroXRCEAgent'ın çalıştığından emin olun
4. Baudrate'lerin aynı olduğundan emin olun (921600)

### Sorun 2: "timesync converged: false"

**Neden:** Bağlantı henüz tam kurulmamış

**Çözüm:** Birkaç saniye bekleyin, genellikle otomatik olarak `true` olur.

### Sorun 3: uxrce_dds_client başlamıyor

**Çözüm:**
1. Parametreleri kontrol edin
2. Manuel başlatmayı deneyin: `uxrce_dds_client start`
3. Pixhawk'ı REBOOT edin

---

## 📝 Özet Komutlar

```bash
# NSH shell'e geç
nsh

# Durum kontrolü
uxrce_dds_client status

# Parametre kontrolü
param show UXRCE_DDS_CFG
param show SER_TEL2_BAUD
param show MAV_1_CONFIG
param show UXRCE_DDS_DOM_ID

# Manuel başlat (gerekirse)
uxrce_dds_client start

# Yeniden başlat
uxrce_dds_client stop && uxrce_dds_client start

# Reboot (parametre değişikliklerinden sonra)
reboot
```

---

**Son Güncelleme:** 2025-12-17

