# 📋 PX4 uxrce_dds_client Manuel Başlatma Komutları

**Tarih:** 2025-12-23  
**Port:** TELEM2 → `/dev/ttyS2` (PX4 içinde)

---

## 🔧 QGC'DE MANUEL BAŞLATMA

### Adım 1: MAVLink Console'a Erişim
1. QGroundControl → **Analyze Tools** → **MAVLink Console**
2. Console'da: `nsh` yazın

### Adım 2: uxrce_dds_client Durdur (Eğer Çalışıyorsa)
```bash
uxrce_dds_client stop
```

### Adım 3: Parametreleri Kontrol Et
```bash
param show UXRCE_DDS_CFG      # 102 olmalı (TELEM2)
param show SER_TEL2_BAUD      # 921600 olmalı
param show MAV_1_CONFIG        # 0 olmalı
param show UXRCE_DDS_DOM_ID   # 0 olmalı
```

### Adım 4: Manuel Başlatma (SERIAL Transport)

**DOĞRU KOMUT:**
```bash
uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600
```

**Parametreler:**
- `-t serial` → SERIAL transport modu
- `-d /dev/ttyS2` → TELEM2 portu (PX4 içinde)
- `-b 921600` → Baudrate (MicroXRCEAgent ile aynı)

---

## 📋 PX4 PORT EŞLEMESİ

| PX4 Port | Linux Device | Açıklama |
|----------|--------------|----------|
| **TELEM1** | `/dev/ttyS1` | İlk telemetry portu |
| **TELEM2** | `/dev/ttyS2` | İkinci telemetry portu (uXRCE-DDS için) |
| **USB** | `/dev/ttyACM0` | USB portu (QGC için) |

**Bizim Kullanım:**
- TELEM2 → `/dev/ttyS2` (PX4 içinde)
- PC tarafında → `/dev/ttyUSB2` (TTL adaptörü)

---

## ✅ DOĞRU KOMUT FORMATI

### Manuel Başlatma (SERIAL):
```bash
uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600
```

### Durum Kontrolü:
```bash
uxrce_dds_client status
```

**Beklenen çıktı:**
```
INFO  [uxrce_dds_client] Running, connected  ✅
INFO  [uxrce_dds_client] Using transport:     serial  ✅
INFO  [uxrce_dds_client] timesync converged: true  ✅
```

### Durdurma:
```bash
uxrce_dds_client stop
```

---

## ⚠️ ÖNEMLİ NOTLAR

### 1. Port Numarası
- **TELEM2 = `/dev/ttyS2`** (PX4 içinde)
- Eğer farklı bir port kullanıyorsanız, `/dev/ttyS1`, `/dev/ttyS3` vb. deneyin
- Port'u kontrol etmek için: `ls /dev/ttyS*` (QGC'de çalışmaz, PX4 içinde)

### 2. Parametreler vs Manuel Komut
- **ÖNERİLEN:** Parametreleri ayarlayıp PX4'ü reboot edin (otomatik başlar)
- **Manuel:** Sadece gerekirse `start -t serial -d /dev/ttyS2 -b 921600` kullanın

### 3. UDP vs SERIAL
- `uxrce_dds_client start` (parametresiz) → **UDP modunda başlatabilir** ❌
- `uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600` → **SERIAL modunda başlatır** ✅

---

## 🚀 TAM BAŞLATMA SIRASI

### 1. QGC'de (PX4 Tarafı):
```bash
nsh
uxrce_dds_client stop
uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600
uxrce_dds_client status
```

### 2. PC'de (MicroXRCEAgent):
```bash
cd ~/px4_lidar_slam_ws
bash agent_baglanti_coz.sh
```

**VEYA direkt:**
```bash
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

### 3. Kontrol:
```bash
# QGC'de:
uxrce_dds_client status
# Beklenen: "Running, connected"

# PC'de:
ros2 topic list | grep fmu
# Topic'ler gelmeli
```

---

## 🔍 PORT BULMA (PX4 İçinde)

Eğer `/dev/ttyS2` çalışmıyorsa, port'u bulmak için:

```bash
# QGC → MAVLink Console → nsh
ls /dev/ttyS*
# Tüm serial port'ları listeler

# Parametrelerden port'u kontrol et:
param show UXRCE_DDS_CFG
# 102 = TELEM2 → /dev/ttyS2
# 101 = TELEM1 → /dev/ttyS1
```

---

## 📝 ÖZET KOMUTLAR

```bash
# QGC → MAVLink Console → nsh

# Durdur
uxrce_dds_client stop

# Manuel başlat (SERIAL)
uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600

# Durum kontrolü
uxrce_dds_client status

# Parametre kontrolü
param show UXRCE_DDS_CFG      # 102 olmalı
param show SER_TEL2_BAUD     # 921600 olmalı
```

---

**Son Güncelleme:** 2025-12-23  
**Port:** TELEM2 → `/dev/ttyS2` (PX4 içinde)


