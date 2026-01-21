# 📋 TELEM Port ve uxrce_dds_client Başlatma Rehberi

**Tarih:** 2025-12-23  
**Port:** `/dev/px4_telem2` → `/dev/ttyUSB2`

---

## 🔍 TELEM PORT BİLGİSİ

| Özellik | Değer |
|---------|-------|
| **Symlink** | `/dev/px4_telem2` |
| **Gerçek Port** | `/dev/ttyUSB2` |
| **Vendor** | `067b` (Prolific Technology Inc.) |
| **Model** | `2303` (PL2303 USB-Serial Controller) |
| **Baudrate** | `921600` |
| **PX4 Port** | `TELEM2` |
| **PX4 Parametresi** | `UXRCE_DDS_CFG = 102` |

---

## ⚙️ PX4 PARAMETRELERİ

QGroundControl → Parameters → Search:

| Parametre | Değer | Açıklama |
|-----------|-------|----------|
| `UXRCE_DDS_CFG` | `102` | TELEM2 portunu belirtir (102 = TELEM2) |
| `SER_TEL2_BAUD` | `921600` | TELEM2 baudrate (MicroXRCEAgent ile aynı) |
| `MAV_1_CONFIG` | `0` | TELEM2'de MAVLink kapalı (uXRCE-DDS ile çakışmayı önler) |
| `UXRCE_DDS_DOM_ID` | `0` | DDS Domain ID (varsayılan 0) |

---

## 📝 QGC'DE ÇALIŞTIRILACAK KOMUTLAR

### 1. MAVLink Console'a Erişim:
1. QGroundControl → **Analyze Tools** → **MAVLink Console**
2. Console'da: `nsh` yazın

### 2. Parametreleri Kontrol Et:
```bash
param show UXRCE_DDS_CFG
param show SER_TEL2_BAUD
param show MAV_1_CONFIG
param show UXRCE_DDS_DOM_ID
```

### 3. Eğer Yanlışsa, Düzelt:
```bash
param set UXRCE_DDS_CFG 102
param set SER_TEL2_BAUD 921600
param set MAV_1_CONFIG 0
param set UXRCE_DDS_DOM_ID 0
```

### 4. Pixhawk'ı REBOOT Et:
```bash
reboot
```

**ÖNEMLİ:** Parametreleri değiştirdikten sonra **mutlaka** reboot edin!

### 5. Reboot Sonrası Kontrol (30-60 saniye bekleyin):
```bash
uxrce_dds_client status
```

**Beklenen çıktı:**
```
INFO  [uxrce_dds_client] Running, connected  ✅
INFO  [uxrce_dds_client] Using transport:     serial  ✅
INFO  [uxrce_dds_client] timesync converged: true  ✅
```

---

## 🚀 DOĞRU BAŞLATMA SIRASI

### Adım 1: PX4 Parametrelerini Ayarla (QGC)
1. QGC → Parameters → Search → Parametre adı → Değer
2. Tüm parametreleri ayarla (yukarıdaki tabloya göre)
3. Pixhawk'ı **REBOOT** et

### Adım 2: Reboot Sonrası Kontrol (QGC)
1. 30-60 saniye bekle (reboot tamamlanana kadar)
2. QGC → MAVLink Console → nsh
3. `uxrce_dds_client status` komutunu çalıştır
4. **Beklenen:** `Using transport: serial` görünmeli

### Adım 3: MicroXRCEAgent'ı Başlat (PC)
```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

**Komut:**
```bash
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

**NOT:** `--discovery` flag'i SERIAL transport'ta desteklenmiyor, kullanılmıyor!

### Adım 4: Bağlantı Kontrolü
1. 10-15 saniye bekle (bağlantı kurulması için)
2. QGC'de: `uxrce_dds_client status`
3. **Beklenen:** `Running, connected` görünmeli
4. PC'de: `ros2 topic list | grep fmu`
5. **Beklenen:** `/fmu/out/*` topic'leri gelmeli

---

## ⚠️ ÖNEMLİ NOTLAR

### 1. `uxrce_dds_client start` Komutu Kullanmayın!
- Bu komut **UDP modunda başlatabilir**
- PX4 reboot sonrası **otomatik SERIAL modunda başlamalı**
- Manuel başlatma gerekirse, önce `stop` sonra `start` yapın, ama reboot tercih edilir

### 2. Discovery Flag Kullanmayın!
- `--discovery` flag'i **SERIAL transport'ta desteklenmiyor**
- MicroXRCEAgent komutunda kullanılmıyor
- Sadece UDP transport'ta geçerlidir

### 3. Port Doğru mu?
```bash
# Kontrol et:
ls -la /dev/px4_telem2
readlink -f /dev/px4_telem2
# Beklenen: /dev/ttyUSB2
```

### 4. Baudrate Uyumu
- PX4: `SER_TEL2_BAUD = 921600`
- MicroXRCEAgent: `-b 921600`
- **Aynı olmalı!**

---

## 🔧 SORUN GİDERME

### Sorun 1: "disconnected" Durumu

**Kontrol Listesi:**
1. ✅ Parametreler doğru mu? (`UXRCE_DDS_CFG = 102`, `SER_TEL2_BAUD = 921600`)
2. ✅ Pixhawk reboot edildi mi?
3. ✅ MicroXRCEAgent çalışıyor mu? (`ps aux | grep MicroXRCEAgent`)
4. ✅ Port doğru mu? (`/dev/px4_telem2` → `/dev/ttyUSB2`)
5. ✅ Baudrate uyumlu mu? (her ikisi de 921600)

**Çözüm:**
```bash
# QGC'de:
nsh
uxrce_dds_client stop
param set UXRCE_DDS_CFG 102
param set SER_TEL2_BAUD 921600
param set MAV_1_CONFIG 0
param set UXRCE_DDS_DOM_ID 0
reboot

# PC'de (reboot sonrası):
sudo pkill -9 -f MicroXRCEAgent
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

### Sorun 2: "Using transport: udp"

**Neden:** `uxrce_dds_client start` komutu kullanılmış veya parametreler yanlış.

**Çözüm:**
```bash
# QGC'de:
nsh
uxrce_dds_client stop
param show UXRCE_DDS_CFG  # 102 olmalı
reboot  # Reboot edin, otomatik SERIAL modunda başlamalı
```

### Sorun 3: TTL Işığı Yanmıyor

**Kontrol:**
1. Port doğru mu? (`/dev/ttyUSB2`)
2. MicroXRCEAgent çalışıyor mu?
3. PX4 parametreleri doğru mu?
4. Pixhawk reboot edildi mi?

**Çözüm:**
```bash
# Port kontrolü:
ls -la /dev/px4_telem2
readlink -f /dev/px4_telem2

# Agent kontrolü:
ps aux | grep MicroXRCEAgent

# Agent'ı yeniden başlat:
sudo pkill -9 -f MicroXRCEAgent
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

---

## 📊 DOĞRULAMA KOMUTLARI

### PC Tarafında:
```bash
# Port kontrolü
ls -la /dev/px4_telem2
readlink -f /dev/px4_telem2

# Agent kontrolü
ps aux | grep MicroXRCEAgent

# PX4 topic'leri
ros2 topic list | grep fmu
ros2 topic hz /fmu/out/vehicle_attitude
```

### QGC Tarafında (MAVLink Console → nsh):
```bash
# Durum kontrolü
uxrce_dds_client status

# Parametre kontrolü
param show UXRCE_DDS_CFG
param show SER_TEL2_BAUD
param show MAV_1_CONFIG
param show UXRCE_DDS_DOM_ID
```

---

## 🎯 HIZLI BAŞLATMA

```bash
# PC'de:
cd ~/px4_lidar_slam_ws
bash uxrce_baslat_kontrol.sh  # Komutları gösterir
bash baslat_sistem.sh  # Sistemi başlatır
```

**QGC'de:**
```
nsh
uxrce_dds_client status  # Kontrol et
```

---

**Son Güncelleme:** 2025-12-23  
**Port:** `/dev/px4_telem2` → `/dev/ttyUSB2`  
**Durum:** ✅ Rehber hazır


