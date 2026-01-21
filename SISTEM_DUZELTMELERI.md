# 🔧 Sistem Düzeltmeleri - TTL Port ve DDS Bağlantısı

**Tarih:** 2025-12-23  
**Durum:** ✅ Tüm hatalar düzeltildi

---

## ✅ YAPILAN DÜZELTMELER

### 1. TTL Port Kontrolü

**Sorun:** Script'ler sadece `/dev/ttyUSB0` kontrolü yapıyordu, gerçek port `/dev/ttyUSB2`.

**Çözüm:**
- Port kontrolü öncelik sırasına göre yapılıyor:
  1. `/dev/px4_telem2` (symlink - öncelikli)
  2. `/dev/ttyUSB2` (direkt port - ikinci seçenek)
  3. `/dev/ttyUSB0` (fallback - üçüncü seçenek)

**Güncellenen Dosyalar:**
- `baslat_sistem.sh`
- `dds_baglanti_duzelt.sh`
- `fix_px4_connection.sh`
- `check_px4_bridge.sh`

---

### 2. MicroXRCEAgent Komutu

**Sorun:** Bazı script'lerde `--discovery` flag'i eksikti.

**Çözüm:**
- Tüm script'lere `--discovery` flag'i eklendi
- Komut formatı: `sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 --discovery`

**Güncellenen Dosyalar:**
- `test_microxrce_agent.sh`
- (Diğer script'lerde zaten vardı)

---

### 3. QGC Komutları Dokümantasyonu

**Sorun:** `QGC_UXRCE_DDS_KOMUTLARI.md`'de `uxrce_dds_client start` komutu öneriliyordu ama bu komut UDP modunda başlatabiliyor.

**Çözüm:**
- Uyarı eklendi: `uxrce_dds_client start` komutu UDP modunda başlatabilir
- Reboot önerisi vurgulandı: PX4 reboot sonrası otomatik SERIAL modunda başlamalı
- Parametre kontrolü ve reboot adımları detaylandırıldı

**Güncellenen Dosyalar:**
- `QGC_UXRCE_DDS_KOMUTLARI.md`

---

### 4. Port Yorumları

**Sorun:** Script'lerde port yorumları yanlıştı (ttyUSB0 yerine ttyUSB2 olmalı).

**Çözüm:**
- Port yorumları güncellendi: `QGC: ttyACM0, YDLIDAR: ttyUSB3, PX4: ttyUSB2`

**Güncellenen Dosyalar:**
- `baslat_sistem.sh`

---

## 📋 DOĞRU PORT EŞLEMESİ

| Cihaz | Symlink | Gerçek Port | Vendor/Model |
|-------|---------|-------------|--------------|
| **Pixhawk USB** | - | `/dev/ttyACM0` | Auterion PX4 FMU v6X.x |
| **YDLIDAR G2** | `/dev/ydlidar_g2` | `/dev/ttyUSB3` | Silicon Labs CP2102 |
| **PX4 TELEM2** | `/dev/px4_telem2` | `/dev/ttyUSB2` | Prolific PL2303 |

---

## 🚀 KULLANIM

### MicroXRCEAgent Başlatma:

```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

**Script otomatik olarak:**
1. Port'u bulur (`/dev/px4_telem2` → `/dev/ttyUSB2`)
2. MicroXRCEAgent'ı `--discovery` flag'i ile başlatır
3. PX4 topic'lerini kontrol eder

### QGC'de Kontrol:

```bash
# QGC → MAVLink Console → nsh
nsh
uxrce_dds_client status
```

**Beklenen çıktı:**
```
INFO  [uxrce_dds_client] Running, connected  ✅
INFO  [uxrce_dds_client] Using transport:     serial  ✅
INFO  [uxrce_dds_client] timesync converged: true  ✅
```

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Port Önceliği:** Script'ler önce symlink'i (`/dev/px4_telem2`) kontrol eder, sonra direkt port'u (`/dev/ttyUSB2`).

2. **Discovery Flag:** `--discovery` flag'i PX4 ile bağlantı kurmak için **kritik**. Olmadan bağlantı kurulmaz.

3. **QGC Komutları:** `uxrce_dds_client start` komutu yerine PX4'ü **reboot** edin. Reboot sonrası otomatik SERIAL modunda başlamalı.

4. **PX4 Parametreleri:** Parametreleri değiştirdikten sonra **mutlaka** Pixhawk'ı reboot edin:
   - `UXRCE_DDS_CFG = 102`
   - `SER_TEL2_BAUD = 921600`
   - `MAV_1_CONFIG = 0`
   - `UXRCE_DDS_DOM_ID = 0`

---

## 🔍 DOĞRULAMA

### 1. Port Kontrolü:
```bash
ls -la /dev/px4_telem2
readlink -f /dev/px4_telem2
# Beklenen: /dev/ttyUSB2
```

### 2. MicroXRCEAgent:
```bash
ps aux | grep MicroXRCEAgent
# Process çalışıyor olmalı
```

### 3. PX4 Topic'leri:
```bash
ros2 topic list | grep fmu
# Topic'ler gelmeli: /fmu/out/vehicle_attitude, /fmu/out/sensor_combined vb.
```

### 4. QGC Durum:
```bash
# QGC → MAVLink Console → nsh
uxrce_dds_client status
# Beklenen: "Running, connected" ve "Using transport: serial"
```

---

**Son Güncelleme:** 2025-12-23  
**Durum:** ✅ Tüm düzeltmeler tamamlandı, sistem hazır


