# 🔧 TTL Bağlantı Düzeltmesi - Discovery Flag Hatası

**Tarih:** 2025-12-23  
**Sorun:** TTL bağlantısı kurulamıyor, ışık yanmıyor

---

## 🔍 SORUN TESPİTİ

### Log'da Görülen Hata:
```
warning | ArgumentParser.hpp | apply_actions | Discovery protocol error | Not supported on selected transport
```

**Neden:** `--discovery` flag'i **SERIAL transport'ta desteklenmiyor**!
- Discovery protokolü sadece **UDP transport** için geçerli
- SERIAL transport'ta kullanılamaz

### Process Durumu:
- Process'ler "T" (stopped) durumunda
- Port'a bağlanamıyor
- Işık yanmıyor

---

## ✅ ÇÖZÜM

### 1. Discovery Flag'i Kaldır

**YANLIŞ:**
```bash
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 --discovery
```

**DOĞRU:**
```bash
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

### 2. Process'leri Temizle

```bash
sudo pkill -9 -f MicroXRCEAgent
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2
```

### 3. Agent'ı Yeniden Başlat

```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

---

## 📋 DOĞRU KOMUT FORMATI

### MicroXRCEAgent (SERIAL):
```bash
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

**Parametreler:**
- `serial` - SERIAL transport modu
- `--dev /dev/px4_telem2` - Port (symlink → /dev/ttyUSB2)
- `-b 921600` - Baudrate (PX4 SER_TEL2_BAUD ile aynı)
- `-v 6` - Verbose level 6 (detaylı log)
- **`--discovery` YOK!** (SERIAL transport'ta desteklenmiyor)

### MicroXRCEAgent (UDP - farklı kullanım):
```bash
# UDP transport'ta discovery kullanılabilir
sudo MicroXRCEAgent udp4 --port 8888 --discovery
```

**NOT:** Biz SERIAL kullanıyoruz, bu yüzden `--discovery` kullanmıyoruz.

---

## 🔧 GÜNCELLENEN DOSYALAR

Tüm script'lerden `--discovery` flag'i kaldırıldı:

- ✅ `baslat_sistem.sh`
- ✅ `test_microxrce_agent.sh`
- ✅ `dds_baglanti_duzelt.sh`
- ✅ `hizli_duzelt.sh`
- ✅ `fix_px4_connection.sh`

---

## 🚀 KULLANIM

### 1. Eski Process'leri Temizle:
```bash
sudo pkill -9 -f MicroXRCEAgent
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
```

### 2. Sistemi Başlat:
```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

### 3. Kontrol Et:
```bash
# Agent çalışıyor mu?
ps aux | grep MicroXRCEAgent

# Port kullanılıyor mu?
lsof /dev/ttyUSB2

# PX4 topic'leri geliyor mu?
ros2 topic list | grep fmu
```

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Discovery Flag:** SERIAL transport'ta **kullanılmaz**. Sadece UDP transport'ta geçerlidir.

2. **Port:** `/dev/px4_telem2` (symlink → `/dev/ttyUSB2`) doğru port.

3. **Baudrate:** `921600` (PX4 `SER_TEL2_BAUD` parametresi ile aynı olmalı).

4. **PX4 Parametreleri:** Parametreler doğru olmalı ve Pixhawk **reboot** edilmiş olmalı:
   - `UXRCE_DDS_CFG = 102` (TELEM2)
   - `SER_TEL2_BAUD = 921600`
   - `MAV_1_CONFIG = 0`
   - `UXRCE_DDS_DOM_ID = 0`

---

## 🔍 DOĞRULAMA

### 1. Agent Log:
```bash
tail -30 ~/px4_lidar_slam_ws/logs/microxrce_agent.log
```

**Beklenen:** "Discovery protocol error" uyarısı **olmamalı**.

### 2. QGC Durum:
```bash
# QGC → MAVLink Console → nsh
uxrce_dds_client status
```

**Beklenen:**
```
INFO  [uxrce_dds_client] Running, connected  ✅
INFO  [uxrce_dds_client] Using transport:     serial  ✅
INFO  [uxrce_dds_client] timesync converged: true  ✅
```

### 3. TTL Işığı:
- TTL adaptöründe **ışık yanmalı** (veri alışverişi olduğunda)

---

**Son Güncelleme:** 2025-12-23  
**Durum:** ✅ Discovery flag hatası düzeltildi


