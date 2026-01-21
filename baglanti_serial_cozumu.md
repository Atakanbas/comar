# 🔧 uxrce_dds_client UDP → SERIAL Sorunu Çözümü

**Sorun:** `uxrce_dds_client start` komutu UDP modunda başlatıyor, SERIAL değil!

**Çıktı:**
```
INFO  [uxrce_dds_client] Using transport:     udp
INFO  [uxrce_dds_client] Agent IP:            127.0.0.1
INFO  [uxrce_dds_client] Agent port:          8888
```

**Ama MicroXRCEAgent SERIAL modunda:**
```bash
MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
```

---

## 🔍 Neden?

`uxrce_dds_client start` komutu parametreleri okumuyor ve varsayılan olarak UDP modunda başlatıyor. 

PX4 parametreleri (`UXRCE_DDS_CFG = 102`) doğru ama `start` komutu bunları kullanmıyor.

---

## ✅ ÇÖZÜM: PX4 Reboot

PX4'ü reboot ettiğinizde, `uxrce_dds_client` otomatik olarak parametrelerden SERIAL modunu okur ve başlar.

---

## 📋 ADIM ADIM ÇÖZÜM

### 1. QGC'de uxrce_dds_client durdur
```
nsh → uxrce_dds_client stop
```

### 2. MicroXRCEAgent'ı durdur
```bash
sudo pkill -f MicroXRCEAgent
```

### 3. PX4'ü REBOOT et
QGC'den:
```
nsh → reboot
```

Veya QGC'den fiziksel reboot butonu.

### 4. Pixhawk reboot olurken bekleyin
Reboot tamamlanana kadar bekleyin (30-60 saniye).

### 5. MicroXRCEAgent'ı başlat
```bash
cd ~/px4_lidar_slam_ws
bash test_microxrce_agent.sh
```

### 6. 10 saniye bekle
MicroXRCEAgent ve PX4'ün bağlantı kurması için bekleyin.

### 7. QGC'de kontrol et
```
nsh → uxrce_dds_client status
```

**Beklenen çıktı:**
```
INFO  [uxrce_dds_client] Running, connected  ✅
INFO  [uxrce_dds_client] Using transport:     serial  ✅ (UDP değil!)
INFO  [uxrce_dds_client] timesync converged: true  ✅
```

---

## 🎯 ÖNEMLİ NOTLAR

1. **`uxrce_dds_client start` komutu kullanmayın!**
   - Bu komut UDP modunda başlatıyor
   - PX4 reboot sonrası otomatik SERIAL modunda başlamalı

2. **Parametreler doğru:**
   - `UXRCE_DDS_CFG = 102` (TELEM2)
   - `SER_TEL2_BAUD = 921600`
   - `MAV_1_CONFIG = 0`

3. **Reboot sonrası otomatik başlama:**
   - PX4 reboot sonrası `uxrce_dds_client` otomatik başlar
   - Parametrelerden SERIAL modunu okur
   - MicroXRCEAgent'ı bekler

---

## ✅ Başarı Kriterleri

Reboot sonrası:
- ✅ `uxrce_dds_client status` → `Using transport: serial`
- ✅ `uxrce_dds_client status` → `Running, connected`
- ✅ ROS2 topic'leri geliyor: `ros2 topic list | grep fmu`

---

**Son Güncelleme:** 2025-12-17

