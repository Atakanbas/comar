# PX4 uXRCE-DDS Bağlantı Komutları

## QGC → MAVLink Console → nsh

### 1. Durdur (eğer çalışıyorsa)
```bash
uxrce_dds_client stop
```

### 2. Başlat (TELEM2, SERIAL modunda)
```bash
uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600
```

**NOT:** Port numarası (`ttyS4`) PX4 firmware versiyonuna göre değişebilir. Doğru port'u bulmak için:
```bash
dmesg | grep UXRCE-DDS
```

### 3. Kontrol
```bash
uxrce_dds_client status
```

**Beklenen çıktı:**
```
INFO [uxrce_dds_client] Running, connected
INFO [uxrce_dds_client] Using transport: serial
INFO [uxrce_dds_client] timesync converged: true
```

### 4. Parametreler (QGC'de kontrol et)
- `UXRCE_DDS_CFG = 102` (TELEM2)
- `SER_TEL2_BAUD = 921600`
- `MAV_1_CONFIG = 0` (Disable)
- `UXRCE_DDS_DOM_ID = 0`

### 5. Sorun Giderme
Eğer "disconnected" görünüyorsa:
1. PX4'ü reboot et
2. Port'u kontrol et: `dmesg | grep UXRCE-DDS`
3. PC tarafında agent'ın çalıştığını kontrol et
4. TTL kablosunu kontrol et (RX/TX doğru mu?)

---

**Son Güncelleme:** 2025-12-25  
**Port:** TELEM2 → `/dev/ttyS4` (PX4 içinde)

