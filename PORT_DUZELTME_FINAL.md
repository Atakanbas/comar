# ✅ PORT DÜZELTME - FINAL

**Tarih:** 2025-12-23  
**Kaynak:** `PORT_ESLEMESI.md` + Kullanıcı Geri Bildirimi

---

## 🔌 DOĞRU PORT EŞLEMESİ

### YDLIDAR G2
- **Config'de kullanılan:** `/dev/ydlidar_g2` (symlink)
- **Fiziksel port:** `/dev/ttyUSB1` (symlink üzerinden)
- **Config dosyası:** `src/enelsis_bringup/config/ydlidar_g2.yaml`
- **Port değeri:** `/dev/ydlidar_g2` (SABİT - değiştirilmeyecek!)

### PX4 TELEM2
- **Kullanılan port:** `/dev/ttyUSB0` (direkt, symlink değil)
- **MicroXRCEAgent komutu:** `MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600`
- **Baudrate:** 921600

---

## ✅ GÜNCELLENEN SCRIPT'LER

1. **`baslat_sistem.sh`**
   - YDLIDAR: `/dev/ydlidar_g2` kontrolü (symlink)
   - PX4: `/dev/ttyUSB0` kontrolü (direkt)
   - MicroXRCEAgent: `/dev/ttyUSB0` kullanıyor

2. **`hizli_duzelt.sh`**
   - Port temizleme: `/dev/ydlidar_g2` ve `/dev/ttyUSB0`
   - MicroXRCEAgent: `/dev/ttyUSB0` kullanıyor

3. **`fix_px4_connection.sh`**
   - PX4 port: `/dev/ttyUSB0` (direkt)
   - MicroXRCEAgent: `/dev/ttyUSB0` kullanıyor

4. **`check_px4_bridge.sh`**
   - Port kontrolü: `/dev/ttyUSB0`
   - MicroXRCEAgent kontrolü: `ttyUSB0` arıyor

---

## 🚀 KULLANIM

Artık direkt çalıştırabilirsin:

```bash
bash baslat_sistem.sh
```

**Script otomatik olarak:**
1. `/dev/ydlidar_g2` kontrol eder (YDLIDAR için)
2. `/dev/ttyUSB0` kontrol eder (PX4 için)
3. MicroXRCEAgent'ı `/dev/ttyUSB0` üzerinden başlatır

---

## 🔍 DOĞRULAMA

```bash
# Port'lar mevcut mu?
ls -la /dev/ydlidar_g2 /dev/ttyUSB0

# YDLIDAR symlink'i nereye işaret ediyor?
readlink -f /dev/ydlidar_g2

# MicroXRCEAgent çalışıyor mu?
ps aux | grep "MicroXRCEAgent.*ttyUSB0"

# PX4 topic'leri geliyor mu?
ros2 topic hz /fmu/out/vehicle_attitude
ros2 topic hz /fmu/out/sensor_combined
```

---

## 📝 ÖNEMLİ NOTLAR

1. **YDLIDAR:** Config'de `/dev/ydlidar_g2` kullanılıyor (symlink). Symlink hangi port'a işaret ederse etsin, config değiştirilmeyecek.

2. **PX4:** Direkt `/dev/ttyUSB0` kullanılıyor. Symlink (`/dev/px4_telem2`) kullanılmıyor.

3. **Port Çakışması:** Yok ✅
   - YDLIDAR: `/dev/ydlidar_g2` (symlink → `/dev/ttyUSB1`)
   - PX4: `/dev/ttyUSB0` (direkt)

---

## ✅ SONUÇ

✅ **Port eşlemesi düzeltildi**  
✅ **YDLIDAR: `/dev/ydlidar_g2` (symlink)**  
✅ **PX4: `/dev/ttyUSB0` (direkt)**  
✅ **Tüm script'ler güncellendi**

**Sistem hazır!** 🚀


