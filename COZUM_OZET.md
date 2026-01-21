# 🚨 SORUN VE ÇÖZÜM ÖZETİ

## 🔴 SORUN

1. **IMU Bridge çalışmıyor** → PX4 topic'leri var ama veri gelmiyor
2. **RF2O yalnız translation** → Rotation yok → Harita drift yapıyor
3. **Birden fazla IMU bridge instance** → Çakışma

---

## ✅ ÇÖZÜM

### 1. Hızlı Temizlik (ŞİMDİ YAP!)

```bash
bash hizli_duzelt.sh
```

Bu script:
- Tüm process'leri durdurur
- Port'ları temizler
- MicroXRCEAgent'ı yeniden başlatır
- PX4 topic'lerini kontrol eder

### 2. PX4 Parametrelerini Kontrol Et (QGroundControl)

**Eğer topic'ler hala gelmiyorsa:**

1. QGroundControl'ü aç
2. Parametreleri kontrol et:
   - `UXRCE_DDS_CFG = 102` (TELEM2)
   - `SER_TEL2_BAUD = 921600`
   - `MAV_1_CONFIG = 0` (Disable - **ÇOK ÖNEMLİ!**)
   - `UXRCE_DDS_DOM_ID = 0`
3. **Pixhawk'ı REBOOT et!**

### 3. Sistemi Başlat

```bash
bash baslat_sistem.sh
```

### 4. Doğrulama

```bash
# PX4 topic'leri geliyor mu?
ros2 topic hz /fmu/out/vehicle_attitude
ros2 topic hz /fmu/out/sensor_combined

# IMU verisi geliyor mu?
ros2 topic hz /imu/data_cov

# EKF çalışıyor mu?
ros2 topic hz /odometry/filtered
```

---

## 🎯 ÖNCELİK

1. **`bash hizli_duzelt.sh`** çalıştır
2. PX4 parametrelerini kontrol et ve reboot et
3. **`bash baslat_sistem.sh`** çalıştır
4. Topic'leri kontrol et

---

## ⚠️ NOT

**Eğer PX4 topic'leri hala gelmiyorsa:**
- QGC açık mı? Kapat veya `MAV_1_CONFIG = 0` yap
- Pixhawk reboot edildi mi?
- Port doğru mu? (`/dev/px4_telem2`)

**IMU olmadan harita drift yapmaya devam eder!**



