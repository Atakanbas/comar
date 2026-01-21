# 🔧 DDS Bağlantı + RF2O Drift Düzeltmeleri

**Tarih:** 2025-12-23  
**Sorunlar:** 
1. DDS bağlantısı kurulmuyor (PX4 "disconnected")
2. RF2O sabit dururken drift yapıyor (IMU beklemeden başlıyor)

---

## ✅ YAPILAN DÜZELTMELER

### 1. DDS Bağlantı Düzeltmesi

**Sorun:** PX4 tarafında `uxrce_dds_client status` → "Running, disconnected"  
**Neden:** MicroXRCEAgent PX4 ile handshake yapamıyor

**Çözüm:**
- `--discovery` flag'i eklendi (PX4 ile bağlantı kurmak için gerekli)
- Bekleme süresi artırıldı: 3 saniye → 10-15 saniye (PX4 handshake için)
- PX4 topic kontrolü eklendi (bağlantı doğrulama)

**Güncellenen Dosyalar:**
- `baslat_sistem.sh` - Ana başlatma scripti
- `dds_baglanti_duzelt.sh` - DDS düzeltme scripti
- `hizli_duzelt.sh` - Hızlı düzeltme scripti
- `fix_px4_connection.sh` - PX4 bağlantı düzeltme scripti

**Değişiklik:**
```bash
# ÖNCE:
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6

# SONRA:
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 --discovery
```

---

### 2. RF2O Drift Önleme

**Sorun:** RF2O sabit dururken drift yapıyor  
**Neden:** RF2O IMU beklemeden başlıyor, IMU olmadan yaw bilgisi yok

**Çözüm:**
- RF2O launch sırası değiştirildi: IMU bridge'den **5 saniye sonra** başlatılıyor
- Launch sırası: `px4_imu` → `rf2o_delayed` (TimerAction ile)
- Bu sayede IMU topic'i gelene kadar RF2O bekliyor

**Güncellenen Dosya:**
- `src/enelsis_bringup/launch/full_mapping.launch.py`

**Değişiklik:**
```python
# ÖNCE: RF2O hemen başlıyordu
rf2o = Node(...)
return LaunchDescription([
    robot_state_publisher,
    ydlidar,
    rf2o,  # Hemen başlıyor
    px4_imu,
    ...
])

# SONRA: RF2O IMU'dan 5 saniye sonra başlıyor
rf2o = Node(...)
rf2o_delayed = TimerAction(
    period=5.0,
    actions=[rf2o]
)
return LaunchDescription([
    robot_state_publisher,
    ydlidar,
    px4_imu,  # ÖNCE başlıyor
    rf2o_delayed,  # 5 saniye sonra başlıyor
    ...
])
```

---

## 🚀 KULLANIM

### DDS Bağlantısını Düzeltmek İçin:

```bash
cd ~/px4_lidar_slam_ws

# 1. Eski process'leri temizle
sudo pkill -9 -f MicroXRCEAgent

# 2. DDS düzeltme scriptini çalıştır
bash dds_baglanti_duzelt.sh

# VEYA direkt baslat_sistem.sh ile:
bash baslat_sistem.sh
```

### PX4 Parametrelerini Kontrol Et:

QGroundControl'de şu parametreleri doğrulayın:
- `UXRCE_DDS_CFG = 102` (TELEM2 için DDS aktif)
- `SER_TEL2_BAUD = 921600`
- `MAV_1_CONFIG = 0` (MAVLink TELEM2'de kapalı)
- `UXRCE_DDS_DOM_ID = 0`

**Parametreleri ayarladıktan sonra Pixhawk'ı REBOOT edin!**

### Bağlantı Kontrolü:

```bash
# QGC'de (MAVLink Console):
uxrce_dds_client status
# Beklenen: "Running, connected" (disconnected değil!)

# ROS2'de:
ros2 topic list | grep fmu
# Beklenen: /fmu/out/vehicle_attitude, /fmu/out/sensor_combined vb.
```

---

## 🔍 BEKLENEN SONUÇLAR

### DDS Bağlantısı:
- ✅ PX4 tarafında: `uxrce_dds_client status` → "Running, **connected**"
- ✅ ROS2 tarafında: `/fmu/out/*` topic'leri geliyor
- ✅ IMU bridge çalışıyor: `/imu/data` topic'i yayınlanıyor

### RF2O Drift:
- ✅ RF2O IMU beklemeden başlamıyor (5 saniye delay)
- ✅ Sabit dururken drift yok (IMU yaw bilgisi mevcut)
- ✅ EKF hem RF2O hem IMU'dan veri alıyor

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Discovery Flag:** `--discovery` flag'i PX4 ile bağlantı kurmak için **kritik**. Olmadan bağlantı kurulmaz.

2. **Bekleme Süresi:** 10-15 saniye bekleme süresi PX4'in handshake yapması için gerekli. Daha kısa süre yeterli olmayabilir.

3. **RF2O Delay:** 5 saniye delay IMU bridge'in başlaması ve topic yayınlaması için yeterli. Eğer IMU hala gelmiyorsa, delay'i artırabilirsiniz.

4. **PX4 Reboot:** Parametreleri değiştirdikten sonra **mutlaka** Pixhawk'ı reboot edin. Aksi halde değişiklikler aktif olmaz.

---

## 🐛 SORUN GİDERME

### DDS Hala Bağlanmıyorsa:

1. **PX4 Parametrelerini Kontrol Et:**
   ```bash
   # QGC'de Parameters sekmesinde:
   UXRCE_DDS_CFG = 102
   SER_TEL2_BAUD = 921600
   MAV_1_CONFIG = 0
   ```

2. **Pixhawk'ı Reboot Et:**
   - QGC'den: Vehicle → Reboot Vehicle

3. **Port'u Kontrol Et:**
   ```bash
   ls -la /dev/px4_telem2
   # Beklenen: /dev/px4_telem2 -> ttyUSB2 (veya ttyUSB0)
   ```

4. **Agent Log'unu Kontrol Et:**
   ```bash
   tail -50 ~/px4_lidar_slam_ws/logs/microxrce_agent.log
   ```

### RF2O Hala Drift Yapıyorsa:

1. **IMU Topic'ini Kontrol Et:**
   ```bash
   ros2 topic hz /imu/data
   # Beklenen: ~50-100 Hz
   ```

2. **EKF Config'i Kontrol Et:**
   ```bash
   # ekf.yaml'da:
   imu0_config[5] = true   # yaw
   imu0_config[11] = true  # vyaw
   ```

3. **RF2O Delay'i Artır:**
   ```python
   # full_mapping.launch.py'de:
   rf2o_delayed = TimerAction(
       period=10.0,  # 5.0 → 10.0
       actions=[rf2o]
   )
   ```

---

**Son Güncelleme:** 2025-12-23  
**Durum:** ✅ Düzeltmeler uygulandı, test edilmeyi bekliyor


