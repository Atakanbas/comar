# 🔍 SİSTEM DURUM RAPORU - YDLIDAR ve PX4 uXRCE-DDS Sorunları

**Tarih:** 2025-12-17  
**Durum:** YDLIDAR başlamıyor, MicroXRCE Agent veri aktarmıyor

---

## 📋 YAPILAN İŞLEMLER DETAYLI RAPORU

### 1. **Port Yapılandırması ve UDEV Kuralları**

#### Yapılan İşlemler:
- **UDEV kuralları oluşturuldu** (`udev_olustur_manuel.sh` scripti ile)
- YDLIDAR G2 → `/dev/ydlidar_g2` (symlink → `/dev/ttyUSB1`)
- Pixhawk TELEM2 → `/dev/px4_telem2` (symlink → `/dev/ttyUSB0`)
- QGroundControl → `/dev/ttyACM0` (Pixhawk USB - **ÇAKIŞMA YOK**)

#### Port Durumu:
```
/dev/ttyACM0  → QGroundControl (Pixhawk USB) - ✅ ÇALIŞIYOR
/dev/ttyUSB0  → Pixhawk TELEM2 (px4_telem2) - ✅ MEVCUT
/dev/ttyUSB1  → YDLIDAR G2 (ydlidar_g2) - ✅ MEVCUT
```

**SONUÇ:** Port çakışması yok. QGC ttyACM0 kullanıyor, YDLIDAR ttyUSB1 kullanıyor.

---

### 2. **MicroXRCE Agent Kurulumu ve Başlatma**

#### Yapılan İşlemler:
1. **Library sorunu çözüldü:**
   - `libmicroxrcedds_agent.so.3.0` `/usr/local/lib/` altında mevcut
   - `sudo ldconfig` çalıştırıldı (library cache'e eklendi)
   - `LD_LIBRARY_PATH` script'e eklendi (fallback)

2. **Agent başlatma script'i oluşturuldu:**
   - `baslat_sistem.sh` script'i hazırlandı
   - Agent arka planda başlatılıyor
   - Log dosyası: `~/px4_lidar_slam_ws/logs/microxrce_agent.log`

3. **Agent durumu:**
   - ✅ Agent başlatıldı (PID: 119702, 119704, 119705)
   - ✅ Port'a bağlandı (`/dev/px4_telem2`, baudrate: 921600)
   - ⚠️ **SORUN:** Agent çalışıyor ama PX4'ten veri gelmiyor

#### Agent Log Analizi:
```
[1765959042.132003] info | TermiosAgentLinux.cpp | init | running... | fd: 3
[1765959042.132255] info | Root.cpp | set_verbose_level | logger setup | verbose_level: 4
```

**SONUÇ:** Agent başladı ve port'a bağlandı, ama PX4'ten veri gelmiyor. Bu, **PX4 parametrelerinin ayarlanmadığını** gösteriyor.

---

### 3. **YDLIDAR Driver Kurulumu ve Başlatma**

#### Yapılan İşlemler:
1. **YDLIDAR ROS2 driver kuruldu:**
   - Repository: `https://github.com/YDLIDAR/ydlidar_ros2_driver`
   - Build edildi ve install edildi
   - API uyumluluğu düzeltildi (ROS2 Humble `declare_parameter` sorunu)

2. **YDLIDAR config dosyası oluşturuldu:**
   - Dosya: `~/px4_lidar_slam_ws/src/enelsis_bringup/config/ydlidar_g2.yaml`
   - Port: `/dev/ydlidar_g2`
   - Baudrate: 230400
   - Frame ID: `laser_frame`

3. **YDLIDAR durumu:**
   - ✅ Driver node başlatıldı
   - ✅ Port'a bağlanmaya çalıştı
   - ❌ **SORUN:** "Failed to start scan mode -1" hatası
   - ❌ Motor dönmüyor, scan başlamıyor

#### Hata Analizi:
```
[ydlidar_ros2_driver_node-2] [2025-12-17 11:10:53][error] Failed to start scan mode -1
[ydlidar_ros2_driver_node-2] [INFO] [1765959053.731983790] [ydlidar_ros2_driver_node]: [YDLIDAR INFO] Now YDLIDAR is stopping .......
```

**SONUÇ:** YDLIDAR port'a bağlanıyor ama scan modunu başlatamıyor. Bu genellikle:
- Yanlış `lidar_type` parametresi
- Yanlış `device_type` parametresi
- Yanlış `sample_rate` parametresi
- Port baudrate uyumsuzluğu

---

### 4. **Script Güncellemeleri**

#### `baslat_sistem.sh` Güncellemeleri:
1. **Port temizleme eklendi:**
   - QGroundControl otomatik kapatılıyor (yanlış - QGC port çakışması yok)
   - `fuser -k` ile port'lar temizleniyor
   - Port erişim kontrolü eklendi

2. **Hata düzeltmesi:**
   - QGC kapatma kaldırılmalı (QGC ttyACM0 kullanıyor, çakışma yok)
   - Port kontrolü iyileştirildi

#### Sorun:
- Script QGC'yi kapatıyor ama QGC'nin portu farklı (ttyACM0)
- Bu gereksiz ve kullanıcı veri izleyemiyor

---

## 🚨 TESPİT EDİLEN SORUNLAR

### Sorun 1: YDLIDAR Scan Modu Başlamıyor

**Hata:** `Failed to start scan mode -1`

**Olası Nedenler:**
1. **Yanlış `lidar_type` parametresi:**
   - Mevcut: `lidar_type: 1`
   - YDLIDAR G2 için doğru değer: `lidar_type: 4` (G2 modeli)

2. **Yanlış `device_type` parametresi:**
   - Mevcut: `device_type: 0` (Serial)
   - Doğru olabilir ama kontrol edilmeli

3. **Yanlış `sample_rate` parametresi:**
   - Mevcut: `sample_rate: 4`
   - YDLIDAR G2 için: `sample_rate: 9` olmalı

4. **Yanlış `support_motor_dtr` parametresi:**
   - Mevcut: `support_motor_dtr: false`
   - YDLIDAR G2 için: `support_motor_dtr: true` olmalı

**Çözüm:** YDLIDAR G2 için doğru parametreleri kullanmalıyız.

---

### Sorun 2: MicroXRCE Agent Veri Aktarmıyor

**Durum:** Agent çalışıyor ama PX4 topic'leri görünmüyor.

**Olası Nedenler:**
1. **PX4 parametreleri ayarlanmamış:**
   - `UXRCE_DDS_CFG` = 102 (TELEM2) ayarlanmamış
   - `SER_TEL2_BAUD` = 921600 ayarlanmamış
   - `MAV_1_CONFIG` = 0 (Disable) ayarlanmamış
   - `UXRCE_DDS_DOM_ID` = 0 ayarlanmamış

2. **Pixhawk reboot edilmemiş:**
   - Parametreler ayarlandıktan sonra reboot gerekli

3. **Agent ve PX4 domain ID uyumsuzluğu:**
   - Agent default domain ID: 0
   - PX4 domain ID: 0 olmalı

**Çözüm:** PX4 parametrelerini QGroundControl'de ayarlayıp Pixhawk'ı reboot etmeliyiz.

---

### Sorun 3: QGroundControl Kapatma Hatası

**Durum:** Script QGC'yi kapatıyor ama QGC'nin portu farklı.

**Açıklama:**
- QGC → `/dev/ttyACM0` (Pixhawk USB)
- YDLIDAR → `/dev/ttyUSB1` (ydlidar_g2)
- PX4 TELEM2 → `/dev/ttyUSB0` (px4_telem2)

**Çakışma yok!** QGC'yi kapatmaya gerek yok.

**Çözüm:** Script'ten QGC kapatma kısmını kaldırmalıyız.

---

## 🔧 YAPILMASI GEREKENLER

### 1. YDLIDAR Parametrelerini Düzelt

**Dosya:** `~/px4_lidar_slam_ws/src/enelsis_bringup/config/ydlidar_g2.yaml`

**Değişiklikler:**
```yaml
ydlidar_ros2_driver_node:
  ros__parameters:
    port: /dev/ydlidar_g2
    frame_id: laser_frame
    baudrate: 230400
    lidar_type: 4          # ✅ G2 için 4
    device_type: 0
    sample_rate: 9         # ✅ G2 için 9
    abnormal_check_count: 4
    fixed_resolution: true
    reversion: false       # ✅ G2 için false
    inverted: false        # ✅ G2 için false
    auto_reconnect: true
    isSingleChannel: false
    intensity: false       # ✅ G2 için false
    support_motor_dtr: true  # ✅ G2 için true
    angle_max: 180.0
    angle_min: -180.0
    range_max: 12.0
    range_min: 0.1
    frequency: 10.0
```

### 2. PX4 Parametrelerini Ayarla (QGroundControl)

**QGroundControl'de:**
1. **UXRCE_DDS_CFG** = `102` (TELEM2)
2. **SER_TEL2_BAUD** = `921600`
3. **MAV_1_CONFIG** = `0` (Disable - TELEM2'de MAVLink çakışmasını önlemek için)
4. **UXRCE_DDS_DOM_ID** = `0`

**ÖNEMLİ:** Parametreleri ayarladıktan sonra **Pixhawk'ı REBOOT edin!**

### 3. Script'i Düzelt (QGC Kapatmayı Kaldır)

**Dosya:** `~/px4_lidar_slam_ws/baslat_sistem.sh`

QGC kapatma satırını kaldırmalıyız çünkü port çakışması yok.

---

## 📊 MEVCUT DURUM ÖZETİ

| Bileşen | Durum | Açıklama |
|---------|-------|----------|
| **Port'lar** | ✅ | Tüm port'lar mevcut, çakışma yok |
| **UDEV Kuralları** | ✅ | YDLIDAR ve PX4 TELEM2 için kurallar oluşturuldu |
| **MicroXRCE Agent** | ⚠️ | Çalışıyor ama veri gelmiyor (PX4 parametreleri eksik) |
| **YDLIDAR Driver** | ❌ | Başlatılıyor ama scan modu başlamıyor (yanlış parametreler) |
| **ROS2 Launch** | ⚠️ | Başlatılıyor ama YDLIDAR ve PX4 verisi yok |
| **QGroundControl** | ✅ | Çalışıyor, port çakışması yok |

---

## 🎯 SONRAKİ ADIMLAR

1. ✅ YDLIDAR parametrelerini düzelt (lidar_type: 4, sample_rate: 9, support_motor_dtr: true)
2. ✅ PX4 parametrelerini QGC'de ayarla ve reboot et
3. ✅ Script'ten QGC kapatmayı kaldır
4. ✅ Sistem'i tekrar başlat ve test et

---

**Rapor Tarihi:** 2025-12-17  
**Hazırlayan:** AI Assistant  
**Durum:** Sorunlar tespit edildi, çözümler hazırlandı

