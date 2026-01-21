# 📋 SİSTEM DETAYLI DOKÜMANTASYON - MEVCUT DURUM VE HATALAR

**Tarih:** 2025-12-25  
**ROS2 Humble | PX4 Autopilot | 2D LiDAR SLAM | RF2O + IMU Fusion**

---

## 🏗️ SİSTEM MİMARİSİ

### Genel Bakış
Sistem, Pixhawk 6X Holybro'dan IMU verisi alarak RF2O laser odometry ile birleştiren, EKF ile sensor fusion yapan ve SLAM Toolbox ile haritalama gerçekleştiren bir ROS2 sistemidir.

### Bağlantı Şeması
```
Pixhawk 6X (PX4) 
    ↓ (TELEM2 - Serial 921600 baud)
MicroXRCEAgent (PC tarafı)
    ↓ (uXRCE-DDS, Domain ID: 0)
ROS2 DDS Domain
    ↓ (/fmu/out/sensor_combined, /fmu/out/vehicle_attitude)
PX4 IMU Bridge (px4_to_imu_bridge)
    ↓ (/imu/data)
Covariance Fixer
    ↓ (/imu/data_cov)
EKF Filter (robot_localization)
    ↓ (/odometry/filtered + TF: odom → base_link)
SLAM Toolbox
    ↓ (/map + TF: map → odom)
```

---

## 🔌 BAĞLANTI KATMANI

### 1. MicroXRCEAgent

**Konum:** PC tarafı (`baslat_sistem.sh` içinde başlatılıyor)

**Komut:**
```bash
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

**Parametreler:**
- Transport: `serial` (SERIAL transport kullanılıyor)
- Port: `/dev/px4_telem2` (symlink → `/dev/ttyUSB2` veya `/dev/ttyUSB1`)
- Baudrate: `921600` (PX4 `SER_TEL2_BAUD` ile eşleşmeli)
- Verbose: `-v 6` (detaylı log)
- **NOT:** `--discovery` flag'i kullanılmıyor (SERIAL transport'ta desteklenmiyor)

**Bekleme Süreleri:**
- Agent başlatıldıktan sonra: `20 saniye` (PX4 handshake için)
- PX4 topic kontrolü öncesi: `5 saniye` (ek handshake bekleme)
- **Toplam bekleme:** `25 saniye`

**Mevcut Durum:**
- Agent process çalışıyor
- Agent log'larında veri alışverişi görünüyor (send_message, recv_message)
- **bu:agent_publisher_count_zero** - PX4 topic'lerinde Publisher count: 0
- **bu:agent_ros2_domain_not_publishing** - Agent PX4 ile haberleşiyor ama ROS2 DDS domain'ine topic'leri yayınlamıyor

**Hatalar:**
- **bu:agent_publisher_count_zero** - Agent bağlı görünüyor ama ROS2'de publisher yok
- **bu:agent_topic_discovery_failed** - Agent topic discovery tamamlanmamış olabilir
- **bu:agent_handshake_incomplete** - Agent-PX4 handshake tamamlanmamış olabilir

---

### 2. PX4 uxrce_dds_client

**Konum:** Pixhawk 6X içinde (PX4 firmware)

**Başlatma:** PX4 boot sırasında otomatik başlıyor (parametreler doğruysa)

**Parametreler (QGC'de kontrol edilmeli):**
- `UXRCE_DDS_CFG = 102` (TELEM2 portu)
- `SER_TEL2_BAUD = 921600` (MicroXRCEAgent ile aynı)
- `MAV_1_CONFIG = 0` (TELEM2'de MAVLink kapalı)
- `UXRCE_DDS_DOM_ID = 0` (ROS2 domain ID ile eşleşmeli)

**Durum Kontrolü:**
```bash
# QGC → MAVLink Console → nsh
uxrce_dds_client status
```

**Beklenen Çıktı:**
```
Status: connected
Transport: serial
Device: /dev/ttyS4
Baudrate: 921600
Publications: 13 (outgoing)
Subscriptions: 13 (incoming)
TX: >0 B/s
RX: >0 B/s
```

**Mevcut Durum:**
- QGC'de "connected" görünüyor
- Publications: 13 (outgoing) görünüyor
- TX: >0 B/s görünüyor
- **bu:px4_topics_not_reaching_ros2** - PX4 topic'leri ROS2'ye ulaşmıyor

**Hatalar:**
- **bu:px4_topics_not_reaching_ros2** - PX4 topic'leri yayınlanıyor ama ROS2'de görünmüyor
- **bu:px4_agent_handshake_incomplete** - PX4-Agent handshake tamamlanmamış olabilir

---

### 3. PX4 Topic'leri

**Beklenen Topic'ler:**
- `/fmu/out/sensor_combined` (px4_msgs/msg/SensorCombined)
- `/fmu/out/vehicle_attitude` (px4_msgs/msg/VehicleAttitude)
- `/fmu/out/vehicle_odometry` (px4_msgs/msg/VehicleOdometry)
- `/fmu/out/obstacle_distance` (px4_msgs/msg/ObstacleDistance)
- Diğer PX4 topic'leri...

**QoS Profili:**
- Reliability: `BEST_EFFORT`
- Durability: `VOLATILE`
- History: `KEEP_LAST`
- Depth: `10`

**Mevcut Durum:**
- Topic'ler ROS2'de görünüyor (`ros2 topic list` ile)
- **bu:topic_publisher_count_zero** - Publisher count: 0
- **bu:topic_no_data** - Topic'lerden veri gelmiyor

**Hatalar:**
- **bu:topic_publisher_count_zero** - Topic'ler var ama publisher yok
- **bu:topic_no_data** - Topic'lerden veri gelmiyor
- **bu:topic_qos_mismatch** - QoS profilleri eşleşmeyebilir (ama BEST_EFFORT doğru)

---

## 🔄 VERİ AKIŞI KATMANI

### 1. PX4 IMU Bridge (px4_to_imu_bridge)

**Konum:** `src/enelsis_px4_bridge/enelsis_px4_bridge/px4_to_imu_bridge.py`

**Launch Dosyası:** `src/enelsis_bringup/launch/full_mapping.launch.py`

**Input Topic'ler:**
- `/fmu/out/vehicle_attitude` (px4_msgs/msg/VehicleAttitude)
- `/fmu/out/sensor_combined` (px4_msgs/msg/SensorCombined)

**Output Topic:**
- `/imu/data` (sensor_msgs/msg/Imu, frame_id: `imu_link`)

**QoS Profili:**
- Reliability: `BEST_EFFORT` (PX4 topic'leri ile eşleşiyor)
- Durability: `VOLATILE`
- History: `KEEP_LAST`
- Depth: `10`

**Çalışma Mantığı:**
1. `cb_att()` callback'i: `VehicleAttitude.q` (quaternion) alır → `self.last_q` saklar
2. `cb_sc()` callback'i: `SensorCombined.gyro_rad` ve `SensorCombined.accelerometer_m_s2` alır → `self.last_gyro` ve `self.last_accel` saklar
3. `publish_imu()` timer callback'i (100 Hz): Son alınan verileri `sensor_msgs/Imu` formatına çevirir ve yayınlar
4. Eğer veri yoksa (None), covariance'ı -1.0 yapar (invalid işareti)

**Bağımlılıklar:**
- PX4 topic'lerinden veri gelmeli (`/fmu/out/sensor_combined`, `/fmu/out/vehicle_attitude`)
- Bu topic'lerin publisher'ı olmalı (MicroXRCEAgent tarafından)

**Mevcut Durum:**
- Node çalışıyor (`ros2 node list` ile görünüyor)
- Topic'lere subscribe oluyor (`ros2 node info /px4_to_imu_bridge` ile görünüyor)
- **bu:imu_bridge_no_input_data** - PX4 topic'lerinden veri gelmiyor
- **bu:imu_bridge_no_output** - `/imu/data` yayınlanmıyor (input verisi olmadığı için)

**Hatalar:**
- **bu:imu_bridge_no_input_data** - PX4 topic'lerinden veri gelmiyor
- **bu:imu_bridge_no_output** - `/imu/data` yayınlanmıyor
- **bu:imu_bridge_px4_topics_not_publishing** - PX4 topic'lerinde publisher yok

**Launch Sırası:**
- `full_mapping.launch.py` içinde `px4_imu` node'u direkt başlatılıyor (delay yok)
- RF2O'dan **önce** başlatılıyor (RF2O 5 saniye delay ile başlıyor)

---

### 2. RF2O Laser Odometry

**Konum:** `rf2o_laser_odometry` package

**Launch Dosyası:** `src/enelsis_bringup/launch/full_mapping.launch.py`

**Input Topic:**
- `/scan` (sensor_msgs/msg/LaserScan)

**Output Topic:**
- `/rf2o/odom` (nav_msgs/msg/Odometry, frame_id: `odom`, child_frame_id: `base_link`)

**Remapping:**
- `/laser_scan` → `/scan`
- `/odom_rf2o` → `/rf2o/odom`

**Başlatma Gecikmesi:**
- `TimerAction` ile **5 saniye delay** ile başlatılıyor
- **Neden:** IMU bridge'in başlaması ve topic yayınlaması için bekleme
- **bu:rf2o_delay_insufficient** - 5 saniye yeterli olmayabilir (IMU verisi gelmeyebilir)

**TF Yayınlama:**
- `publish_tf: false` (EKF ile çakışmayı önlemek için)
- RF2O TF yayınlamıyor, sadece odometry yayınlıyor

**Mevcut Durum:**
- Node çalışıyor
- `/scan` topic'inden veri alıyor (LiDAR çalışıyor)
- `/rf2o/odom` yayınlıyor
- **bu:rf2o_imu_dependency** - RF2O IMU verisini beklemiyor (sadece delay ile başlatılıyor)

**Hatalar:**
- **bu:rf2o_delay_insufficient** - 5 saniye delay yeterli olmayabilir
- **bu:rf2o_imu_dependency** - RF2O IMU verisini gerçekten beklemiyor (sadece delay)

---

### 3. Covariance Fixer

**Konum:** `src/enelsis_bringup/scripts/cov_fixer.py`

**Launch Dosyası:** `src/enelsis_bringup/launch/full_mapping.launch.py`

**Input Topic'ler:**
- `/rf2o/odom` (nav_msgs/msg/Odometry)
- `/imu/data` (sensor_msgs/msg/Imu)

**Output Topic'ler:**
- `/rf2o/odom_cov` (nav_msgs/msg/Odometry, covariance düzeltilmiş)
- `/imu/data_cov` (sensor_msgs/msg/Imu, covariance düzeltilmiş)

**Çalışma Mantığı:**
- RF2O ve IMU covariance matrislerini kontrol eder
- 0 olan covariance değerlerini makul değerlerle doldurur
- EKF'nin covariance'ları doğru kullanması için gerekli

**Bağımlılıklar:**
- `/rf2o/odom` yayınlanmalı
- `/imu/data` yayınlanmalı

**Mevcut Durum:**
- Script çalışıyor
- **bu:cov_fixer_no_input** - Input topic'lerden veri gelmiyor olabilir

**Hatalar:**
- **bu:cov_fixer_no_input** - Input topic'lerden veri gelmiyor
- **bu:cov_fixer_no_output** - Output topic'ler yayınlanmıyor

---

### 4. EKF Filter (robot_localization)

**Konum:** `robot_localization` package, `ekf_node` executable

**Launch Dosyası:** `src/enelsis_bringup/launch/full_mapping.launch.py`

**Config Dosyası:** `src/enelsis_bringup/config/ekf.yaml`

**Input Topic'ler:**
- `/rf2o/odom_cov` (nav_msgs/msg/Odometry) - `odom0`
- `/imu/data_cov` (sensor_msgs/msg/Imu) - `imu0`

**Output Topic:**
- `/odometry/filtered` (nav_msgs/msg/Odometry)

**TF Yayınlama:**
- `publish_tf: true`
- TF: `odom` → `base_link`

**EKF Config Özeti:**
- `frequency: 80.0` Hz
- `sensor_timeout: 0.2` saniye
- `two_d_mode: true`
- `world_frame: odom` (KRİTİK: map değil!)
- `odom0: /rf2o/odom_cov` - x, y, vx, vy fuse ediliyor (yaw, vyaw KAPALI)
- `imu0: /imu/data_cov` - vyaw fuse ediliyor (yaw KAPALI, imu0_relative: true)

**Bağımlılıklar:**
- `/rf2o/odom_cov` yayınlanmalı
- `/imu/data_cov` yayınlanmalı
- **bu:ekf_imu_dependency** - EKF IMU verisini bekliyor ama gerçekten bekliyor mu?

**Mevcut Durum:**
- Node çalışıyor
- **bu:ekf_no_imu_data** - IMU verisi gelmiyor
- **bu:ekf_no_odom_data** - RF2O odometry verisi gelmiyor olabilir
- **bu:ekf_sensor_timeout** - Sensor timeout olabilir (0.2 saniye)

**Hatalar:**
- **bu:ekf_no_imu_data** - IMU verisi gelmiyor
- **bu:ekf_no_odom_data** - RF2O odometry verisi gelmiyor
- **bu:ekf_sensor_timeout** - Sensor timeout (0.2 saniye içinde veri gelmezse)
- **bu:ekf_imu_dependency** - EKF IMU verisini bekliyor ama gerçekten bekliyor mu?

**Launch Sırası:**
- `cov_fixer`'dan sonra başlatılıyor
- IMU verisi gelmese bile başlatılıyor (EKF kendi timeout mekanizması var)

---

### 5. SLAM Toolbox

**Konum:** `slam_toolbox` package, `async_slam_toolbox_node` executable

**Launch Dosyası:** `src/enelsis_bringup/launch/full_mapping.launch.py`

**Config Dosyası:** `src/enelsis_bringup/config/slam_toolbox.yaml`

**Input Topic'ler:**
- `/scan` (sensor_msgs/msg/LaserScan)
- TF: `odom` → `base_link` (EKF'den)

**Output Topic:**
- `/map` (nav_msgs/msg/OccupancyGrid)

**TF Yayınlama:**
- TF: `map` → `odom`

**Bağımlılıklar:**
- `/scan` yayınlanmalı (LiDAR'dan)
- TF: `odom` → `base_link` yayınlanmalı (EKF'den)

**Mevcut Durum:**
- Node çalışıyor
- `/scan` verisi geliyor
- **bu:slam_no_odom_tf** - EKF'den `odom` → `base_link` TF gelmiyor olabilir

**Hatalar:**
- **bu:slam_no_odom_tf** - EKF'den `odom` → `base_link` TF gelmiyor
- **bu:slam_no_scan** - `/scan` verisi gelmiyor (ama LiDAR çalışıyor)

---

## 📊 LAUNCH SIRASI VE BAĞIMLILIKLAR

### Launch Dosyası: `full_mapping.launch.py`

**Başlatma Sırası:**
1. `robot_state_publisher` - Static TF'leri yayınlar (hemen başlar)
2. `ydlidar` - `/scan` yayınlar (hemen başlar)
3. `px4_imu` - `/imu/data` yayınlar (hemen başlar, **AMA PX4 topic'lerinden veri gelmiyor**)
4. `rf2o_delayed` - `/rf2o/odom` yayınlar (**5 saniye delay** ile başlar)
5. `cov_fixer` - Covariance düzeltir (hemen başlar)
6. `ekf` - `/odometry/filtered` + TF yayınlar (hemen başlar, **AMA IMU verisi gelmiyor**)
7. `slam` - `/map` + TF yayınlar (hemen başlar, **AMA EKF'den TF gelmiyor olabilir**)
8. `rviz` - Görselleştirme (hemen başlar)

**Kritik Bağımlılıklar:**
- **bu:launch_no_dependency_check** - Launch dosyası bağımlılıkları kontrol etmiyor
- **bu:launch_imu_not_ready** - IMU bridge başlıyor ama PX4 topic'lerinden veri gelmiyor
- **bu:launch_rf2o_delay_insufficient** - RF2O 5 saniye delay ile başlıyor ama IMU verisi gelmeyebilir
- **bu:launch_ekf_starts_without_imu** - EKF IMU verisi olmadan başlıyor

---

## 🔍 HATA ÖZETİ

### Bağlantı Katmanı Hataları:
- **bu:agent_publisher_count_zero** - Agent PX4 topic'lerinde publisher yok
- **bu:agent_ros2_domain_not_publishing** - Agent ROS2 DDS domain'ine yayınlamıyor
- **bu:agent_topic_discovery_failed** - Agent topic discovery tamamlanmamış
- **bu:agent_handshake_incomplete** - Agent-PX4 handshake tamamlanmamış
- **bu:px4_topics_not_reaching_ros2** - PX4 topic'leri ROS2'ye ulaşmıyor
- **bu:px4_agent_handshake_incomplete** - PX4-Agent handshake tamamlanmamış

### Veri Akışı Hataları:
- **bu:topic_publisher_count_zero** - Topic'ler var ama publisher yok
- **bu:topic_no_data** - Topic'lerden veri gelmiyor
- **bu:imu_bridge_no_input_data** - IMU bridge PX4 topic'lerinden veri alamıyor
- **bu:imu_bridge_no_output** - IMU bridge `/imu/data` yayınlamıyor
- **bu:imu_bridge_px4_topics_not_publishing** - PX4 topic'lerinde publisher yok

### Bağımlılık Hataları:
- **bu:rf2o_delay_insufficient** - RF2O 5 saniye delay yeterli olmayabilir
- **bu:rf2o_imu_dependency** - RF2O IMU verisini gerçekten beklemiyor
- **bu:ekf_no_imu_data** - EKF IMU verisi alamıyor
- **bu:ekf_no_odom_data** - EKF RF2O odometry verisi alamıyor
- **bu:ekf_sensor_timeout** - EKF sensor timeout
- **bu:ekf_imu_dependency** - EKF IMU verisini bekliyor ama gerçekten bekliyor mu?
- **bu:slam_no_odom_tf** - SLAM EKF'den TF alamıyor

### Launch Sırası Hataları:
- **bu:launch_no_dependency_check** - Launch dosyası bağımlılıkları kontrol etmiyor
- **bu:launch_imu_not_ready** - IMU bridge başlıyor ama veri gelmiyor
- **bu:launch_rf2o_delay_insufficient** - RF2O delay yeterli olmayabilir
- **bu:launch_ekf_starts_without_imu** - EKF IMU verisi olmadan başlıyor

---

## 📝 NOTLAR

### Bekleme Mekanizmaları:
1. **MicroXRCEAgent:** 20 saniye + 5 saniye = 25 saniye toplam bekleme
2. **RF2O:** 5 saniye delay (TimerAction ile)
3. **EKF:** Sensor timeout 0.2 saniye (config'de)

### Gerçek Bağımlılıklar:
- **IMU Bridge → PX4 Topic'leri:** Gerçek bağımlılık var (subscribe ediyor)
- **RF2O → IMU:** Gerçek bağımlılık YOK (sadece delay var)
- **EKF → IMU:** Gerçek bağımlılık var (subscribe ediyor, ama timeout var)
- **EKF → RF2O:** Gerçek bağımlılık var (subscribe ediyor, ama timeout var)
- **SLAM → EKF TF:** Gerçek bağımlılık var (TF bekliyor)

### Eksik Kontroller:
- Launch dosyası node'ların gerçekten çalıştığını kontrol etmiyor
- Launch dosyası topic'lerin yayınlandığını kontrol etmiyor
- Launch dosyası bağımlılıkları gerçekten beklemiyor (sadece delay var)

---

**Son Güncelleme:** 2025-12-25  
**Durum:** Mevcut sistem durumu ve hatalar dokümante edildi

