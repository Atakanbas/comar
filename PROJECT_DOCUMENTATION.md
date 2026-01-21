# PX4-Autopilot Custom Modules ve Sorunlar Dokümantasyonu

## Proje Özeti

Bu dokümantasyon, PX4-Autopilot projesine eklenen özel modüller, yapılan değişiklikler, karşılaşılan hatalar ve mevcut sorunları detaylı olarak açıklar.

---

## 1. Eklenen Özel Modüller

### 1.1. rover_lidar_guard Modülü

**Konum:** `/home/ati/PX4-Autopilot/src/modules/rover_lidar_guard/`

**Amaç:** Lidar tabanlı engel algılama ve koruma sistemi. Rover'ın önünde ve yanlarında engel tespit edildiğinde durdurma/uyarı mekanizması sağlar.

**Dosya Yapısı:**
- `rover_lidar_guard.cpp` - Ana modül implementasyonu
- `rover_lidar_guard.h` - Header dosyası
- `rover_lidar_guard_pins.h` - Hardware pin tanımlamaları
- `module.yaml` - Parametre tanımlamaları (15 parametre)
- `CMakeLists.txt` - Build konfigürasyonu
- `Kconfig` - Kconfig konfigürasyonu

**Parametreler (RLG_* prefix):**
1. `RLG_ENABLE` - Modülü aktif/pasif yapar
2. `RLG_PWM_DRIVE_US` - Sürüş için PWM değeri (mikrosaniye)
3. `RLG_PWM_STOP_US` - Durdurma için PWM değeri (mikrosaniye)
4. `RLG_STOP_CM_CNT` - Ön engel durdurma mesafesi (cm)
5. `RLG_CLR_CM_CNT` - Ön engel temizlenme mesafesi (cm)
6. `RLG_STOP_CM_SIDE` - Yan engel durdurma mesafesi (cm)
7. `RLG_TIMEOUT_MS` - Lidar veri timeout süresi (ms)
8. `RLG_DEBOUNCE_MS` - Debounce süresi (ms)
9. `RLG_FAIL_NO_DATA` - Veri yoksa failsafe davranışı
10. `RLG_DEBUG` - Debug modu
11. `RLG_MODE` - Çalışma modu
12. `RLG_BRK_ACT_LVL` - Fren aktif seviyesi
13. `RLG_PWM_RAMP_MS` - PWM rampa süresi (ms)
14. `RLG_CNTR_HALF_AN` - Merkez yarım açı
15. `RLG_MIN_VAL_BIN` - Minimum geçerli bin değeri

**Kod Yapısı:**
- `RoverLidarGuard` sınıfı: `ModuleBase` ve `ModuleParams`'dan türetilmiş
- `ScheduledWorkItem` kullanarak periyodik çalışma
- uORB topic'leri: `obstacle_distance` subscription, `vehicle_command` publication
- GPIO kontrolü: Movement, Brake, Direction, Steer pin'leri
- State machine: IDLE, WARNING, STOP, CLEAR states

**Bağımlılıklar:**
- `px4_work_queue` - ScheduledWorkItem için
- `uorb` - uORB messaging için

**Build Konfigürasyonu:**
- `boards/px4/fmu-v6x/default.px4board`: `CONFIG_MODULES_ROVER_LIDAR_GUARD=y`

---

### 1.2. dir_out Modülü

**Konum:** `/home/ati/PX4-Autopilot/src/modules/dir_out/`

**Amaç:** RC (Radio Control) input'larını PWM direction output'a çevirir. Throttle ve Roll kanallarını kullanarak sürüş yönü ve direksiyon kontrolü sağlar.

**Dosya Yapısı:**
- `dir_out.cpp` - Ana modül implementasyonu
- `dir_out.h` - Header dosyası
- `module.yaml` - Parametre tanımlamaları (16 parametre)
- `CMakeLists.txt` - Build konfigürasyonu
- `Kconfig` - Kconfig konfigürasyonu
- `README.md` - Dokümantasyon

**Parametreler:**

**Drive Direction (Throttle) Parametreleri (DIR_* prefix):**
1. `DIR_RC_MAP_THR` - Throttle için RC kanal mapping'i
2. `DIR_OUT_BUS` - PWM output bus numarası
3. `DIR_OUT_CH` - PWM output channel numarası
4. `DIR_DB_US` - Deadband değeri (mikrosaniye)
5. `DIR_HIGH_PWM` - Yüksek PWM değeri
6. `DIR_LOW_PWM` - Düşük PWM değeri
7. `DIR_SW_DELAY` - Switch delay süresi (ms)
8. `DIR_POLARITY` - PWM polaritesi

**Steer Direction (Roll) Parametreleri (SDIR_* prefix):**
1. `SDIR_RC_MAP` - Roll için RC kanal mapping'i
2. `SDIR_OUT_BUS` - PWM output bus numarası
3. `SDIR_OUT_CH` - PWM output channel numarası
4. `SDIR_DB_US` - Deadband değeri (mikrosaniye)
5. `SDIR_HIGH_PWM` - Yüksek PWM değeri
6. `SDIR_LOW_PWM` - Düşük PWM değeri
7. `SDIR_SW_DELAY` - Switch delay süresi (ms)
8. `SDIR_POLARITY` - PWM polaritesi

**Kod Yapısı:**
- `DirOut` sınıfı: `ModuleBase` ve `ModuleParams`'dan türetilmiş
- `ScheduledWorkItem` kullanarak periyodik çalışma
- uORB topic'leri: `manual_control_setpoint` subscription, `actuator_controls` publication
- GPIO kontrolü: Movement, Brake, Direction, Steer pin'leri
- Gear state machine: NEUTRAL, DRIVE, REVERSE states

**Bağımlılıklar:**
- `px4_work_queue` - ScheduledWorkItem için
- `uorb` - uORB messaging için

**Build Konfigürasyonu:**
- `boards/px4/fmu-v6x/default.px4board`: `CONFIG_MODULES_DIR_OUT=y`

---

## 2. uxrce_dds_client Modülü Değişiklikleri

### 2.1. obstacle_distance Topic Eklendi

**Dosya:** `src/modules/uxrce_dds_client/dds_topics.yaml`

**Değişiklik:**
```yaml
publications:
  # ... mevcut topic'ler ...
  - topic: /fmu/out/obstacle_distance
    type: px4_msgs::msg::ObstacleDistance
```

**Amaç:** Pixhawk'tan DDS üzerinden `obstacle_distance` verilerini göndermek için.

**İlişkili Kod:**
- `dds_topics.h.em` - Template dosyası, bu topic'i `SendTopicsSubs` struct'ına ekler
- `rover_lidar_guard` modülü `obstacle_distance` topic'ini publish ediyor
- DDS üzerinden ROS2/DDS agent'a gönderiliyor

---

### 2.2. vehicle_angular_velocity Topic Aktif Edildi

**Dosya:** `src/modules/uxrce_dds_client/dds_topics.yaml`

**Değişiklik:**
```yaml
# Önceki hali (yorum satırı):
# - topic: /fmu/out/vehicle_angular_velocity
#   type: px4_msgs::msg::VehicleAngularVelocity

# Yeni hali (aktif):
- topic: /fmu/out/vehicle_angular_velocity
  type: px4_msgs::msg::VehicleAngularVelocity
```

**Amaç:** RViz'de hareket görselleştirmesi için açısal hız verilerini DDS üzerinden göndermek.

**İlişkili Kod:**
- `src/modules/sensors/vehicle_angular_velocity/VehicleAngularVelocity.cpp` - Bu topic'i publish ediyor
- `msg/VehicleAngularVelocity.msg` - Topic mesaj tanımı
- RViz'de araç hareketi için gerekli

---

### 2.3. print_status() Fonksiyonu Geliştirildi

**Dosya:** `src/modules/uxrce_dds_client/uxrce_dds_client.cpp`

**Değişiklikler:**

**Header dosyasına eklenenler (`uxrce_dds_client.h`):**
```cpp
const Transport _transport;
const int _baudrate;
static const uint8_t DEVICE_MAX_LENGTH = 32;
char _device[DEVICE_MAX_LENGTH];
```

**Constructor'a eklenenler:**
```cpp
UxrceddsClient::UxrceddsClient(...) :
    _transport(transport), _baudrate(baudrate)
{
    if (device) {
        strncpy(_device, device, DEVICE_MAX_LENGTH - 1);
        _device[DEVICE_MAX_LENGTH - 1] = '\0';
    } else {
        _device[0] = '\0';
    }
}
```

**print_status() fonksiyonu:**
```cpp
int UxrceddsClient::print_status()
{
    PX4_INFO("Status: %s", _connected ? "connected" : "disconnected");

    // Transport information
    if (_transport == Transport::Serial) {
        PX4_INFO("Transport: serial");
        if (_device[0] != '\0') {
            PX4_INFO("  Device: %s", _device);
        }
        if (_baudrate > 0) {
            PX4_INFO("  Baudrate: %d", _baudrate);
        }
    } else if (_transport == Transport::Udp) {
        PX4_INFO("Transport: udp");
        PX4_INFO("  Agent IP: %s", _agent_ip);
        PX4_INFO("  Agent port: %s", _port);
    }

    // Parameters
    PX4_INFO("Parameters:");
    PX4_INFO("  Domain ID: %ld", (long)_param_xrce_dds_dom_id.get());
    PX4_INFO("  Session Key: %ld", (long)_param_xrce_key.get());
    if (_client_namespace) {
        PX4_INFO("  Namespace: %s", _client_namespace);
    }
    if (_localhost_only) {
        PX4_INFO("  Localhost only: yes");
    }
    if (_custom_participant) {
        PX4_INFO("  Custom participant: yes");
    }

    // Topic counts
    PX4_INFO("Topics:");
    PX4_INFO("  Publications: 13 (outgoing)");
    PX4_INFO("  Subscriptions: 13 (incoming)");

    // Connection statistics
    if (_connected) {
        PX4_INFO("Data rates:");
        PX4_INFO("  TX: %i B/s", _last_payload_tx_rate);
        PX4_INFO("  RX: %i B/s", _last_payload_rx_rate);
        if (_subs) {
            PX4_INFO("  Total payload sent: %lu bytes", (unsigned long)_subs->num_payload_sent);
        }
        if (_pubs) {
            PX4_INFO("  Total payload received: %lu bytes", (unsigned long)_pubs->num_payload_received);
        }
    }

    return 0;
}
```

**Amaç:** `uxrce_dds_client status` komutunda daha detaylı bilgi göstermek.

**İlişkili Parametreler:**
- `UXRCE_DDS_DOM_ID` - DDS domain ID (varsayılan: 0)
- `UXRCE_DDS_KEY` - Session key (varsayılan: 1)
- `UXRCE_DDS_CFG` - Port konfigürasyonu (TELEM2 için: 102)
- `SER_TEL2_BAUD` - TELEM2 baudrate (varsayılan: 921600)

---

## 3. uxrce_dds_client TELEM2 Port Konfigürasyonu

### 3.1. Parametreler

**TELEM2 Portu için:**
- `UXRCE_DDS_CFG = 102` - TELEM2 port index (102 = TELEM2)
- `SER_TEL2_BAUD = 921600` - Baudrate
- `MAV_1_CONFIG = 0` - TELEM2'deki MAVLink'i devre dışı bırakmak için (çakışmayı önlemek)

**DDS Parametreleri:**
- `UXRCE_DDS_DOM_ID = 0` - Domain ID
- `UXRCE_DDS_KEY = 1` - Session key

**İlişkili Kod:**
- `src/modules/uxrce_dds_client/module.yaml` - Serial config tanımı
- `Tools/serial/generate_config.py` - Port index tanımları (TEL2 = 102)
- `src/modules/uxrce_dds_client/uxrce_dds_client.cpp` - Serial transport implementasyonu

---

## 4. QGroundControl Kapanma Önleme Parametreleri

### 4.1. Timeout Parametreleri

**GCS Bağlantı Kaybı:**
- `COM_DL_LOSS_T = 30.0` - GCS bağlantı kaybı timeout'u (saniye, varsayılan: 10.0)

**Onboard Computer Bağlantı Kaybı:**
- `COM_OBC_LOSS_T = 30.0` - Onboard computer bağlantı kaybı timeout'u (saniye, varsayılan: 5.0)

**Radio Timeout:**
- `MAV_RADIO_TOUT = 30` - Radio timeout (saniye, varsayılan: 5)

**Offboard Bağlantı Kaybı:**
- `COM_OF_LOSS_T = 5.0` - Offboard bağlantı kaybı timeout'u (saniye, varsayılan: 1.0)

**İlişkili Kod:**
- `src/modules/commander/Commander.cpp` - Timeout kontrolleri
- `src/modules/commander/commander_params.c` - Parametre tanımları
- `src/modules/mavlink/mavlink_receiver.cpp` - Heartbeat kontrolleri

---

## 5. Karşılaşılan Hatalar ve Sorunlar

### 5.1. Derleme Hataları

#### Hata 1: "ninja no work to do"
**Durum:** Yeni modüller eklendikten sonra derleme yapılmaya çalışıldığında bu mesaj görüldü.

**Çözüm:** CMake cache temizlendi ve yeniden derleme yapıldı.

---

#### Hata 2: `px4_arch/gpio.h: No such file or directory`
**Dosyalar:**
- `src/modules/dir_out/dir_out.cpp`
- `src/modules/rover_lidar_guard/rover_lidar_guard.cpp`

**Hata Mesajı:**
```
fatal error: px4_arch/gpio.h: No such file or directory
```

**Çözüm:** `#include <px4_arch/gpio.h>` satırları kaldırıldı.

---

#### Hata 3: `px4_platform_common/board_dma_alloc.h: No such file or directory`
**Dosya:** `src/modules/rover_lidar_guard/rover_lidar_guard_pins.h`

**Hata Mesajı:**
```
fatal error: px4_platform_common/board_dma_alloc.h: No such file or directory
```

**Çözüm:** `#include <px4_platform_common/board_dma_alloc.h>` satırı kaldırıldı.

---

#### Hata 4: `SubscriptionInterval' in namespace 'uORB' does not name a type`
**Dosyalar:**
- `src/modules/dir_out/dir_out.h`
- `src/modules/rover_lidar_guard/rover_lidar_guard.h`

**Hata Mesajı:**
```
error: 'SubscriptionInterval' in namespace 'uORB' does not name a type
```

**Çözüm:** `#include <uORB/SubscriptionInterval.hpp>` eklendi.

---

#### Hata 5: Signed/Unsigned Comparison Warnings
**Dosyalar:**
- `src/modules/dir_out/dir_out.cpp`
- `src/modules/rover_lidar_guard/rover_lidar_guard.cpp`

**Hata Mesajı:**
```
error: comparison of integer expressions of different signedness:
'hrt_abstime' {aka 'long long unsigned int'} and 'long int'
[-Werror=sign-compare]
```

**Çözüm:**
```cpp
// Önceki hali:
if (hrt_elapsed_time(&_last_update) > _param_sw_delay.get() * 1000) {

// Yeni hali:
if (hrt_elapsed_time(&_last_update) > (hrt_abstime)(_param_sw_delay.get() * 1000)) {
```

**İlişkili Kod:**
- `dir_out.cpp`: `_param_sw_delay.get() * 1000` → `(hrt_abstime)(_param_sw_delay.get() * 1000)`
- `rover_lidar_guard.cpp`: `_param_timeout_ms.get() * 1000` → `(hrt_abstime)(_param_timeout_ms.get() * 1000)`
- `rover_lidar_guard.cpp`: `_param_debounce_ms.get() * 1000` → `(hrt_abstime)(_param_debounce_ms.get() * 1000)`

---

#### Hata 6: Unused Variable
**Dosya:** `src/modules/rover_lidar_guard/rover_lidar_guard.cpp`

**Hata Mesajı:**
```
error: unused variable 'angle_offset' [-Werror=unused-variable]
```

**Çözüm:** Kullanılmayan `angle_offset` değişkeni kaldırıldı.

---

#### Hata 7: CMakeLists.txt Hataları
**Dosyalar:**
- `src/modules/dir_out/CMakeLists.txt`
- `src/modules/rover_lidar_guard/CMakeLists.txt`

**Sorunlar:**
- `.h` dosyaları `SRCS` listesinde yer alıyordu (kaldırıldı)
- `DEPENDS` yanlış tanımlanmıştı

**Çözüm:**
```cmake
# Önceki hali:
SRCS
    dir_out.cpp
    dir_out.h
DEPENDS
    px4_platform
    uorb

# Yeni hali:
SRCS
    dir_out.cpp
DEPENDS
    px4_work_queue
    uorb
```

---

### 5.2. Runtime Hataları

#### Hata 8: RLG_* Parametreleri Görünmüyor
**Durum:** Firmware başarıyla derlendi ama NSH terminalinde `RLG_*` parametreleri görünmüyordu.

**Neden:** Yeni firmware karta flash edilmemişti.

**Çözüm:** Firmware QGroundControl veya komut satırı ile karta yüklendi.

---

#### Hata 9: IMU Sensor'lar Algılanmıyor
**Durum:** QGroundControl'de "Accelerometer sensor 0 missing" ve "Gyro sensor 0 missing" hataları görülüyor.

**NSH Terminal Çıktısı:**
```
sensors status
selected gyro: 0 (0)
validator: best: -1, prev best: -1, failsafe: NO (0 events)
selected accel: 0 (0)
validator: best: -1, prev best: -1, failsafe: NO (0 events)
```

**listener Çıktısı:**
```
listener sensor_accel -n 1
never published
listener sensor_gyro -n 1
never published
```

**Hardware Version:** V6X000008 (HW version: 0x000, HW revision: 0x008)

**Sensor Driver Denemeleri:**
```
icm42688p -R 6 -s start
ERROR [SPI_I2C] icm42688p: no instance started (no device on bus?)
icm42688p -R 12 -s start
ERROR [SPI_I2C] icm42688p: no instance started (no device on bus?)
icm42688p -R 14 -s start
ERROR [SPI_I2C] icm42688p: no instance started (no device on bus?)
icm42670p -R 10 -s start
ERROR [SPI_I2C] icm42670p: no instance started (no device on bus?)
icm20649 -R 6 -s start
ERROR [SPI_I2C] icm20649: no instance started (no device on bus?)
bmi088 -A -R 4 -s start
ERROR [SPI_I2C] bmi088: no instance started (no device on bus?)
bmi088 -G -R 4 -s start
ERROR [SPI_I2C] bmi088: no instance started (no device on bus?)
```

**SPI Bus Kontrolü:**
```
ls /dev/spi*
ls: stat failed: No such file or directory
```

**Boot Log Çıktısı:**
```
ERROR [SPI_I2C] bmi088: no instance started (no device on bus?)
ERROR [SPI_I2C] bmi088: no instance started (no device on bus?)
ERROR [SPI_I2C] icm42688p: no instance started (no device on bus?)
ERROR [SPI_I2C] icm20649: no instance started (no device on bus?)
```

**İlişkili Kod:**
- `boards/px4/fmu-v6x/src/spi.cpp` - SPI bus konfigürasyonları
- `boards/px4/fmu-v6x/src/board_config.h` - Hardware version tanımları
- `boards/px4/fmu-v6x/init/rc.board_sensors` - Sensor başlatma script'i
- `boards/px4/fmu-v6x/src/init.c` - Board initialization (SPI başlatma)

**Hardware Version Mapping:**
- V6X000008 = HW_VER_REV(0x0, 0x8) = 0x00000008
- `spi.cpp`'de V6X00 (0x00000000) tanımlı, V6X08 (0x00000008) tanımlı değil
- Bu yüzden SPI bus konfigürasyonu bulunamıyor

**Yapılan Değişiklik:**
- `board_config.h`: `V6X08` define'ı eklendi
- `board_config.h`: `BOARD_NUM_SPI_CFG_HW_VERSIONS` 11'den 12'ye çıkarıldı
- `spi.cpp`: V6X08 için V6X00'ın aynı SPI konfigürasyonu eklendi

---

#### Hata 10: IMU Verileri DDS Üzerinden Gelmiyor
**Durum:** Karşı taraftan microxrce_dds başlatılıyor, IMU verileri alınamıyor. RViz'de araç hareket etmiyor.

**Mevcut DDS Topic'leri:**
- `sensor_combined` - Publications listesinde (IMU verileri içeriyor)
- `vehicle_attitude` - Publications listesinde
- `vehicle_angular_velocity` - Yorum satırından çıkarıldı (aktif edildi)

**İlişkili Kod:**
- `src/modules/uxrce_dds_client/dds_topics.yaml` - Topic tanımları
- `src/modules/sensors/vehicle_imu/VehicleIMU.cpp` - IMU verilerini publish ediyor
- `msg/SensorCombined.msg` - sensor_combined topic mesaj tanımı
- `msg/VehicleAttitude.msg` - vehicle_attitude topic mesaj tanımı
- `msg/VehicleAngularVelocity.msg` - vehicle_angular_velocity topic mesaj tanımı

---

#### Hata 11: QGC IMU Verileri Görünmüyor
**Durum:** QGroundControl'de IMU verileri görünmüyor ve kilitlenmiş durumda.

**MAVLink Durumu:**
```
mavlink status
instance #0:
    GCS heartbeat valid
    mavlink chan: #0
    type:        USB CDC
    flow control: ON
    rates:
      tx: 1725.5 B/s
      txerr: 0.0 B/s
      rx: 46.9 B/s
      rx loss: 0.0%
    mode: Config
    Forwarding: On
    MAVLink version: 2
    transport protocol: serial (/dev/ttyACM0 @2000000)
```

**MAVLink Parametreleri:**
```
MAV_0_CONFIG = 0
```

**İlişkili Kod:**
- `src/modules/mavlink/mavlink_main.cpp` - MAVLink stream konfigürasyonları
- `src/modules/mavlink/mavlink_main.cpp` satır 1726: CONFIG mode'da `HIGHRES_IMU` stream'i 50 Hz
- `src/modules/mavlink/streams/HIGHRES_IMU.hpp` - HIGHRES_IMU stream implementasyonu

---

## 6. Mevcut Sorunlar (Çözülmemiş)

### Sorun 1: SPI Bus'ları Başlatılmamış
**Durum:** `/dev/spi*` dosyaları yok, SPI bus'ları başlatılmamış.

**Hata:** Tüm sensor driver'ları "no device on bus?" hatası veriyor.

**İlişkili Kod:**
- `boards/px4/fmu-v6x/src/init.c` satır 226, 242: `stm32_spiinitialize()` çağrılıyor
- `boards/px4/fmu-v6x/src/init.c` satır 230: `px4_platform_configure()` çağrılıyor
- `boards/px4/fmu-v6x/src/init.c` satır 232-238: `board_determine_hw_info()` hardware version'ı okuyor
- `platforms/common/spi.cpp` satır 45-67: `px4_set_spi_buses_from_hw_version()` SPI bus'ları seçiyor

**Boot Log'da Eksik:**
- "[boot] Rev 0x..." mesajı yok (board_determine_hw_info() çalışmamış olabilir)

---

### Sorun 2: IMU Sensor'lar Algılanmıyor
**Durum:** Accelerometer ve Gyro sensor'lar hiç algılanmıyor.

**Hata:** `sensor_accel` ve `sensor_gyro` topic'leri hiç publish edilmemiş.

**İlişkili Kod:**
- `src/modules/sensors/sensors.cpp` - Sensor modülü
- `src/modules/sensors/vehicle_imu/VehicleIMU.cpp` - Vehicle IMU modülü
- `src/modules/sensors/vehicle_imu/VehicleIMU.hpp` - Vehicle IMU header
- `src/modules/sensors/vehicle_angular_velocity/VehicleAngularVelocity.cpp` - Angular velocity modülü
- `boards/px4/fmu-v6x/init/rc.board_sensors` - Sensor başlatma script'i

**Calibration Parametreleri:**
- `CAL_ACC0_ID = 3407898` - Accelerometer device ID
- `CAL_GYRO0_ID = 3407898` - Gyroscope device ID
- Calibration parametreleri mevcut ama sensor'lar algılanmıyor

---

### Sorun 3: QGC IMU Verileri Görünmüyor
**Durum:** QGroundControl'de IMU verileri görünmüyor ve kilitlenmiş durumda.

**Hata:** QGC MAVLink üzerinden veri alıyor, IMU sensor'lar algılanmadığı için veri yok.

**İlişkili Kod:**
- `src/modules/mavlink/streams/HIGHRES_IMU.hpp` - HIGHRES_IMU stream
- `src/modules/mavlink/streams/SCALED_IMU.hpp` - SCALED_IMU stream
- `src/modules/mavlink/mavlink_main.cpp` satır 1726: CONFIG mode'da HIGHRES_IMU 50 Hz

---

### Sorun 4: DDS IMU Verileri Gelmiyor
**Durum:** Karşı taraftan microxrce_dds başlatılıyor ama IMU verileri alınamıyor.

**Hata:** `sensor_combined` topic'i publications listesinde ama sensor'lar algılanmadığı için veri yok.

**İlişkili Kod:**
- `src/modules/uxrce_dds_client/dds_topics.yaml` - DDS topic tanımları
- `src/modules/uxrce_dds_client/dds_topics.h.em` - Topic template
- `src/modules/sensors/vehicle_imu/VehicleIMU.cpp` - IMU verilerini publish ediyor

---

## 7. Hardware Version Mapping

### 7.1. V6X000008 Mapping

**Hardware Version:** V6X000008
- HW version: 0x000
- HW revision: 0x008
- HW_VER_REV(0x0, 0x8) = 0x00000008

**SPI Konfigürasyonu:**
- V6X08 = HW_VER_REV(0x0, 0x8) tanımlandı
- V6X00 ile aynı sensor set'i kullanılıyor:
  - SPI1: ICM20649
  - SPI2: ICM42688P
  - SPI3: BMI088 (gyro ve accel)

**İlişkili Kod:**
- `boards/px4/fmu-v6x/src/board_config.h` satır 220: `V6X00` tanımı
- `boards/px4/fmu-v6x/src/board_config.h` satır 220: `V6X08` tanımı (eklendi)
- `boards/px4/fmu-v6x/src/spi.cpp` satır 39-61: V6X00 SPI konfigürasyonu
- `boards/px4/fmu-v6x/src/spi.cpp` satır 63-85: V6X08 SPI konfigürasyonu (eklendi, V6X00 ile aynı)

---

## 8. Parametre Referansları

### 8.1. rover_lidar_guard Parametreleri

**Parametre Grubu:** Rover Lidar Guard

| Parametre | Tip | Varsayılan | Açıklama |
|-----------|-----|------------|----------|
| RLG_ENABLE | int32 | 0 | Modülü aktif/pasif yapar |
| RLG_PWM_DRIVE_US | int32 | 1500 | Sürüş için PWM değeri (mikrosaniye) |
| RLG_PWM_STOP_US | int32 | 1000 | Durdurma için PWM değeri (mikrosaniye) |
| RLG_STOP_CM_CNT | int32 | 50 | Ön engel durdurma mesafesi (cm) |
| RLG_CLR_CM_CNT | int32 | 100 | Ön engel temizlenme mesafesi (cm) |
| RLG_STOP_CM_SIDE | int32 | 30 | Yan engel durdurma mesafesi (cm) |
| RLG_TIMEOUT_MS | int32 | 500 | Lidar veri timeout süresi (ms) |
| RLG_DEBOUNCE_MS | int32 | 100 | Debounce süresi (ms) |
| RLG_FAIL_NO_DATA | int32 | 1 | Veri yoksa failsafe davranışı |
| RLG_DEBUG | int32 | 0 | Debug modu |
| RLG_MODE | int32 | 0 | Çalışma modu |
| RLG_BRK_ACT_LVL | int32 | 1 | Fren aktif seviyesi |
| RLG_PWM_RAMP_MS | int32 | 100 | PWM rampa süresi (ms) |
| RLG_CNTR_HALF_AN | float | 45.0 | Merkez yarım açı (derece) |
| RLG_MIN_VAL_BIN | int32 | 5 | Minimum geçerli bin değeri |

**İlişkili Kod:**
- `src/modules/rover_lidar_guard/rover_lidar_guard.cpp` - Parametre kullanımları
- `src/modules/rover_lidar_guard/module.yaml` - Parametre tanımları

---

### 8.2. dir_out Parametreleri

**Parametre Grubu:** Direction Output

**Drive Direction (Throttle) Parametreleri:**

| Parametre | Tip | Varsayılan | Açıklama |
|-----------|-----|------------|----------|
| DIR_RC_MAP_THR | int32 | -1 | Throttle için RC kanal mapping'i |
| DIR_OUT_BUS | int32 | 1 | PWM output bus numarası |
| DIR_OUT_CH | int32 | 1 | PWM output channel numarası |
| DIR_DB_US | int32 | 100 | Deadband değeri (mikrosaniye) |
| DIR_HIGH_PWM | int32 | 2000 | Yüksek PWM değeri |
| DIR_LOW_PWM | int32 | 1000 | Düşük PWM değeri |
| DIR_SW_DELAY | int32 | 150 | Switch delay süresi (ms) |
| DIR_POLARITY | int32 | 1 | PWM polaritesi |

**Steer Direction (Roll) Parametreleri:**

| Parametre | Tip | Varsayılan | Açıklama |
|-----------|-----|------------|----------|
| SDIR_RC_MAP | int32 | -1 | Roll için RC kanal mapping'i |
| SDIR_OUT_BUS | int32 | 1 | PWM output bus numarası |
| SDIR_OUT_CH | int32 | 0 | PWM output channel numarası |
| SDIR_DB_US | int32 | 100 | Deadband değeri (mikrosaniye) |
| SDIR_HIGH_PWM | int32 | 2000 | Yüksek PWM değeri |
| SDIR_LOW_PWM | int32 | 1000 | Düşük PWM değeri |
| SDIR_SW_DELAY | int32 | 150 | Switch delay süresi (ms) |
| SDIR_POLARITY | int32 | 1 | PWM polaritesi |

**İlişkili Kod:**
- `src/modules/dir_out/dir_out.cpp` - Parametre kullanımları
- `src/modules/dir_out/module.yaml` - Parametre tanımları

---

### 8.3. uxrce_dds_client Parametreleri

**Parametre Grubu:** UXRCE-DDS Client

| Parametre | Tip | Varsayılan | Açıklama |
|-----------|-----|------------|----------|
| UXRCE_DDS_CFG | int32 | 0 | Port konfigürasyonu (102 = TELEM2) |
| UXRCE_DDS_DOM_ID | int32 | 0 | DDS domain ID |
| UXRCE_DDS_KEY | int32 | 1 | Session key |
| UXRCE_DDS_PRT | int32 | 8888 | UDP port (ethernet için) |
| UXRCE_DDS_AG_IP | int32 | 2130706433 | Agent IP (ethernet için, 127.0.0.1) |
| SER_TEL2_BAUD | int32 | 921600 | TELEM2 baudrate |

**İlişkili Kod:**
- `src/modules/uxrce_dds_client/module.yaml` - Parametre tanımları
- `src/modules/uxrce_dds_client/uxrce_dds_client.cpp` - Parametre kullanımları
- `src/modules/uxrce_dds_client/uxrce_dds_client.h` - Parametre tanımları

---

### 8.4. QGC Kapanma Önleme Parametreleri

**Parametre Grubu:** Commander

| Parametre | Tip | Varsayılan | Önerilen | Açıklama |
|-----------|-----|------------|----------|----------|
| COM_DL_LOSS_T | float | 10.0 | 30.0 | GCS bağlantı kaybı timeout'u (saniye) |
| COM_OBC_LOSS_T | float | 5.0 | 30.0 | Onboard computer bağlantı kaybı timeout'u (saniye) |
| COM_OF_LOSS_T | float | 1.0 | 5.0 | Offboard bağlantı kaybı timeout'u (saniye) |

**Parametre Grubu:** MAVLink

| Parametre | Tip | Varsayılan | Önerilen | Açıklama |
|-----------|-----|------------|----------|----------|
| MAV_RADIO_TOUT | int32 | 5 | 30 | Radio timeout (saniye) |

**İlişkili Kod:**
- `src/modules/commander/commander_params.c` - Parametre tanımları
- `src/modules/commander/Commander.cpp` - Timeout kontrolleri
- `src/modules/mavlink/mavlink_params.c` - MAVLink parametreleri

---

## 9. DDS Topic Listesi

### 9.1. Publications (Pixhawk'tan Gönderilen)

1. `/fmu/out/collision_constraints` - `px4_msgs::msg::CollisionConstraints`
2. `/fmu/out/failsafe_flags` - `px4_msgs::msg::FailsafeFlags`
3. `/fmu/out/position_setpoint_triplet` - `px4_msgs::msg::PositionSetpointTriplet`
4. `/fmu/out/sensor_combined` - `px4_msgs::msg::SensorCombined` (IMU verileri)
5. `/fmu/out/timesync_status` - `px4_msgs::msg::TimesyncStatus`
6. `/fmu/out/vehicle_angular_velocity` - `px4_msgs::msg::VehicleAngularVelocity` (aktif edildi)
7. `/fmu/out/vehicle_attitude` - `px4_msgs::msg::VehicleAttitude`
8. `/fmu/out/vehicle_control_mode` - `px4_msgs::msg::VehicleControlMode`
9. `/fmu/out/vehicle_global_position` - `px4_msgs::msg::VehicleGlobalPosition`
10. `/fmu/out/vehicle_gps_position` - `px4_msgs::msg::SensorGps`
11. `/fmu/out/vehicle_local_position` - `px4_msgs::msg::VehicleLocalPosition`
12. `/fmu/out/vehicle_odometry` - `px4_msgs::msg::VehicleOdometry`
13. `/fmu/out/vehicle_status` - `px4_msgs::msg::VehicleStatus`
14. `/fmu/out/vehicle_trajectory_waypoint_desired` - `px4_msgs::msg::VehicleTrajectoryWaypoint`
15. `/fmu/out/obstacle_distance` - `px4_msgs::msg::ObstacleDistance` (eklendi)

**Toplam:** 15 publications

---

### 9.2. Subscriptions (Pixhawk'a Gelen)

1. `/fmu/in/offboard_control_mode` - `px4_msgs::msg::OffboardControlMode`
2. `/fmu/in/onboard_computer_status` - `px4_msgs::msg::OnboardComputerStatus`
3. `/fmu/in/obstacle_distance` - `px4_msgs::msg::ObstacleDistance`
4. `/fmu/in/sensor_optical_flow` - `px4_msgs::msg::SensorOpticalFlow`
5. `/fmu/in/telemetry_status` - `px4_msgs::msg::TelemetryStatus`
6. `/fmu/in/trajectory_setpoint` - `px4_msgs::msg::TrajectorySetpoint`
7. `/fmu/in/vehicle_attitude_setpoint` - `px4_msgs::msg::VehicleAttitudeSetpoint`
8. `/fmu/in/vehicle_mocap_odometry` - `px4_msgs::msg::VehicleOdometry`
9. `/fmu/in/vehicle_rates_setpoint` - `px4_msgs::msg::VehicleRatesSetpoint`
10. `/fmu/in/vehicle_visual_odometry` - `px4_msgs::msg::VehicleOdometry`
11. `/fmu/in/vehicle_command` - `px4_msgs::msg::VehicleCommand`
12. `/fmu/in/vehicle_trajectory_bezier` - `px4_msgs::msg::VehicleTrajectoryBezier`
13. `/fmu/in/vehicle_trajectory_waypoint` - `px4_msgs::msg::VehicleTrajectoryWaypoint`

**Toplam:** 13 subscriptions

**İlişkili Kod:**
- `src/modules/uxrce_dds_client/dds_topics.yaml` - Topic tanımları
- `src/modules/uxrce_dds_client/dds_topics.h.em` - Template dosyası
- `src/modules/uxrce_dds_client/generate_dds_topics.py` - Topic generation script'i

---

## 10. Build Konfigürasyonu

### 10.1. Board Konfigürasyonu

**Dosya:** `boards/px4/fmu-v6x/default.px4board`

**Eklenen Satırlar:**
```
CONFIG_MODULES_ROVER_LIDAR_GUARD=y
CONFIG_MODULES_DIR_OUT=y
```

**İlişkili Kod:**
- `src/modules/rover_lidar_guard/Kconfig` - Kconfig tanımı
- `src/modules/dir_out/Kconfig` - Kconfig tanımı

---

### 10.2. CMake Konfigürasyonu

**rover_lidar_guard CMakeLists.txt:**
```cmake
px4_add_module(
    MODULE modules__rover_lidar_guard
    MAIN rover_lidar_guard
    STACK_MAIN 2000
    SRCS
        rover_lidar_guard.cpp
    DEPENDS
        px4_work_queue
        uorb
)
```

**dir_out CMakeLists.txt:**
```cmake
px4_add_module(
    MODULE modules__dir_out
    MAIN dir_out
    STACK_MAIN 2000
    SRCS
        dir_out.cpp
    DEPENDS
        px4_work_queue
        uorb
)
```

---

## 11. Firmware Build Bilgileri

**Son Başarılı Build:**
- Tarih: Dec 25 2025 20:32
- FLASH kullanımı: 1,942,144 B / 1,920 KB (%98.78)
- AXI_SRAM kullanımı: 92,856 B / 512 KB (%17.71)
- Firmware dosyası: `build/px4_fmu-v6x_default/px4_fmu-v6x_default.px4` (1.8 MB)

**Build Komutu:**
```bash
cd /home/ati/PX4-Autopilot
make px4_fmu-v6x_default
```

**Firmware Yükleme:**
```bash
# QGroundControl ile:
Setup → Firmware → Custom firmware file
Dosya: /home/ati/PX4-Autopilot/build/px4_fmu-v6x_default/px4_fmu-v6x_default.px4

# Komut satırından:
make px4_fmu-v6x_default upload
```

---

## 12. Kod Yapıları ve İlişkiler

### 12.1. uxrce_dds_client Modül Yapısı

**Ana Sınıf:** `UxrceddsClient`
- `ModuleBase<UxrceddsClient>` - PX4 modül base class
- `ModuleParams` - Parametre yönetimi

**Transport Tipleri:**
- `Transport::Serial` - Serial port üzerinden
- `Transport::Udp` - UDP üzerinden

**Topic Yönetimi:**
- `SendTopicsSubs` - Gönderilecek topic'ler (publications)
- `RcvTopicsPubs` - Alınacak topic'ler (subscriptions)

**İlişkili Dosyalar:**
- `src/modules/uxrce_dds_client/uxrce_dds_client.h` - Header
- `src/modules/uxrce_dds_client/uxrce_dds_client.cpp` - Implementation
- `src/modules/uxrce_dds_client/dds_topics.h.em` - Topic template
- `src/modules/uxrce_dds_client/dds_topics.yaml` - Topic tanımları

---

### 12.2. Sensor Modül Yapısı

**Ana Modül:** `sensors`
- `src/modules/sensors/sensors.cpp` - Ana sensor modülü
- `src/modules/sensors/vehicle_imu/VehicleIMU.cpp` - Vehicle IMU modülü
- `src/modules/sensors/vehicle_angular_velocity/VehicleAngularVelocity.cpp` - Angular velocity modülü

**Sensor Driver'ları:**
- `icm42688p` - ICM42688P IMU driver
- `icm42670p` - ICM42670P IMU driver
- `icm20649` - ICM20649 IMU driver
- `bmi088` - BMI088 IMU driver (gyro ve accel ayrı)

**İlişkili Dosyalar:**
- `boards/px4/fmu-v6x/init/rc.board_sensors` - Sensor başlatma script'i
- `boards/px4/fmu-v6x/src/spi.cpp` - SPI bus konfigürasyonları
- `src/drivers/imu/invensense/icm42688p/` - ICM42688P driver
- `src/drivers/imu/bosch/bmi088/` - BMI088 driver

---

### 12.3. SPI Bus Konfigürasyonu

**Hardware Version'a Göre SPI Bus'ları:**

**V6X00 (0x00000000) ve V6X08 (0x00000008):**
- SPI1: ICM20649
- SPI2: ICM42688P
- SPI3: BMI088 (gyro ve accel)
- SPI5: Flash
- SPI6: External

**İlişkili Kod:**
- `boards/px4/fmu-v6x/src/spi.cpp` - SPI konfigürasyonları
- `boards/px4/fmu-v6x/src/board_config.h` - Hardware version tanımları
- `platforms/common/spi.cpp` - SPI bus seçimi
- `platforms/nuttx/src/px4/stm/stm32_common/spi/spi.cpp` - STM32 SPI implementasyonu

---

## 13. Boot Süreci ve Initialization

### 13.1. Board Initialization Sırası

1. `board_app_initialize()` - `boards/px4/fmu-v6x/src/init.c`
   - Power on interfaces (satır 214-218)
   - `px4_platform_init()` (satır 222)
   - İlk `stm32_spiinitialize()` (satır 226)
   - `px4_platform_configure()` (satır 230)
   - `board_determine_hw_info()` (satır 232)
   - İkinci `stm32_spiinitialize()` (satır 242)
   - `board_spi_reset()` (satır 244)

2. `rc.board_sensors` - Sensor driver'larını başlatır
   - Hardware version'a göre sensor driver'ları seçilir
   - V6X000008 için: BMI088, ICM42688P, ICM20649

3. `sensors start` - Sensor modülünü başlatır
   - `VehicleIMU` instance'ları oluşturulur
   - Sensor calibration yüklenir

**İlişkili Kod:**
- `boards/px4/fmu-v6x/src/init.c` - Board initialization
- `boards/px4/fmu-v6x/init/rc.board_sensors` - Sensor başlatma
- `src/modules/sensors/sensors.cpp` - Sensor modülü
- `platforms/common/include/px4_platform_common/px4_platform.h` - Platform API

---

## 14. Özet

### 14.1. Yapılan Değişiklikler

1. **rover_lidar_guard modülü eklendi** - Lidar tabanlı engel algılama
2. **dir_out modülü eklendi** - RC input'tan PWM direction output
3. **uxrce_dds_client geliştirildi:**
   - `obstacle_distance` topic'i eklendi
   - `vehicle_angular_velocity` topic'i aktif edildi
   - `print_status()` fonksiyonu geliştirildi
4. **V6X08 hardware version desteği eklendi** - SPI konfigürasyonu

### 14.2. Çözülen Hatalar

1. Derleme hataları (include, signed/unsigned, unused variable)
2. CMakeLists.txt hataları
3. RLG_* parametreleri görünmüyordu (firmware flash sorunu)

### 14.3. Devam Eden Sorunlar

1. **SPI bus'ları başlatılmamış** - `/dev/spi*` dosyaları yok
2. **IMU sensor'lar algılanmıyor** - `sensor_accel` ve `sensor_gyro` topic'leri yok
3. **QGC IMU verileri görünmüyor** - Sensor'lar algılanmadığı için
4. **DDS IMU verileri gelmiyor** - Sensor'lar algılanmadığı için

### 14.4. İlişkili Parametreler ve Kodlar

Tüm parametreler ve kodlar yukarıdaki bölümlerde detaylı olarak açıklanmıştır.

---

## 15. Notlar

- Bu dokümantasyon, proje sırasında yapılan tüm değişiklikleri ve karşılaşılan sorunları içerir
- Çözüm önerileri bu dokümantasyonda yer almaz, sadece hatalar ve sorunlar belirtilmiştir
- Kod referansları ve dosya yolları mutlak path'ler kullanılarak verilmiştir
- Hardware version mapping'i ve SPI konfigürasyonu kritik öneme sahiptir

---

**Son Güncelleme:** Dec 25 2025
**Firmware Versiyonu:** 1.14.0
**Hardware:** Pixhawk 6X (V6X000008)








