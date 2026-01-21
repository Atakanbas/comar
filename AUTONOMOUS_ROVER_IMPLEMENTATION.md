# Otonom Rover - İmplementasyon Dokümantasyonu

## Tamamlanan Modüller

### ✅ 1. Arduino Encoder I2C (`arduino_encoder_i2c.ino`)

**Dosya:** `/home/ati/PX4-Autopilot/arduino_encoder_i2c.ino`

**Özellikler:**
- ✅ Relative steering: İlk okuma = home position (0°)
- ✅ +45° / -45° steering range
- ✅ Quadrature encoder decode (front ve rear)
- ✅ I2C slave (address 0x10)
- ✅ 20 Hz update rate
- ✅ Serial debug output
- ✅ Home position reset ('H' komutu)

**Test:**
```arduino
// Arduino'ya yükle
// Serial Monitor aç (115200 baud)
// Beklenen: "Home position set: XXXX"
// Ön motoru çevir, açıyı gör
```

### ✅ 2. Pixhawk Encoder Reader (`arduino_enc_i2c`)

**Dosyalar:**
- `src/modules/arduino_enc_i2c/arduino_enc_i2c.cpp`
- `src/modules/arduino_enc_i2c/arduino_enc_i2c.h`
- `src/modules/arduino_enc_i2c/module.yaml`

**Özellikler:**
- ✅ I2C device driver
- ✅ 17 byte paket okuma
- ✅ wheel_encoders topic publish
- ✅ Speed validation ve outlier detection
- ✅ Timeout handling
- ✅ Debug mode

**Parametreler:**
```bash
AENC_I2C_BUS      # I2C bus (default: 1)
AENC_I2C_ADDR     # I2C address (default: 16 = 0x10)
AENC_REAR_PPR     # Rear encoder PPR (default: 1024)
AENC_REAR_RAD     # Rear wheel radius (default: 0.05 m)
AENC_MAX_SPEED    # Max valid speed (default: 3.0 m/s)
AENC_TIMEOUT_MS   # Timeout (default: 500 ms)
AENC_DEBUG        # Debug mode (default: 0)
```

**Test:**
```bash
# Build
make px4_fmu-v6x_default

# Upload firmware
make px4_fmu-v6x_default upload

# NSH terminal
arduino_enc_i2c start
arduino_enc_i2c status

# Encoder verisi
listener wheel_encoders -n 10

# Beklenen:
# wheel_angle[0]: 0.0 rad (front steering, başlangıçta 0)
# wheel_speed[1]: 0.0 m/s (rear speed)
# distance_m[1]: 0.0 m (rear distance)
```

## Sonraki Adımlar: Otonom Kontrol

### 3. Steering Controller (YAPILACAK)

`rover_lidar_guard` modülüne eklenecek:

**Yeni Subscription:**
```cpp
uORB::Subscription _wheel_encoders_sub{ORB_ID(wheel_encoders)};
```

**SteeringController Class:**
```cpp
class SteeringController {
public:
    void set_target_angle(float angle_deg);  // Target açı set et
    void update(float current_angle_deg, float dt);  // P controller
    uint16_t get_pwm() const;  // PWM çıkış

private:
    float _target_angle{0.0f};
    float _kp{20.0f};  // PWM per degree
    uint16_t _pwm_output{1500};
};
```

**Motor Kontrol:**
```cpp
void set_front_motor(uint16_t pwm);  // Steering motor
void set_rear_motor(float speed_m_s);  // Drive motor
```

### 4. Otonom State Machine (YAPILACAK)

**Yeni States:**
```
DISABLED → IDLE → CRUISE → OBSTACLE_DETECT →
    TURN_LEFT/RIGHT → FORWARD_CLEAR → RETURN_CENTER → CRUISE
```

**State Açıklamaları:**
- `IDLE`: Armed, hazır
- `CRUISE`: Normal sürüş (min hızda, düz)
- `OBSTACLE_DETECT`: Engel analizi
- `TURN_LEFT/RIGHT`: Manevra (±30°)
- `FORWARD_CLEAR`: Engeli geç
- `RETURN_CENTER`: Merkeze dön (0°)

### 5. Manevra Algoritması (YAPILACAK)

```cpp
enum class ManeuverType {
    NONE,
    TURN_LEFT,
    TURN_RIGHT,
    REVERSE_AND_TURN
};

ManeuverType analyze_obstacle() {
    // 7 sektör lidar analizi
    bool front_blocked = (sectors[3] < safe_dist);
    bool left_clear = (sectors[0] > safe_dist && sectors[1] > safe_dist);
    bool right_clear = (sectors[5] > safe_dist && sectors[6] > safe_dist);

    if (!front_blocked) return NONE;
    if (left_clear && !right_clear) return TURN_LEFT;
    if (right_clear && !left_clear) return TURN_RIGHT;
    if (left_clear && right_clear) {
        // Daha geniş olan
        return (left_avg > right_avg) ? TURN_LEFT : TURN_RIGHT;
    }
    return REVERSE_AND_TURN;
}
```

## Test Prosedürü

### Faz 1: Encoder Test (✅ HAZ

IR)

```bash
# 1. Arduino'ya yükle
# Upload arduino_encoder_i2c.ino to Arduino

# 2. Pixhawk firmware build
cd /home/ati/PX4-Autopilot
make px4_fmu-v6x_default

# 3. Upload
make px4_fmu-v6x_default upload

# 4. NSH terminal (USB)
arduino_enc_i2c start
arduino_enc_i2c status

# 5. Encoder test
listener wheel_encoders -n 20

# Manuel olarak:
# - Ön motoru sağa çevir → wheel_angle[0] pozitif olmalı
# - Ön motoru sola çevir → wheel_angle[0] negatif olmalı
# - Arka motoru çalıştır → wheel_speed[1] > 0 olmalı
```

**Beklenen Sonuç:**
```
wheel_encoders:
  timestamp: 123456789
  wheel_angle[0]: 0.52 rad  (30° sağa)
  wheel_speed[0]: 0.00 m/s  (steering, no linear speed)
  distance_m[0]: 0.00 m
  wheel_angle[1]: 0.00 rad  (don't care)
  wheel_speed[1]: 0.35 m/s  (rear drive)
  distance_m[1]: 1.25 m
```

### Faz 2: Manuel Motor Kontrolü (YAPILACAK)

```bash
# rover_lidar_guard'ı test mode'a al
param set RLG_TEST_MODE 1

# Steering test
param set RLG_TEST_STEER_ANGLE 20.0  # 20° sağa
# Encoder okuma: wheel_angle[0] ≈ 0.35 rad (20°) olmalı

param set RLG_TEST_STEER_ANGLE -20.0  # 20° sola
# Encoder okuma: wheel_angle[0] ≈ -0.35 rad (-20°) olmalı

param set RLG_TEST_STEER_ANGLE 0.0  # Merkez
# Encoder okuma: wheel_angle[0] ≈ 0.0 rad olmalı

# Drive test
param set RLG_TEST_DRIVE_SPEED 0.3  # 0.3 m/s
# Encoder okuma: wheel_speed[1] ≈ 0.3 m/s olmalı
```

### Faz 3: Closed-Loop Steering (YAPILACAK)

```bash
# Enable autonomous mode
param set RLG_ENABLE 1
param set RLG_AUTO_MODE 1

# Force CRUISE state
param set RLG_FORCE_STATE 2  # CRUISE

# Monitor
rover_lidar_guard watch -r 2

# Beklenen:
# State: CRUISE
# Target angle: 0.0°
# Current angle: 0.1° (encoder'dan)
# Steering PWM: 1502 (merkeze yakın)
# Target speed: 0.3 m/s
# Current speed: 0.29 m/s

# Manuel olarak ön motoru çevir
# Controller otomatik olarak 0°'ye dönmeli
```

### Faz 4: Otonom Test (YAPILACAK)

```bash
# Geniş alan (5m × 5m)
# Birkaç engel yerleştir

# Arm
commander arm

# Enable autonomous
param set RLG_ENABLE 1
param set RLG_AUTO_MODE 1

# Monitor
rover_lidar_guard watch -r 2

# Beklenen davranış:
# 1. CRUISE: Düz ilerliyor (0°, min hız)
# 2. OBSTACLE_DETECT: Engel algılandı
# 3. TURN_LEFT/RIGHT: Maneuvering (-30° veya +30°)
# 4. FORWARD_CLEAR: Engelden geçiyor
# 5. RETURN_CENTER: Merkeze dönüyor (0°)
# 6. CRUISE: Normal sürüşe devam
```

## Parametre Listesi

### Arduino Encoder
```
AENC_I2C_BUS = 1
AENC_I2C_ADDR = 16  (0x10)
AENC_REAR_PPR = 1024.0  (KULLANICIDAN)
AENC_REAR_RAD = 0.05  (KULLANICIDAN)
AENC_MAX_SPEED = 3.0
AENC_DEBUG = 0
```

### Autonomous Rover (Eklenecek)
```
ARV_ENABLE = 0  (0=off, 1=on)
ARV_AUTO_MODE = 0  (0=manual, 1=autonomous)

# Steering
ARV_MAX_STEER = 45.0  (degrees)
ARV_MNV_ANGLE = 30.0  (maneuver angle)
ARV_STEER_KP = 20.0  (PWM per degree)

# Drive
ARV_CRUISE_SPEED = 0.3  (m/s, MIN HIZDA)
ARV_MNV_SPEED = 0.2  (m/s, manevra hızı)
ARV_BYPASS_SPEED = 0.25  (m/s)
ARV_MIN_PWM = 1100  (KULLANICIDAN)
ARV_MAX_PWM = 1300  (güvenlik limiti)

# Obstacle
ARV_SAFE_DIST = 120  (cm)
ARV_SIDE_DIST = 80  (cm)
```

## Dosya Listesi

### Tamamlanan
```
✅ arduino_encoder_i2c.ino
✅ src/modules/arduino_enc_i2c/arduino_enc_i2c.cpp
✅ src/modules/arduino_enc_i2c/arduino_enc_i2c.h
✅ src/modules/arduino_enc_i2c/module.yaml
✅ src/modules/arduino_enc_i2c/CMakeLists.txt
✅ src/modules/arduino_enc_i2c/Kconfig
```

### Mevcut (Değiştirilecek)
```
⚠️ src/modules/rover_lidar_guard/rover_lidar_guard.cpp
⚠️ src/modules/rover_lidar_guard/rover_lidar_guard.h
⚠️ src/modules/rover_lidar_guard/module.yaml
```

## Build ve Deploy

```bash
# 1. Build
cd /home/ati/PX4-Autopilot
make px4_fmu-v6x_default

# 2. Check build output
# FLASH kullanımı: ~99% (dikkat!)
# Eğer overflow olursa bazı modülleri disable etmek gerekebilir

# 3. Upload
make px4_fmu-v6x_default upload

# 4. Reboot
# QGroundControl ile veya NSH'de: reboot
```

## Sorun Giderme

### Arduino I2C Çalışmıyor

```bash
# I2C bus kontrolü
ls /dev/i2c*
# Beklenen: /dev/i2c-1

# I2C scan (eğer i2cdetect var)
i2cdetect -y 1
# Beklenen: 0x10 adresinde device görülmeli

# Arduino Serial Monitor
# "Home position set: XXXX" mesajını görmeli

# Debug mode
param set AENC_DEBUG 1
arduino_enc_i2c status
# I2C okuma hatalarını gösterir
```

### Encoder Hızı Yanlış

```bash
# PPR kontrolü
param show AENC_REAR_PPR
# Arduino kodundaki FRONT_ENCODER_PPR ile aynı olmalı

# Tekerlek yarıçapı kontrolü
param show AENC_REAR_RAD
# Gerçek tekerlek yarıçapını ölç (metre)

# Manuel test
# Aracı 1 metre ileri sür
# distance_m[1] ≈ 1.0 olmalı
```

### Steering Açısı Yanlış

```bash
# Arduino Serial Monitor
# "Angle: XX.X°" mesajını kontrol et

# Pixhawk
listener wheel_encoders -n 1
# wheel_angle[0] ile Arduino çıktısı eşleşmeli

# Eğer farklıysa:
# Arduino'daki FRONT_ENCODER_PPR ve DEGREES_PER_REV kontrol et
```

## Notlar

1. **Memory Usage:** FLASH %99'a yakın, dikkat!
2. **I2C Speed:** Default 100kHz (Arduino Wire library)
3. **Update Rate:** 20 Hz (50ms) - Arduino ve Pixhawk senkron
4. **Home Position:** Her power-on'da resetlenir
5. **Encoder Drift:** Uzun süre çalışmada drift olabilir (H komutu ile reset)

## Yardım ve Destek

Sorun olursa:
```bash
# Pixhawk logs
dmesg

# Module status
arduino_enc_i2c status
rover_lidar_guard status

# Topic monitor
listener wheel_encoders
listener obstacle_distance

# Parameters
param show AENC_*
param show RLG_*
```

---

**Son Güncelleme:** 2026-01-20
**Durum:** Encoder modülü tamamlandı, otonom kontrol eklenmesi gerekiyor
**Next Step:** Arduino'ya kod yükle ve encoder test et



