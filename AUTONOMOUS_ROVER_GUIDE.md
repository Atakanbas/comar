# Autonomous Ackermann Rover - Complete Implementation Guide

Bu doküman, encoder tabanlı otonom Ackermann direksiyonlu rover sisteminizin tam implementasyonunu içerir.

## 🎯 Sistem Özeti

### Donanım Yapısı
- **Arduino**: İki encoder okur (ön motor direksiyonu + arka motor sürüş)
- **I2C İletişim**: Arduino → Pixhawk encoder verisi
- **Ön Motor (MAIN5)**: Direksiyon kontrolü (±45°)
- **Arka Motor (MAIN6)**: Sürüş motoru (PWM kontrol)
- **Lidar**: ROS 2 üzerinden engel algılama

### Yazılım Bileşenleri

1. **arduino_encoder_i2c.ino**: Arduino encoder okuyucu (relative steering)
2. **arduino_enc_i2c module**: Pixhawk I2C reader (wheel_encoders yayınlar)
3. **rover_lidar_guard module**: EXTENDED - Tam otonom kontrol
   - SteeringController (kapalı döngü direksiyon)
   - State machine (CRUISE, DETECT, TURN, RETURN)
   - Obstacle analysis & maneuver logic

## 📋 Özellikler

### ✅ Relative Steering Encoder
- Arduino başlangıçta ön motorun pozisyonunu "0°" kabul eder
- ±45° aralığında çalışır
- I2C üzerinden real-time açı bilgisi gönderir

### ✅ Closed-Loop Steering Control
- Hedef açı set edilir (örn: 30° sağa dön)
- Encoder'dan gelen gerçek açı okunur
- PID kontrolör ile PWM hesaplanır
- Motor hedef açıya gider

### ✅ Autonomous State Machine

```
DISABLED ←→ IDLE → CRUISE ←→ OBSTACLE_DETECT
                      ↑              ↓
                      ↑         TURN_LEFT/RIGHT
                      ↑              ↓
              RETURN_CENTER ← FORWARD_CLEAR
                      ↑
                EMERGENCY_STOP
```

**State Açıklamaları:**
- **DISABLED**: Sistem kapalı, motorlar durduruldu
- **IDLE**: Armed, hazır, başlatma bekleniyor
- **CRUISE**: Normal seyir (min hız, düz ileri)
- **OBSTACLE_DETECT**: Engel algılandı, analiz yapılıyor
- **TURN_LEFT/RIGHT**: Manevraya başlandı, dönüş yapılıyor
- **FORWARD_CLEAR**: Engeli geçtikten sonra ileri hareket
- **RETURN_CENTER**: Direksiyonu merkeze döndürme
- **EMERGENCY_STOP**: Acil durum, tam durma

### ✅ Obstacle Analysis & Maneuver Logic

Sistem Lidar verilerini analiz eder:
- **Merkez sektör**: Doğrudan önde engel var mı?
- **Sol sektör**: Sol taraftan geçilebilir mi?
- **Sağ sektör**: Sağ taraftan geçilebilir mi?

Karar algoritması:
1. Önde engel yoksa → Cruise devam
2. Sol açık, sağ kapalı → Sol dönüş
3. Sağ açık, sol kapalı → Sağ dönüş
4. Her iki taraf açık → Daha geniş tarafa dön
5. Her iki taraf kapalı → STUCK (durma)

## 🔧 Parametreler

### Legacy Parameters (RLG_*)
Mevcut rover_lidar_guard parametreleri **değişmedi**, tümü çalışmaya devam ediyor.

### Yeni Autonomous Parameters (ARV_*)

#### Temel Kontrol
```
ARV_AUTO_MODE      = 1         # 0=Manuel/Legacy, 1=Otonom mod
ARV_MAX_STEER      = 45.0      # Maksimum direksiyon açısı (derece)
ARV_MNV_ANGLE      = 30.0      # Manevralar için dönüş açısı (derece)
ARV_STEER_KP       = 20.0      # Steering P gain (PWM/derece)
```

#### Hız Kontrolleri
```
ARV_CRUISE_SPEED   = 0.3       # Normal seyir hızı (m/s)
ARV_MNV_SPEED      = 0.2       # Manevra sırasında hız (m/s)
ARV_BYPASS_SPEED   = 0.25      # Engeli geçerken hız (m/s)
```

#### PWM Kalibrasyonu
```
ARV_REAR_MIN_PWM   = 1100      # Arka motor minimum PWM (hareket başlangıcı)
ARV_REAR_MAX_PWM   = 1300      # Arka motor maksimum PWM (güvenlik limiti)
ARV_FRONT_CENTER   = 1500      # Ön motor merkez PWM (düz)
```

#### Güvenlik Mesafeleri
```
ARV_SAFE_DIST      = 120       # Güvenli mesafe (cm) - bu mesafede manevraya başla
ARV_SIDE_DIST      = 80        # Yan geçiş için gereken clearance (cm)
```

## 🚀 Kurulum Adımları

### 1. Arduino Yükleme

Arduino'ya `arduino_encoder_i2c.ino` dosyasını yükleyin:

```bash
# Arduino IDE ile /home/ati/PX4-Autopilot/arduino_encoder_i2c.ino açın
# Board: Arduino Uno/Nano/Mega (hangisi kullanıyorsanız)
# Port: Arduino'nun bağlı olduğu port
# Upload butonuna basın
```

**Pin Bağlantıları:**
- Ön motor encoder: Pin 2 (A), Pin 3 (B)
- Arka motor encoder: Pin 4 (A), Pin 5 (B)
- I2C: SDA → Pixhawk SDA, SCL → Pixhawk SCL
- GND: Arduino GND → Pixhawk GND

**Doğrulama:**
Arduino Serial Monitor'de (115200 baud) şu çıktıyı göreceksiniz:
```
Arduino Encoder I2C Slave Ready
Steering Home Position Set.
Steer Ticks: 0, Drive Ticks: 0, Steer Angle: 0.00 deg
```

Ön motoru manuel olarak çevirin, `Steer Angle` değişmeli (±45° arasında).

### 2. Pixhawk Firmware Build

**Önce arduino_enc_i2c modülünü enable edin:**

Eğer daha önce yapmadıysanız:
```bash
cd /home/ati/PX4-Autopilot
# board config dosyanızı bulun (örnek: px4_fmu-v6x)
nano boards/px4/fmu-v6x/default.px4board
```

Şu satırı ekleyin (veya mevcut ise değiştirin):
```
CONFIG_MODULES_ARDUINO_ENC_I2C=y
```

**Firmware build:**
```bash
cd /home/ati/PX4-Autopilot
make clean
make px4_fmu-v6x_default  # veya sizin board'unuz
```

**Upload:**
```bash
make px4_fmu-v6x_default upload
```

### 3. Pixhawk Parametreleri

QGroundControl veya NSH üzerinden parametreleri ayarlayın:

**Arduino Encoder I2C:**
```
param set ARD_I2C_BUS 1          # Pixhawk I2C bus (genelde 1)
param set ARD_I2C_ADDR 8         # Arduino I2C address (0x08)
param set ARD_UPDATE_RATE 50     # 50Hz güncelleme
param set ARD_WHEEL_RAD 0.05     # Tekerlek yarıçapı (metre)
param set ARD_PPR_DRIVE 400      # Arka encoder PPR
param set ARD_PPR_STEER 400      # Ön encoder PPR
param set ARD_WHEEL_BASE 0.3     # Aks mesafesi (metre)
```

**Autonomous Rover:**
```
param set ARV_AUTO_MODE 0        # İlk testlerde 0, sonra 1
param set ARV_MAX_STEER 45.0
param set ARV_MNV_ANGLE 30.0
param set ARV_STEER_KP 20.0
param set ARV_CRUISE_SPEED 0.3
param set ARV_MNV_SPEED 0.2
param set ARV_BYPASS_SPEED 0.25
param set ARV_REAR_MIN_PWM 1100  # KALİBRE EDİN!
param set ARV_REAR_MAX_PWM 1300
param set ARV_FRONT_CENTER 1500  # KALİBRE EDİN!
param set ARV_SAFE_DIST 120
param set ARV_SIDE_DIST 80
```

**Rover Lidar Guard (legacy):**
```
param set RLG_ENABLE 1
param set RLG_DEBUG 1
```

Parametreleri kaydedin:
```
param save
```

Reboot:
```
reboot
```

## 🧪 Test Prosedürü

### Test 1: Arduino Encoder Verisi (I2C)

**Amaç:** Arduino'dan gelen encoder verisinin Pixhawk'a ulaştığını doğrulamak.

```bash
# NSH Console
arduino_enc_i2c start
arduino_enc_i2c status
listener wheel_encoders
```

**Beklenen Çıktı:**
```
wheel_encoders:
  timestamp: 12345678
  wheel_speed_m_s[0]: 0.00     # Arka tekerlek hızı
  distance_m[0]: 0.00           # Toplam mesafe
  wheel_angle[1]: 0.000         # Ön tekerlek açısı (radyan)
```

**Doğrulama:**
1. Ön motoru manuel çevirin → `wheel_angle[1]` değişmeli
2. Arka tekerleği elle döndürün → `wheel_speed_m_s[0]` ve `distance_m[0]` değişmeli

✅ **Bu test geçerse, encoder sistemi çalışıyor demektir!**

### Test 2: Steering Controller (Manuel Test)

**Amaç:** Kapalı döngü direksiyon kontrolünü test etmek.

Önce `ARV_AUTO_MODE = 0` olduğundan emin olun (manuel mod).

**Manuel steering test komutu (custom command eklemek gerekir):**
Şimdilik QGroundControl veya NSH'den direksiyon PWM'i manuel kontrol edin:

```bash
# MAIN5 (front motor) PWM test
pwm test -c 4 -p 1500   # Merkez (0°)
pwm test -c 4 -p 1700   # Sağa dön (+)
pwm test -c 4 -p 1300   # Sola dön (-)
```

**Doğrulama:**
- `listener wheel_encoders` ile `wheel_angle[1]` değerinin PWM'e göre değiştiğini görün
- Ön motorun fiziksel olarak doğru açıya gittiğini kontrol edin

### Test 3: Rear Motor Speed Control

**Amaç:** Arka motorun hız kontrolünü test etmek.

```bash
# MAIN6 (rear motor) PWM test
pwm test -c 5 -p 1100   # Minimum hareket PWM
pwm test -c 5 -p 1200   # Orta hız
pwm test -c 5 -p 1300   # Maksimum hız
pwm test -c 5 -p 800    # Dur
```

**Doğrulama:**
- `listener wheel_encoders` ile `wheel_speed_m_s[0]` değerinin değiştiğini görün
- Motorun fiziksel olarak döndüğünü kontrol edin

⚠️ **UYARI:** Eğer arka motor hareket etmiyorsa, `ARV_REAR_MIN_PWM` parametresini ayarlayın!

**Kalibrasyon:**
```bash
# Başlangıç: 1050
pwm test -c 5 -p 1050   # Dönüyor mu? Hayır → artır
pwm test -c 5 -p 1100   # Dönüyor mu? Evet → bu değer ARV_REAR_MIN_PWM
```

### Test 4: Lidar Obstacle Data

**Amaç:** Lidar verilerinin geldiğini doğrulamak.

```bash
listener obstacle_distance
```

**Beklenen Çıktı:**
```
obstacle_distance:
  timestamp: 12345678
  frame: 12
  increment: 5.0
  angle_offset: -90.0
  distances[0-71]: [120, 115, ..., 200]
```

**Doğrulama:**
- Lidar önüne bir engel koyun → merkez sektör mesafesi azalmalı
- Engeli çekin → mesafe artmalı

### Test 5: Legacy Rover Lidar Guard (Manuel Mod)

**Amaç:** Mevcut çalışan kodu bozmadığımızı doğrulamak.

```bash
# ARV_AUTO_MODE = 0 olduğundan emin olun
param set ARV_AUTO_MODE 0
rover_lidar_guard start
rover_lidar_guard status
```

**Beklenen Davranış:**
- Sistem DISABLED'dan DRIVE'a geçmeli (armed olduğunda)
- Engel algılandığında BRAKE yapmalı
- Eski GPIO kontrolleri çalışmalı (AUX1, AUX2, vs.)

✅ **Bu test geçerse, legacy kod çalışıyor demektir!**

### Test 6: Autonomous Mode (FULL TEST) 🎯

**Amaç:** Tam otonom sistemin çalışmasını test etmek.

**Hazırlık:**
1. Aracı güvenli bir alana yerleştirin (3-4 metre açık alan)
2. Engellerle basit bir deney düzeneği kurun
3. Acil durum için hazır olun (disarm butonu)

**Activation:**
```bash
param set ARV_AUTO_MODE 1
param save
reboot

# Reboot sonrası
rover_lidar_guard start
rover_lidar_guard status
```

**Arm & Test:**
```bash
# QGC'den "Arm" yapın veya:
commander arm
```

**Beklenen Davranış:**

1. **IDLE → CRUISE**: Araç düz ileri hareket etmeye başlamalı (`ARV_CRUISE_SPEED`)
2. **CRUISE → OBSTACLE_DETECT**: Önde engel görünce durmalı/yavaşlamalı
3. **OBSTACLE_DETECT → TURN_LEFT/RIGHT**: Karar verilmeli, direksiyon `ARV_MNV_ANGLE` açıya dönmeli
4. **TURN → FORWARD_CLEAR**: Döndükten sonra biraz ileri gitmeli
5. **FORWARD_CLEAR → RETURN_CENTER**: Direksiyon yavaşça merkeze dönmeli
6. **RETURN_CENTER → CRUISE**: Tekrar cruise moduna geçmeli

**Monitoring:**
```bash
# Real-time monitoring
rover_lidar_guard watch
# veya
listener wheel_encoders
listener obstacle_distance
```

**Debug Output (RLG_DEBUG=1):**
```
ARV: IDLE -> CRUISE
ARV: CRUISE -> OBSTACLE_DETECT
ARV: OBSTACLE_DETECT -> TURN_LEFT
ARV: TURN_LEFT -> FORWARD_CLEAR
ARV: FORWARD_CLEAR -> RETURN_CENTER
ARV: RETURN_CENTER -> CRUISE
```

## 🐛 Troubleshooting

### Sorun 1: Arduino'dan veri gelmiyor

**Belirti:** `listener wheel_encoders` çalışmıyor

**Çözüm:**
```bash
arduino_enc_i2c stop
arduino_enc_i2c start
# I2C bus ve address kontrolü
param show ARD_I2C_BUS
param show ARD_I2C_ADDR
```

Arduino Serial Monitor'de "I2C request" mesajı görüyor musunuz?

### Sorun 2: Arka motor hareket etmiyor

**Belirti:** PWM gönderilse de motor dönmüyor

**Çözüm:**
- `ARV_REAR_MIN_PWM` değerini artırın (1100 → 1150 → 1200)
- Motor ESC kalibrasyonu yapın
- Motor bağlantılarını kontrol edin

### Sorun 3: Ön motor yanlış açıya gidiyor

**Belirti:** Hedef açı 30°, ama motor 45° dönüyor

**Çözüm:**
- `ARV_STEER_KP` değerini ayarlayın (çok agresifse azaltın: 20 → 15)
- `ARV_FRONT_CENTER` PWM'ini kalibre edin
- Encoder PPR'ı kontrol edin (`ARD_PPR_STEER`)

### Sorun 4: State machine takılıyor

**Belirti:** Bir state'de kalıyor, geçiş olmuyor

**Çözüm:**
- `rover_lidar_guard watch` ile state'i izleyin
- `RLG_DEBUG=1` yapın, log'lara bakın
- Lidar verisi geliyor mu? `listener obstacle_distance`

### Sorun 5: Autonomous mode çalışmıyor

**Belirti:** `ARV_AUTO_MODE=1` ama legacy mode gibi çalışıyor

**Çözüm:**
```bash
# Module'ü restart edin
rover_lidar_guard stop
rover_lidar_guard start
rover_lidar_guard status
```

## 📊 Performance Tuning

### Daha Hızlı Cruise
```
param set ARV_CRUISE_SPEED 0.5    # 0.3'ten 0.5'e
param set ARV_REAR_MAX_PWM 1400   # Max PWM artır
```

### Daha Yumuşak Manevralar
```
param set ARV_MNV_ANGLE 20.0      # 30'dan 20'ye (daha az keskin)
param set ARV_STEER_KP 15.0       # P gain azalt (daha smooth)
```

### Daha Agresif Obstacle Avoidance
```
param set ARV_SAFE_DIST 150       # 120'den 150'ye (daha erken tespit)
param set ARV_MNV_SPEED 0.25      # 0.2'den 0.25'e (daha hızlı dön)
```

## 🎓 Kod Yapısı

### rover_lidar_guard.h
- `RLGState` enum: Tüm state'ler (legacy + yeni)
- `SteeringController` class: Kapalı döngü steering
- `ManeuverType` enum: Manevra tipleri
- Yeni fonksiyonlar: `analyze_obstacle_maneuver()`, `execute_maneuver()`, `update_autonomous_state_machine()`

### rover_lidar_guard.cpp
- **`SteeringController::init()`**: Steering controller başlatma
- **`SteeringController::update()`**: PID hesaplama
- **`set_front_motor()`**: MAIN5 PWM kontrolü
- **`set_rear_motor()`**: MAIN6 PWM kontrolü (hız → PWM dönüşümü)
- **`analyze_obstacle_maneuver()`**: Lidar analizi, karar algoritması
- **`execute_maneuver()`**: Manevrayı uygula
- **`update_autonomous_state_machine()`**: Ana state machine logic
- **`Run()`**: Ana döngü, `update_autonomous_state_machine()` çağrısı eklendi

## 🔐 Güvenlik Notları

1. **İlk testleri manuel modda yapın** (`ARV_AUTO_MODE=0`)
2. **Küçük alanda test edin**, engeller yumuşak malzemelerden olsun
3. **Her zaman disarm butonu hazır olsun**
4. **`ARV_REAR_MAX_PWM` düşük tutun** (1300 güvenli başlangıç)
5. **Lidar çalışmadan autonomous mode açmayın**

## 📚 İleri Seviye

### ROS 2 Entegrasyonu
Gelecekte eklenebilir:
- Waypoint navigation (goal pose → rover)
- SLAM integration (map building)
- High-level path planning

### Gelişmiş Obstacle Avoidance
- Multi-tier threat assessment
- Dynamic window approach (DWA)
- Reverse maneuvers

### Sensör Füzyonu
- IMU + encoder → better odometry
- GPS waypoint navigation
- Lidar + camera fusion

## 🎉 Sonuç

Sisteminiz artık tam otonom! 🚗💨

Encoder verileri hazır olduğuna göre:
✅ Relative steering encoder (±45°)
✅ I2C communication (Arduino → Pixhawk)
✅ Closed-loop steering control
✅ Autonomous state machine
✅ Obstacle analysis & bypass
✅ Legacy mode compatibility

**Bir sonraki adım:** Test 1'den başlayarak sistematik testlere başlayın!

Sorularınız veya sorunlarınız olursa, debug output'ları ve log'ları paylaşın. 🚀



