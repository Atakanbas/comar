# Autonomous Rover - GPIO Encoder Feedback Control

**Date:** 2026-01-20
**Control Type:** GPIO Digital + Encoder Feedback

## 🎯 Sistem Yapısı

### Ön Motor (Steering) - DC Motor
**Kontrol:** GPIO Digital (1/0)

```
AUX1 (Movement/Enable):
  - LOW (0)  = Motor Enable (çalışıyor)
  - HIGH (1) = Motor Disable (durdu)

AUX4 (Direction):
  - HIGH (1) = Sol tarafa dön
  - LOW (0)  = Sağ tarafa dön

Encoder: ±45° sınırlar, pozisyon feedback
```

**Mantık:**
```
AUX4 = HIGH → Motor sola döner (HIGH olduğu süre boyunca)
AUX4 = LOW  → Motor sağa döner (LOW olduğu süre boyunca)
AUX1 = HIGH → Motor durur
```

### Arka Motor (Drive) - PWM Kontrollü
**Kontrol:** MAIN6 PWM + Encoder Feedback

```
MAIN6 PWM: 800-2000 us
Encoder: Gerçek hız oku (m/s)
PID: Sabit hız kontrolü
```

## 🔧 Kontrol Algoritması

### 1. Ön Motor (Encoder Feedback Loop)

```cpp
// Hedef açı set et
target_angle = 30.0;  // 30° sağa dön

// Loop:
while (true) {
    current_angle = read_encoder();  // Mevcut açı
    error = target_angle - current_angle;

    if (abs(error) < DEADBAND) {
        // Hedefe ulaştık
        AUX1 = HIGH;  // Motor dur
        break;
    }

    // Yön belirle
    AUX1 = LOW;  // Motor enable
    if (error > 0) {
        AUX4 = HIGH;  // Sol (açıyı artır)
    } else {
        AUX4 = LOW;   // Sağ (açıyı azalt)
    }

    delay(min_duty_time);  // Minimum komut süresi
}
```

### 2. Arka Motor (PID Speed Control)

```cpp
// Hedef hız set et
target_speed = 0.3;  // m/s

// PID Loop:
while (true) {
    current_speed = read_encoder_speed();
    error = target_speed - current_speed;

    // PID hesapla
    P = error * Kp;
    I += error * Ki * dt;
    D = (error - last_error) / dt * Kd;

    pwm_correction = P + I + D;

    // PWM gönder
    pwm = base_pwm + pwm_correction;
    MAIN6 = clamp(pwm, MIN_PWM, MAX_PWM);
}
```

## 📋 Yeni Parametreler

### Ön Motor (Steering) Parametreleri

| Parametre | Default | Açıklama |
|-----------|---------|----------|
| `ARV_AUTO_MODE` | 0 | Otonom mod (0=kapalı, 1=açık) |
| `ARV_MAX_STEER` | 45.0° | Maksimum direksiyon açısı (±45°) |
| `ARV_MNV_ANGLE` | 30.0° | Manevralar için dönüş açısı |
| `ARV_STEER_DEADBAND` | 2.0° | Açı toleransı (hedefe ulaştı sayılır) |
| `ARV_STEER_MIN_DUTY` | 50 ms | Minimum motor komut süresi (jitter önleme) |

### Arka Motor (Speed) Parametreleri

| Parametre | Default | Açıklama |
|-----------|---------|----------|
| `ARV_CRUISE_SPEED` | 0.3 m/s | Normal cruise hızı |
| `ARV_MNV_SPEED` | 0.2 m/s | Manevra sırasında hız |
| `ARV_BYPASS_SPEED` | 0.25 m/s | Engel geçerken hız |
| `ARV_SPEED_KP` | 200.0 | PID P gain |
| `ARV_SPEED_KI` | 20.0 | PID I gain |
| `ARV_SPEED_KD` | 10.0 | PID D gain |
| `ARV_REAR_MIN_PWM` | 1100 us | Minimum hareket PWM |
| `ARV_REAR_MAX_PWM` | 1300 us | Maksimum PWM (güvenlik) |

### Güvenlik Parametreleri

| Parametre | Default | Açıklama |
|-----------|---------|----------|
| `ARV_SAFE_DIST` | 120 cm | Engelden güvenli mesafe |
| `ARV_SIDE_DIST` | 80 cm | Yan geçiş için clearance |

## 🚀 Test Prosedürü

### Test 1: Encoder Verisi ✅
```bash
arduino_enc_i2c start
listener wheel_encoders

# Ön motoru manuel çevir → wheel_angle[1] değişmeli
# Arka tekerleği çevir → wheel_speed_m_s[0] değişmeli
```

### Test 2: Ön Motor GPIO Kontrolü
```bash
# Manuel test (QGC MAVLink console veya NSH):
# AUX1 LOW, AUX4 HIGH → Motor sola dönmeli
# AUX1 LOW, AUX4 LOW → Motor sağa dönmeli
# AUX1 HIGH → Motor durmalı

# Encoder feedback test:
listener wheel_encoders
# Manuel çevir, açı değişimini izle
```

### Test 3: Arka Motor PID Kontrolü
```bash
# Parametreleri ayarla
param set ARV_SPEED_KP 200.0
param set ARV_SPEED_KI 20.0
param set ARV_SPEED_KD 10.0
param set ARV_REAR_MIN_PWM 1100
param set ARV_REAR_MAX_PWM 1300

# Autonomous mode'u aç
param set ARV_AUTO_MODE 1
param set ARV_CRUISE_SPEED 0.3
param save
reboot

# Test
rover_lidar_guard start
commander arm

# İzle
listener wheel_encoders
# wheel_speed_m_s[0] → 0.3 m/s civarında sabit kalmalı
```

### Test 4: Tam Otonom Sürüş
```bash
# Güvenli alanda test et!
rover_lidar_guard start
rover_lidar_guard status
commander arm

# Beklenen davranış:
# 1. IDLE → CRUISE: Düz ileri, 0.3 m/s
# 2. Engel görünce: OBSTACLE_DETECT
# 3. Karar: TURN_LEFT veya TURN_RIGHT
#    - Ön motor: Encoder 30° olana kadar dönecek
#    - Arka motor: 0.2 m/s hızda kalacak
# 4. Engeli geçince: FORWARD_CLEAR → RETURN_CENTER → CRUISE
```

## 🔍 Debug & Monitoring

### Real-time İzleme
```bash
rover_lidar_guard watch -r 5

# Output:
# State: CRUISE
# PWM: 1150 us
# GPIO Movement: Active
# GPIO Steer: Right
# Steering Angle: 5.2°
# Speed: 0.31 m/s
```

### Encoder Feedback İzleme
```bash
listener wheel_encoders -r 20

# Output:
# wheel_angle[1]: 0.5236 rad (30°)
# wheel_speed_m_s[0]: 0.31 m/s
# distance_m[0]: 12.5 m
```

## 🐛 Troubleshooting

### Sorun 1: Ön motor sürekli dönüyor, durmuyor
**Sebep:** Deadband çok küçük veya encoder gürültülü

**Çözüm:**
```bash
param set ARV_STEER_DEADBAND 3.0  # 2.0'dan 3.0'a artır
param set ARV_STEER_MIN_DUTY 100  # Minimum duty süresini artır
```

### Sorun 2: Ön motor jitter yapıyor (titriyor)
**Sebep:** Minimum duty time çok kısa

**Çözüm:**
```bash
param set ARV_STEER_MIN_DUTY 100  # 50'den 100'e artır
```

### Sorun 3: Arka motor hız tutmuyor
**Sebep:** PID gains yanlış

**Çözüm:**
```bash
# P gain artır (daha agresif yanıt)
param set ARV_SPEED_KP 300.0

# I gain artır (uzun vadeli hata düzeltme)
param set ARV_SPEED_KI 30.0

# Test et, fine-tune yap
```

### Sorun 4: Steering angle limiti aşıyor
**Sebep:** Encoder okuması yanlış veya limit kontrolü çalışmıyor

**Çözüm:**
```bash
# Logları kontrol et
rover_lidar_guard watch

# Warning görmelisin: "Steering angle exceeded limit"
# Arduino encoder kodunu kontrol et (±45° constrain)
```

## 📊 Performans Tuning

### Daha Hızlı Steering Response
```bash
param set ARV_STEER_MIN_DUTY 30  # Daha kısa pulse (daha reaktif)
param set ARV_STEER_DEADBAND 1.5  # Daha dar tolerans
```

### Daha Yumuşak Steering
```bash
param set ARV_STEER_MIN_DUTY 100  # Daha uzun pulse (daha smooth)
param set ARV_STEER_DEADBAND 3.0   # Daha geniş tolerans
```

### Daha İyi Hız Kontrolü
```bash
# Agresif tracking:
param set ARV_SPEED_KP 400.0
param set ARV_SPEED_KI 50.0

# Yumuşak tracking:
param set ARV_SPEED_KP 100.0
param set ARV_SPEED_KI 10.0
```

## 🎓 Kod Yapısı

### SteeringController (GPIO-based)
```cpp
class SteeringController {
    void update(float current_angle, float dt,
                bool &aux1_enable, bool &aux4_direction) {
        float error = target_angle - current_angle;

        if (abs(error) < deadband) {
            aux1_enable = false;  // Dur
            return;
        }

        aux1_enable = true;  // Çalış
        aux4_direction = (error > 0);  // Yön
    }
};
```

### Rear Motor Speed Control (PID)
```cpp
void set_rear_motor_speed_control(float target, float current) {
    float error = target - current;

    // PID
    float P = error * Kp;
    integral += error * dt;
    float I = integral * Ki;
    float D = (error - last_error) / dt * Kd;

    // PWM
    pwm = base_pwm + P + I + D;
    set_pwm(pwm);
}
```

## 🔐 Güvenlik Özellikleri

### 1. Steering Angle Limiti
```cpp
if (abs(current_angle) > MAX_STEER) {
    // Force stop
    set_gpio(AUX1, HIGH);  // Disable motor
    WARNING("Angle limit exceeded!");
}
```

### 2. Speed Limiti
```cpp
if (current_speed > MAX_SPEED) {
    // Reduce PWM
    pwm = SAFE_PWM;
}
```

### 3. Encoder Validity Check
```cpp
if (!encoder_valid || encoder_stale) {
    // Stop autonomous
    state = EMERGENCY_STOP;
}
```

## 📚 Odometri Kullanımı (Gelecek)

Encoder verilerinden odometri oluşturma:

```cpp
// Ackermann kinematics
float L = wheelbase;
float delta = steering_angle;
float v = rear_wheel_speed;

// Calculate turning radius
float R = L / tan(delta);

// Calculate angular velocity
float omega = v / R;

// Update pose
x += v * cos(theta) * dt;
y += v * sin(theta) * dt;
theta += omega * dt;
```

## 🎉 Sonuç

**Sistem özeti:**
- ✅ Ön motor: GPIO digital + encoder feedback (±45° limit)
- ✅ Arka motor: PWM + PID speed control
- ✅ Autonomous state machine
- ✅ Obstacle avoidance
- ✅ Safety limits

**Şimdi test edebilirsin!** 🚀

Build → Flash → Test → Fine-tune PID → Enjoy autonomous driving! 🎊



