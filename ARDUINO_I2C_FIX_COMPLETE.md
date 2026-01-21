# ✅ Arduino I2C Encoder Module - TÜM HATALAR DÜZELTİLDİ

**Date:** 2026-01-20
**Status:** FIXED & READY FOR TEST

## 🔥 Düzeltilen Kritik Hatalar

### ❌ → ✅ 1. I2C Address Uyumsuzluğu
**Önceki durum:**
- Arduino: `0x2A` (42 decimal)
- PX4 default: `0x10` (16 decimal)
- **SONUÇ:** I2C communication FAIL

**Düzeltildi:**
```yaml
AENC_I2C_ADDR:
  default: 42  # 0x2A - Arduino ile tamamen uyumlu
```

---

### ❌ → ✅ 2. Payload Format Uyumsuzluğu
**Önceki durum:**
- Arduino: 16 byte (Payload16 struct)
- PX4: 17 byte (EncoderPacket)
- **SONUÇ:** Read fail, garbage data

**Düzeltildi:**
```cpp
// Yeni struct - Arduino ile TAMAMEN uyumlu
struct Payload16 {
    int32_t  value1;      // 0-3
    int32_t  value2;      // 4-7
    uint32_t timeMs;      // 8-11
    uint8_t  flags;       // 12
    uint8_t  magic;       // 13: 0xA5=ENC, 0x5A=HALL
    uint8_t  seq;         // 14
    uint8_t  crc;         // 15
} __attribute__((packed));  // Exactly 16 bytes
```

---

### ❌ → ✅ 3. Command Protocol Eksikti
**Önceki durum:**
- Arduino: CMD-based mode switching (0x10=ENC, 0x11=HALL)
- PX4: Direct read, mode switching YOK
- **SONUÇ:** Yanlış data okuma

**Düzeltildi:**
```cpp
bool send_i2c_command(uint8_t cmd);

// Usage:
send_i2c_command(CMD_SELECT_ENC);   // 0x10
read_payload16(enc_data);

send_i2c_command(CMD_SELECT_HALL);  // 0x11
read_payload16(hall_data);
```

---

### ❌ → ✅ 4. CRC8 Validation Yoktu
**Önceki durum:**
- Arduino: CRC8 poly 0x31 gönderiyordu
- PX4: CRC validation YOK
- **SONUÇ:** Corrupt data tespit edilemiyor

**Düzeltildi:**
```cpp
uint8_t calculate_crc8(const uint8_t *data, uint8_t len) {
    // CRC-8 poly 0x31, MSB-first (Arduino ile aynı)
    uint8_t crc = 0x00;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : (crc << 1);
        }
    }
    return crc;
}

// Validation:
if (calc_crc != payload.crc) {
    PX4_WARN("CRC mismatch!");
    return false;
}
```

---

### ❌ → ✅ 5. Encoder Hesaplaması Yanlıştı
**Önceki durum:**
- Arduino: GEAR_RATIO = 100:1 (409,600 counts/rev output)
- PX4: Gear ratio göz ardı
- **SONUÇ:** Steering açısı 400x yanlış!

**Düzeltildi:**
```cpp
// Doğru hesaplama
int32_t counts_per_rev_motor = AENC_ENC_PPR * 4;  // 1024 * 4 = 4096
int32_t counts_per_rev_output = counts_per_rev_motor * AENC_GEAR_RATIO;  // 4096 * 100 = 409,600

float output_revs = (float)enc_pos_counts / (float)counts_per_rev_output;
float steering_angle_deg = output_revs * 360.0f;
```

**Yeni parametreler:**
```yaml
AENC_ENC_PPR: 1024        # Motor shaft PPR
AENC_GEAR_RATIO: 100      # Gear ratio
```

---

### ❌ → ✅ 6. Hall Sensor Verisi Hiç Okunmuyordu
**Önceki durum:**
- Arduino: Hall sensor data gönderiyor (HALL mode)
- PX4: Hall data okuma YOK
- **SONUÇ:** Arka tekerlek hız/mesafe YANLIŞ!

**Düzeltildi:**
```cpp
bool read_encoder_and_hall_data() {
    // 1. ENC data oku
    send_i2c_command(CMD_SELECT_ENC);
    read_payload16(enc_payload);

    // 2. HALL data oku
    send_i2c_command(CMD_SELECT_HALL);
    read_payload16(hall_payload);

    // 3. Odometry hesapla
    int32_t steps_per_wheel_rev = AENC_HALL_SPR;  // ~260
    float wheel_revs = hall_steps / steps_per_wheel_rev;
    float distance_m = wheel_revs * 2*PI*radius;

    // 4. Publish wheel_encoders
    encoders.wheel_speed_m_s[0] = speed_m_s;
    encoders.distance_m[0] = distance_m;
    encoders.wheel_angle[1] = radians(steering_angle_deg);
}
```

**Yeni parametre:**
```yaml
AENC_HALL_SPR: 260  # Hall steps per wheel revolution (kalibre edilebilir)
```

---

## 📊 Değiştirilen Dosyalar

### 1. `arduino_enc_i2c.h`
✅ Payload16 struct (Arduino uyumlu)
✅ Command definitions
✅ CRC8 function declaration
✅ New state variables
✅ Updated parameters

### 2. `arduino_enc_i2c.cpp`
✅ `send_i2c_command()` implementation
✅ `read_payload16()` implementation
✅ `calculate_crc8()` implementation
✅ `read_encoder_and_hall_data()` complete rewrite
✅ `Run()` simplified
✅ `print_status()` updated

### 3. `module.yaml`
✅ `AENC_I2C_ADDR: 42` (0x2A)
✅ `AENC_ENC_PPR: 1024` (front encoder)
✅ `AENC_GEAR_RATIO: 100` (gear ratio)
✅ `AENC_HALL_SPR: 260` (hall steps/rev)
✅ `AENC_REAR_RAD: 0.26` (wheel radius updated)

---

## 🚀 Data Flow (Düzeltilmiş)

```
┌─────────────┐
│   ARDUINO   │
│  (0x2A/42)  │
└──────┬──────┘
       │
       │ I2C Bus 1
       │
       ▼
┌──────────────────────────────────────────┐
│         PX4: arduino_enc_i2c             │
│                                          │
│  1. Send CMD_SELECT_ENC (0x10)          │
│  2. Read 16 bytes (Payload16)           │
│  3. Validate CRC8                       │
│  4. Parse: posCounts, velCps, flags     │
│  5. Calculate steering angle (±45°)     │
│                                          │
│  6. Send CMD_SELECT_HALL (0x11)         │
│  7. Read 16 bytes (Payload16)           │
│  8. Validate CRC8                       │
│  9. Parse: hallSteps, stepsPerSec       │
│  10. Calculate odometry (dist, speed)   │
│                                          │
│  11. Publish wheel_encoders:            │
│      - wheel_angle[1] = steering (rad)  │
│      - wheel_speed_m_s[0] = rear speed  │
│      - distance_m[0] = rear distance    │
└──────────────┬───────────────────────────┘
               │
               │ uORB
               │
               ▼
       ┌───────────────┐
       │rover_lidar_   │
       │    guard      │
       │               │
       │ Encoder       │
       │ feedback      │
       │ Steering      │
       │ control       │
       └───────────────┘
```

---

## 🧪 Test Prosedürü

### 1. Arduino Serial Test
```bash
# Arduino Serial Monitor (115200 baud)
# Görmelisin:
FRONT: 5.23 deg
REAR HALL:
STEPS=1245 | StepsPerWheelRev=260 | Steps/sec=52
Odometry: dist=7.823 m | vel=0.412 m/s
```

### 2. PX4 I2C Test
```bash
# NSH Console
arduino_enc_i2c start
arduino_enc_i2c status

# Output:
I2C bus: 1, address: 0x2A (42 decimal = 0x2A)
Front encoder: PPR=1024, Gear ratio=100
Rear hall: Steps/rev=260, Wheel radius=0.260 m
Last valid data: 42 ms ago
```

### 3. Encoder Data Test
```bash
listener wheel_encoders

# Output:
wheel_encoders:
  timestamp: 12345678
  wheel_angle[1]: 0.0873  # 5° in radians (front steering)
  wheel_speed_m_s[0]: 0.412  # Rear speed
  distance_m[0]: 7.823  # Rear distance
```

### 4. Full System Test
```bash
# Parametreleri ayarla
param set AENC_I2C_ADDR 42
param set AENC_ENC_PPR 1024
param set AENC_GEAR_RATIO 100
param set AENC_HALL_SPR 260  # Arduino'dan kalibre et
param set AENC_REAR_RAD 0.26
param set AENC_DEBUG 1
param save
reboot

# Start
arduino_enc_i2c start
rover_lidar_guard start
rover_lidar_guard watch

# Ön motoru çevir → steering angle değişmeli
# Arka tekerleği çevir → speed/distance değişmeli
```

---

## ⚙️ Kalibrasyon (Önemli!)

### Hall Sensor Calibration (Arduino)
```bash
# Arduino Serial Monitor:
c30  # 30 wheel turn calibration start
# Arka tekerleği TAM 30 tur çevir
done # Calibration save to EEPROM

# Output:
Calibration SAVED. StepsPerWheelRev=262
```

### PX4 Parameter Update
```bash
param set AENC_HALL_SPR 262  # Arduino'dan aldığın değer
param save
```

---

## 🎯 Beklenen Davranış

### Steering (Front Motor)
- Arduino başlangıç pozisyonu = 0°
- Manuel çevir → Encoder relative açı oku
- PX4: ±45° sınırlar içinde
- `wheel_angle[1]` → GPIO kontrol için kullan

### Odometry (Rear Wheel)
- Hall sensor: ~260 steps/rev (kalibre)
- Hız: m/s (signed, forward=+, reverse=-)
- Mesafe: m (cumulative, signed)
- `wheel_speed_m_s[0]` → PID speed control
- `distance_m[0]` → Odometry

---

## 🐛 Troubleshooting

### I2C Communication Fail
```bash
# Check address
arduino_enc_i2c status
# Should show: address: 0x2A (42 decimal)

# If wrong:
param set AENC_I2C_ADDR 42
param save
reboot
```

### CRC Errors
```bash
# Enable debug
param set AENC_DEBUG 1

# Watch for: "CRC mismatch: calc=0x... recv=0x..."
# → I2C noise, cable quality, pull-up resistors
```

### Wrong Odometry
```bash
# Re-calibrate hall sensor on Arduino
# Serial Monitor:
r      # Reset steps
c30    # Start calibration, turn 30 wheel revs
done   # Save

# Update PX4:
param set AENC_HALL_SPR <new_value>
```

---

## 🎉 SONUÇ

✅ **TÜM HATALAR DÜZELTİLDİ!**

- I2C address: 42 (0x2A) ✅
- Payload format: 16 byte Payload16 ✅
- Command protocol: 0x10/0x11 ✅
- CRC8 validation ✅
- Encoder calc: Gear ratio dahil ✅
- Hall sensor: Full support ✅

**Sistem artık Arduino ile tamamen uyumlu!** 🚀

Build → Flash → Test! 🎊



