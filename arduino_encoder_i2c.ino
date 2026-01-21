#include <Wire.h>

#define I2C_SLAVE_ADDR 0x10
#define FRONT_ENC_A 2
#define FRONT_ENC_B 3
#define REAR_ENC_A 18
#define REAR_ENC_B 19

struct EncoderPacket {
    int32_t front_relative;    // Home position'dan fark (encoder counts)
    int32_t rear_absolute;     // Toplam mesafe (encoder counts)
    int16_t front_angle_deg;   // Hesaplanmış açı (derece × 10, örn: 450 = 45.0°)
    int16_t rear_rpm;          // Arka motor RPM
    uint32_t timestamp_ms;     // Zaman damgası
    uint8_t status;            // Status flags (home set, valid data, etc.)
} __attribute__((packed));     // Total: 17 bytes

volatile int32_t front_encoder_count = 0;
volatile int32_t rear_encoder_count = 0;

// Home position (ilk okuma)
int32_t front_home_position = 0;
bool home_position_set = false;

EncoderPacket packet;

// Steering konfigürasyonu (Arduino'da ayarlanacak)
const float FRONT_ENCODER_PPR = 1024.0;     // Pulse per revolution
const float FRONT_GEAR_RATIO = 1.0;         // Motor:wheel gear ratio
const float DEGREES_PER_REV = 360.0;        // Bir tam dönüş = 360°
const float STEERING_SCALE = 1.0;           // İnce ayar için scale factor

// Limits
const float MAX_ANGLE_LEFT = -45.0;         // Sol limit
const float MAX_ANGLE_RIGHT = 45.0;         // Sağ limit

void setup() {
    // Encoder pins
    pinMode(FRONT_ENC_A, INPUT_PULLUP);
    pinMode(FRONT_ENC_B, INPUT_PULLUP);
    pinMode(REAR_ENC_A, INPUT_PULLUP);
    pinMode(REAR_ENC_B, INPUT_PULLUP);

    // Interrupts
    attachInterrupt(digitalPinToInterrupt(FRONT_ENC_A), frontEncoderISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(REAR_ENC_A), rearEncoderISR, CHANGE);

    // I2C slave
    Wire.begin(I2C_SLAVE_ADDR);
    Wire.onRequest(sendData);

    // Serial debug (optional)
    Serial.begin(115200);

    // İlk home position ayarlanacak
    delay(100);
    set_home_position();
}

void set_home_position() {
    front_home_position = front_encoder_count;
    home_position_set = true;
    packet.status |= 0x01;  // Home position set flag

    Serial.print("Home position set: ");
    Serial.println(front_home_position);
}

void frontEncoderISR() {
    // Quadrature decode
    if (digitalRead(FRONT_ENC_A) == digitalRead(FRONT_ENC_B)) {
        front_encoder_count++;
    } else {
        front_encoder_count--;
    }
}

void rearEncoderISR() {
    // Quadrature decode
    if (digitalRead(REAR_ENC_A) == digitalRead(REAR_ENC_B)) {
        rear_encoder_count++;
    } else {
        rear_encoder_count--;
    }
}

float calculate_angle(int32_t relative_count) {
    // Encoder count → Derece
    float revolutions = (float)relative_count / FRONT_ENCODER_PPR;
    float angle = revolutions * DEGREES_PER_REV / FRONT_GEAR_RATIO;
    angle *= STEERING_SCALE;  // Scale factor

    // Clamp to limits
    if (angle < MAX_ANGLE_LEFT) angle = MAX_ANGLE_LEFT;
    if (angle > MAX_ANGLE_RIGHT) angle = MAX_ANGLE_RIGHT;

    return angle;
}

int16_t calculate_rear_rpm() {
    static int32_t last_count = 0;
    static uint32_t last_time = 0;

    uint32_t now = millis();
    uint32_t dt = now - last_time;

    if (dt > 0 && dt < 1000) {  // Sanity check
        int32_t delta = rear_encoder_count - last_count;
        float revolutions = (float)delta / FRONT_ENCODER_PPR;
        float rpm = (revolutions / dt) * 60000.0;  // RPM hesaplama

        last_count = rear_encoder_count;
        last_time = now;

        return (int16_t)rpm;
    }

    return 0;
}

void loop() {
    static uint32_t last_update = 0;
    uint32_t now = millis();

    if (now - last_update >= 50) {  // 20 Hz update
        // Calculate relative position
        int32_t relative = front_encoder_count - front_home_position;

        // Calculate angle
        float angle = calculate_angle(relative);

        // Prepare packet
        packet.front_relative = relative;
        packet.rear_absolute = rear_encoder_count;
        packet.front_angle_deg = (int16_t)(angle * 10.0);  // × 10 for precision
        packet.rear_rpm = calculate_rear_rpm();
        packet.timestamp_ms = now;

        // Status flags
        packet.status = 0;
        if (home_position_set) packet.status |= 0x01;
        if (abs(relative) > 0) packet.status |= 0x02;  // Movement detected

        last_update = now;

        // Debug output
        if (Serial) {
            Serial.print("Angle: ");
            Serial.print(angle, 1);
            Serial.print("° (");
            Serial.print(relative);
            Serial.print(" counts), Rear: ");
            Serial.println(rear_encoder_count);
        }
    }

    // Home position reset komutu (isteğe bağlı)
    // Örnek: Serial'den 'H' karakteri gelirse home reset
    if (Serial.available() && Serial.read() == 'H') {
        set_home_position();
    }
}

void sendData() {
    Wire.write((uint8_t*)&packet, sizeof(packet));
}
