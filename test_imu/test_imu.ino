#include <Arduino.h>
#include "../mavlink_pingpong/bmi10880.h"

// Streams raw BMI088 accel + gyro data to Serial at 10 Hz.
// Open Serial monitor at 115200.
//
// Sanity checks:
//   1. Chip IDs: accel=0x1E, gyro=0x0F
//   2. At rest, flat:   AX≈0, AY≈0, AZ≈+10920 (1g, ±3g range = 10920 LSB/g)
//   3. Tilted on X edge: AX approaches ±10920
//   4. Gyro at rest: all channels near 0 (may drift a few counts — normal)
//   5. Rotating: gyro values change, return near 0 when stopped

BMI088 imu;

void setup() {
    Serial.begin(115200);
    Wire.begin();
    delay(200);

    Serial.println("BMI088 raw data test");
    Serial.println("────────────────────");

    bool ok = imu.begin();
    Serial.print("begin():      "); Serial.println(ok ? "OK" : "FAIL");
    Serial.print("accel chip ID: 0x"); Serial.print(imu.accelChipId(), HEX);
    Serial.println(imu.accelChipId() == 0x1E ? "  (correct)" : "  !! expected 0x1E");
    Serial.print("gyro  chip ID: 0x"); Serial.print(imu.gyroChipId(), HEX);
    Serial.println(imu.gyroChipId() == 0x0F ? "  (correct)" : "  !! expected 0x0F");
    Serial.println();
    Serial.println("AX\tAY\tAZ\t|\tGX\tGY\tGZ");
}

void loop() {
    int16_t ax, ay, az, gx, gy, gz;
    bool a_ok = imu.readAccel(ax, ay, az);
    bool g_ok = imu.readGyro(gx, gy, gz);

    if (a_ok) {
        Serial.print(ax); Serial.print('\t');
        Serial.print(ay); Serial.print('\t');
        Serial.print(az);
    } else {
        Serial.print("ERR\tERR\tERR");
    }

    Serial.print("\t|\t");

    if (g_ok) {
        Serial.print(gx); Serial.print('\t');
        Serial.print(gy); Serial.print('\t');
        Serial.println(gz);
    } else {
        Serial.println("ERR\tERR\tERR");
    }

    delay(100);   // 10 Hz output
}
