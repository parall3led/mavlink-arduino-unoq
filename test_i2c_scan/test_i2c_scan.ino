#include <Arduino.h>
#include <Wire.h>

// Scan the I2C bus and report all responding addresses.
// Expected with BMI088 + IS31FL3731:
//   0x18 — BMI088 accelerometer  (SDO1 = GND)
//   0x68 — BMI088 gyroscope      (SDO2 = GND)
//   0x74 — IS31FL3731 LED driver (AD pins = GND)
//
// If 0x18 or 0x68 are missing: check CS/PS pin ties on the shuttle board.
// If 0x74 is missing: check onboard LED matrix power/connection.

void setup() {
    Serial.begin(115200);
    Wire.begin();
    delay(500);

    Serial.println("\nI2C bus scan:");
    Serial.println("─────────────────────────────");

    uint8_t found = 0;
    for (uint8_t addr = 1; addr < 127; addr++) {
        Wire.beginTransmission(addr);
        uint8_t err = Wire.endTransmission();
        if (err == 0) {
            Serial.print("  0x");
            if (addr < 0x10) Serial.print("0");
            Serial.print(addr, HEX);

            // Annotate known addresses
            if (addr == 0x18) Serial.print("  ← BMI088 accelerometer");
            if (addr == 0x19) Serial.print("  ← BMI088 accelerometer (SDO1=VDD)");
            if (addr == 0x68) Serial.print("  ← BMI088 gyroscope");
            if (addr == 0x69) Serial.print("  ← BMI088 gyroscope (SDO2=VDD)");
            if (addr == 0x74) Serial.print("  ← IS31FL3731 LED matrix");
            if (addr == 0x77) Serial.print("  ← possible barometer/other");
            Serial.println();
            found++;
        }
    }

    Serial.println("─────────────────────────────");
    Serial.print(found);
    Serial.println(" device(s) found.");

    // Quick verdict
    bool acc_ok = false, gyr_ok = false, led_ok = false;
    Wire.beginTransmission(0x18); acc_ok = (Wire.endTransmission() == 0);
    Wire.beginTransmission(0x68); gyr_ok = (Wire.endTransmission() == 0);
    Wire.beginTransmission(0x74); led_ok = (Wire.endTransmission() == 0);

    Serial.println();
    Serial.print("BMI088 accel  (0x18): "); Serial.println(acc_ok ? "FOUND" : "MISSING");
    Serial.print("BMI088 gyro   (0x68): "); Serial.println(gyr_ok ? "FOUND" : "MISSING");
    Serial.print("LED matrix    (0x74): "); Serial.println(led_ok ? "FOUND" : "MISSING");
}

void loop() {}
