#pragma once
#include <Wire.h>
#include <stdint.h>

// ═══════════════════════════════════════════════════════════════════════════
//  BMI088 dual-axis IMU driver
//  Product: Bosch Sensortec SHUTTLE-BOARD-3.0-BMI088 (DigiKey 14617528)
//
//  The BMI088 has TWO completely separate I2C addresses — one for the
//  accelerometer and one for the gyroscope.  Both must be initialised
//  independently.
//
// ─── Shield wiring (Shuttle Board 3.0 → Arduino UNO Q) ─────────────────
//  Use I2C mode.  Shuttle Board P1 (8-pin) and P2 (6-pin) headers:
//
//  P1 signal connector:
//    Pin 1  CS_ACC      → 3.3 V  (HIGH = I2C mode for accelerometer)
//    Pin 2  SCK / SCL   → Arduino A5 / SCL
//    Pin 3  SDO1        → GND    (accel I2C addr = 0x18; use 3.3V for 0x19)
//    Pin 4  SDI / SDA   → Arduino A4 / SDA
//    Pin 5  GPIO4/CS_GYR→ 3.3 V  (HIGH = I2C mode for gyroscope)
//    Pin 6  GPIO5 / PS  → GND    (GND = I2C protocol; 3.3V = SPI)
//    Pin 7  GPIO6       → NC
//    Pin 8  GPIO7       → NC
//
//  P2 power connector:
//    Pin 1  VDD         → 3.3 V
//    Pin 2  VDDIO       → 3.3 V
//    Pin 3  GND         → GND
//    Pin 4  GPIO0       → NC
//    Pin 5  GPIO1       → NC
//    Pin 6  GPIO2/INT1  → NC  (optional: connect to any Arduino GPIO for data-ready)
//
//  Add 4.7 kΩ pull-up resistors on SDA and SCL to 3.3 V if the Arduino UNO Q
//  board support package does not already enable internal pull-ups on those lines.
// ═══════════════════════════════════════════════════════════════════════════

// ─── Accelerometer (I2C address set by SDO1 pin) ───────────────────────
#define BMI088_ACC_ADDR_LOW   0x18   // SDO1 = GND
#define BMI088_ACC_ADDR_HIGH  0x19   // SDO1 = VDD

#define BMI088_ACC_REG_CHIP_ID   0x00  // should return 0x1E
#define BMI088_ACC_REG_DATA      0x12  // ACC_X_LSB … ACC_Z_MSB  (6 bytes)
#define BMI088_ACC_REG_CONF      0x40  // ODR + bandwidth
#define BMI088_ACC_REG_RANGE     0x41  // g-range
#define BMI088_ACC_REG_PWR_CONF  0x7C  // 0x00=active, 0x03=suspend
#define BMI088_ACC_REG_PWR_CTRL  0x7D  // 0x04=sensor on, 0x00=sensor off

// ACC_RANGE values → sensitivity
#define BMI088_ACC_RANGE_3G   0x00   // 10920 LSB/g
#define BMI088_ACC_RANGE_6G   0x01   //  5460 LSB/g
#define BMI088_ACC_RANGE_12G  0x02   //  2730 LSB/g
#define BMI088_ACC_RANGE_24G  0x03   //  1365 LSB/g

// LSB/g for each range
#define BMI088_ACC_SCALE_3G   10920
#define BMI088_ACC_SCALE_6G    5460
#define BMI088_ACC_SCALE_12G   2730
#define BMI088_ACC_SCALE_24G   1365

// ACC_CONF: normal mode (bwp=0xA), 100 Hz ODR (0x08) → 0xA8
#define BMI088_ACC_CONF_100HZ  0xA8

// ─── Gyroscope (I2C address set by SDO2 / separate pin) ────────────────
#define BMI088_GYR_ADDR_LOW   0x68   // SDO2 = GND
#define BMI088_GYR_ADDR_HIGH  0x69   // SDO2 = VDD

#define BMI088_GYR_REG_CHIP_ID    0x00  // should return 0x0F
#define BMI088_GYR_REG_DATA       0x02  // RATE_X_LSB … RATE_Z_MSB  (6 bytes)
#define BMI088_GYR_REG_RANGE      0x0F
#define BMI088_GYR_REG_BANDWIDTH  0x10
#define BMI088_GYR_REG_LPM1       0x11  // 0x00=normal, 0x80=suspend
#define BMI088_GYR_REG_SOFTRESET  0x14  // write 0xB6

// GYRO_RANGE values
#define BMI088_GYR_RANGE_2000  0x00   //  16.384 LSB/°/s
#define BMI088_GYR_RANGE_1000  0x01   //  32.768 LSB/°/s
#define BMI088_GYR_RANGE_500   0x02   //  65.536 LSB/°/s
#define BMI088_GYR_RANGE_250   0x03   // 131.072 LSB/°/s
#define BMI088_GYR_RANGE_125   0x04   // 262.144 LSB/°/s

// GYRO_BANDWIDTH: 100 Hz ODR, 12 Hz filter = 0x05
#define BMI088_GYR_BW_100HZ  0x05

// ═══════════════════════════════════════════════════════════════════════════
class BMI088 {
public:
    // Call from setup().  Wire.begin() must already have been called.
    // Returns false if either sensor does not respond with the expected chip ID.
    bool begin(uint8_t acc_addr = BMI088_ACC_ADDR_LOW,
               uint8_t gyr_addr = BMI088_GYR_ADDR_LOW) {
        _acc_addr = acc_addr;
        _gyr_addr = gyr_addr;
        bool ok = true;
        ok &= _initAccel();
        ok &= _initGyro();
        return ok;
    }

    uint8_t accelChipId() const { return _acc_chip_id; }
    uint8_t gyroChipId()  const { return _gyr_chip_id; }

    // Returns false on I2C error.
    // Scale at ±3g default config: 1g = BMI088_ACC_SCALE_3G (10920) LSB
    bool readAccel(int16_t &x, int16_t &y, int16_t &z) {
        uint8_t buf[6];
        if (!_readRegs(_acc_addr, BMI088_ACC_REG_DATA, buf, 6)) return false;
        x = _s16(buf[0], buf[1]);
        y = _s16(buf[2], buf[3]);
        z = _s16(buf[4], buf[5]);
        return true;
    }

    // Returns false on I2C error.
    // Scale at ±1000°/s default config: 1°/s = 32.768 LSB
    bool readGyro(int16_t &x, int16_t &y, int16_t &z) {
        uint8_t buf[6];
        if (!_readRegs(_gyr_addr, BMI088_GYR_REG_DATA, buf, 6)) return false;
        x = _s16(buf[0], buf[1]);
        y = _s16(buf[2], buf[3]);
        z = _s16(buf[4], buf[5]);
        return true;
    }

private:
    uint8_t _acc_addr, _gyr_addr;
    uint8_t _acc_chip_id = 0, _gyr_chip_id = 0;

    // BMI088 accelerometer power-on sequence (datasheet §4.9):
    //   1. Dummy read from 0x7F to enable I2C interface
    //   2. Write ACC_PWR_CTRL = 0x04 (sensor on)
    //   3. Wait ≥ 50 ms
    //   4. Write ACC_PWR_CONF = 0x00 (active mode)
    //   5. Configure ODR/range, then wait ≥ 1 ms
    bool _initAccel() {
        _readReg(_acc_addr, 0x7F);           // dummy read — switches chip to I2C
        delay(1);

        _acc_chip_id = _readReg(_acc_addr, BMI088_ACC_REG_CHIP_ID);
        if (_acc_chip_id != 0x1E) return false;

        _writeReg(_acc_addr, BMI088_ACC_REG_PWR_CTRL,  0x04);  // power on
        delay(55);
        _writeReg(_acc_addr, BMI088_ACC_REG_PWR_CONF,  0x00);  // active mode
        delay(5);

        _writeReg(_acc_addr, BMI088_ACC_REG_CONF,  BMI088_ACC_CONF_100HZ);
        _writeReg(_acc_addr, BMI088_ACC_REG_RANGE, BMI088_ACC_RANGE_3G);
        delay(2);
        return true;
    }

    // BMI088 gyroscope: wakes up in normal mode by default; just configure.
    bool _initGyro() {
        _gyr_chip_id = _readReg(_gyr_addr, BMI088_GYR_REG_CHIP_ID);
        if (_gyr_chip_id != 0x0F) return false;

        _writeReg(_gyr_addr, BMI088_GYR_REG_LPM1,      0x00);  // normal mode
        _writeReg(_gyr_addr, BMI088_GYR_REG_RANGE,     BMI088_GYR_RANGE_1000);
        _writeReg(_gyr_addr, BMI088_GYR_REG_BANDWIDTH, BMI088_GYR_BW_100HZ);
        delay(30);
        return true;
    }

    // ── I2C primitives ───────────────────────────────────────────────────
    uint8_t _readReg(uint8_t addr, uint8_t reg) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        Wire.endTransmission(false);
        Wire.requestFrom(addr, (uint8_t)1);
        return Wire.available() ? Wire.read() : 0;
    }

    bool _readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        if (Wire.endTransmission(false) != 0) return false;
        Wire.requestFrom(addr, len);
        for (uint8_t i = 0; i < len; i++) {
            if (!Wire.available()) return false;
            buf[i] = Wire.read();
        }
        return true;
    }

    void _writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        Wire.write(val);
        Wire.endTransmission();
    }

    static int16_t _s16(uint8_t lo, uint8_t hi) {
        return (int16_t)((uint16_t)lo | ((uint16_t)hi << 8));
    }
};
