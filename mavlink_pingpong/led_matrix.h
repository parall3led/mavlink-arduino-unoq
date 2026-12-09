#pragma once
#include <Wire.h>
#include <stdint.h>
#include <string.h>

// ─── IS31FL3731 8×13 LED matrix driver ────────────────────────────────────
// Assumes IS31FL3731 LED driver IC connected over I2C.
// Default address 0x74 (AD pins tied low).  Wire.begin() must be called
// before begin(), or just let begin() call it (safe to call twice).
//
// LED addressing:  The IS31FL3731 has 9 rows × 16 columns internally.
// For an 8×13 matrix wired SW1–SW8 (rows) × CS1–CS13 (cols):
//   LED index  n = row * 16 + col   (row 0–7, col 0–12)
//   Enable reg byte = 0x00 + n/8,  bit = n%8
//   PWM    reg      = 0x24 + n

#define IS31_ROWS  8
#define IS31_COLS  13

// Brightness levels for display effects
#define IS31_DIM    40
#define IS31_MID   120
#define IS31_FULL  255

class LEDMatrix {
public:
    // addr: I2C address of IS31FL3731 (0x74 default)
    bool begin(uint8_t addr = 0x74) {
        _addr = addr;
        Wire.begin();

        // Shutdown → wake sequence (clears all state)
        selectPage(0x0B);                  // function register page
        writeReg(0x0A, 0x00);              // shutdown
        delay(10);
        writeReg(0x0A, 0x01);              // normal operation
        delay(10);

        // Picture mode, display frame 0
        writeReg(0x00, 0x00);              // config: picture mode
        writeReg(0x01, 0x00);              // picture display: frame 0

        // Enable all 8×13 LEDs in frame 0
        selectPage(0x00);                  // frame 0 page
        _setEnableRegs();

        // Clear display
        clear();
        show();
        return true;
    }

    void clear() {
        memset(_fb, 0, sizeof(_fb));
    }

    void fill(uint8_t brightness) {
        memset(_fb, brightness, sizeof(_fb));
    }

    void setPixel(uint8_t row, uint8_t col, uint8_t brightness) {
        if (row < IS31_ROWS && col < IS31_COLS)
            _fb[row][col] = brightness;
    }

    uint8_t getPixel(uint8_t row, uint8_t col) const {
        if (row < IS31_ROWS && col < IS31_COLS)
            return _fb[row][col];
        return 0;
    }

    // Add brightness to a pixel, clamping at 255
    void addPixel(uint8_t row, uint8_t col, uint8_t brightness) {
        if (row < IS31_ROWS && col < IS31_COLS) {
            uint16_t v = _fb[row][col] + brightness;
            _fb[row][col] = v > 255 ? 255 : (uint8_t)v;
        }
    }

    // Push framebuffer to IS31FL3731.
    // Writes each row as a separate I2C transaction (13 bytes + register byte)
    // to stay within Wire's internal buffer limits.
    void show() {
        selectPage(0x00);  // frame 0
        for (uint8_t r = 0; r < IS31_ROWS; r++) {
            uint8_t start_reg = 0x24 + (uint8_t)(r * 16);
            Wire.beginTransmission(_addr);
            Wire.write(start_reg);
            for (uint8_t c = 0; c < IS31_COLS; c++)
                Wire.write(_fb[r][c]);
            Wire.endTransmission();
        }
    }

private:
    uint8_t _addr;
    uint8_t _fb[IS31_ROWS][IS31_COLS];

    void selectPage(uint8_t page) {
        Wire.beginTransmission(_addr);
        Wire.write(0xFD);   // command register
        Wire.write(page);
        Wire.endTransmission();
    }

    void writeReg(uint8_t reg, uint8_t val) {
        Wire.beginTransmission(_addr);
        Wire.write(reg);
        Wire.write(val);
        Wire.endTransmission();
    }

    // Write enable-register bits for all 8×13 positions in frame 0.
    // Called once during begin(); assumes page 0x00 is already selected.
    void _setEnableRegs() {
        uint8_t enable[18] = {0};
        for (uint8_t r = 0; r < IS31_ROWS; r++) {
            for (uint8_t c = 0; c < IS31_COLS; c++) {
                uint8_t n = r * 16 + c;
                enable[n / 8] |= (1 << (n % 8));
            }
        }
        Wire.beginTransmission(_addr);
        Wire.write(0x00);   // enable registers start at 0x00
        for (uint8_t i = 0; i < 18; i++)
            Wire.write(enable[i]);
        Wire.endTransmission();
    }
};
