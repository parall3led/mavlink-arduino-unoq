#include <Arduino.h>
#include "../mavlink_pingpong/led_matrix.h"

// Flash through several patterns to verify the IS31FL3731 is wired correctly
// and that the 8×13 LED index math matches the physical layout.
// Expected on Serial: one line per pattern step.

LEDMatrix matrix;

void wait(uint16_t ms) {
    matrix.show();
    delay(ms);
}

void setup() {
    Serial.begin(115200);
    Wire.begin();

    bool ok = matrix.begin();
    Serial.print("LED matrix begin: ");
    Serial.println(ok ? "OK" : "FAIL (check IS31FL3731 I2C address 0x74)");

    // ── Test 1: full brightness on, then off ──────────────────────────
    Serial.println("Test 1: all LEDs full brightness");
    matrix.fill(255);
    wait(800);
    matrix.clear();
    wait(300);

    // ── Test 2: one row at a time (top → bottom) ──────────────────────
    Serial.println("Test 2: row sweep");
    for (uint8_t r = 0; r < IS31_ROWS; r++) {
        matrix.clear();
        for (uint8_t c = 0; c < IS31_COLS; c++)
            matrix.setPixel(r, c, 180);
        wait(150);
    }
    matrix.clear();
    wait(200);

    // ── Test 3: one column at a time (left → right) ───────────────────
    Serial.println("Test 3: column sweep");
    for (uint8_t c = 0; c < IS31_COLS; c++) {
        matrix.clear();
        for (uint8_t r = 0; r < IS31_ROWS; r++)
            matrix.setPixel(r, c, 180);
        wait(120);
    }
    matrix.clear();
    wait(200);

    // ── Test 4: moving dot ────────────────────────────────────────────
    Serial.println("Test 4: moving dot");
    for (uint8_t r = 0; r < IS31_ROWS; r++) {
        for (uint8_t c = 0; c < IS31_COLS; c++) {
            matrix.clear();
            matrix.setPixel(r, c, 255);
            wait(60);
        }
    }
    matrix.clear();
    wait(200);

    // ── Test 5: heartbeat + ping flash pattern (same as main sketch) ──
    Serial.println("Test 5: heartbeat strip (bottom row fade)");
    for (int b = 255; b >= 0; b -= 5) {
        matrix.clear();
        for (uint8_t c = 0; c < IS31_COLS; c++)
            matrix.setPixel(7, c, (uint8_t)b);
        wait(12);
    }

    Serial.println("Test 6: ping flash (full-matrix fade)");
    for (int b = 180; b >= 0; b -= 4) {
        matrix.fill((uint8_t)b);
        wait(10);
    }

    // ── Test 7: static crosshair (IMU-not-ready fallback) ─────────────
    Serial.println("Test 7: center crosshair (IMU fallback state)");
    matrix.clear();
    for (uint8_t c = 0; c < IS31_COLS; c++) matrix.setPixel(3, c, 20);
    for (uint8_t r = 0; r < IS31_ROWS;  r++) matrix.setPixel(r, 6, 20);
    wait(1000);

    // ── Test 8: tilt bubble at center ─────────────────────────────────
    Serial.println("Test 8: tilt bubble at center (as if board is level)");
    matrix.clear();
    matrix.setPixel(2, 5, IS31_DIM);  matrix.setPixel(2, 6, IS31_MID);  matrix.setPixel(2, 7, IS31_DIM);
    matrix.setPixel(3, 5, IS31_MID);  matrix.setPixel(3, 6, IS31_FULL); matrix.setPixel(3, 7, IS31_MID);
    matrix.setPixel(4, 5, IS31_DIM);  matrix.setPixel(4, 6, IS31_MID);  matrix.setPixel(4, 7, IS31_DIM);
    wait(1500);

    matrix.clear();
    matrix.show();
    Serial.println("Matrix tests complete.");
}

void loop() {
    // Slow breathing on idle to confirm the chip stays responsive
    static uint8_t b   = 0;
    static int8_t  dir = 2;
    matrix.fill(b);
    matrix.show();
    b += dir;
    if (b >= 80 || b == 0) dir = -dir;
    delay(20);
}
