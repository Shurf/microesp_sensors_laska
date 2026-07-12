#pragma once

#include <stdint.h>

// Pin layout optimised for physical wire routing on a standard 30-pin
// ESP32-WROOM DevKit: each device gets a compact cluster of adjacent pins.
//
// LEFT column (top→bottom): 3V3, GND, 15, 2, 4, 16, 17, 5, 18, 19, GND,
//   21, RXD, TXD, 22, 23. Used for μSUP (top) + display (middle).
// RIGHT column (top→bottom): VIN, GND, 13, 12, 14, 27, 26, 25, ... Used
//   for ZE15 (top-right, needs 5 V from VIN).

// --- μSUP-4x-to-DIP adapter for SCD41 + BME688 (top-left cluster) ---
// 3V3 → adapter VCC, GND → adapter GND, GPIO 15 → SCL, GPIO 4 → SDA.
// GPIO 2 (between 15 and 4) is skipped — strapping pin.
constexpr int PIN_SDA = 4;
constexpr int PIN_SCL = 15;

// --- GC9A01 240×240 round display (middle-left cluster) ---
// SCK/MOSI routed via GPIO matrix (not VSPI native 18/23) to sit on
// physically-convenient rows. The explicit SPI.begin() in the display
// class keeps GPIO 18/19 free as DC/RST.
constexpr int PIN_DISP_CS   = 5;    // row 8
constexpr int PIN_DISP_DC   = 18;   // row 9
constexpr int PIN_DISP_RST  = 19;   // row 10
constexpr int PIN_DISP_MOSI = 21;   // row 12 (display "SDA")
constexpr int PIN_DISP_SCK  = 22;   // row 15 (display "SCL")

// Panel rotation: 0/1/2/3 = 0°/90°/180°/270°.

#ifdef USE_EPAPER_DISPLAY
constexpr uint8_t DISP_ROTATION = 0;
#else
constexpr uint8_t DISP_ROTATION = 1;
#endif

// Extra BUSY input for the e-paper display (input only, GxEPD2 uses it to
// wait for panel refreshes). Only wired when USE_EPAPER_DISPLAY is set.
// GPIO 16 sits in the middle-left cluster next to the display's SPI pins.
constexpr int PIN_DISP_BUSY = 16;

// LaskaKit BME688 module: SDO pulled high → address 0x77.
constexpr uint8_t BME688_ADDR = 0x77;

// --- Winsen ZE15-CO (top-right cluster, needs 5 V from VIN) ---
// WARNING: GPIO 12 is the flash-voltage strapping pin (MTDI). If the
// ZE15's RX input has a pull-up strong enough to hold GPIO 12 high at
// boot, the ESP32 will configure flash SPI at 1.8 V and boot-loop with
// "boot_comm: mismatch chip ID". Migration path: move TX to GPIO 14
// (adjacent row) or add a 10 kΩ pull-down from GPIO 12 to GND.
constexpr int PIN_ZE15_RX = 13;
constexpr int PIN_ZE15_TX = 12;
constexpr int ZE15_UART_NUM = 2;  // HardwareSerial peripheral index

// --- SCD41 temperature offset compensation ---
// Sensor subtracts this from its raw reading. Factory default is 4.0 °C;
// we bump to 5.0 to account for a small extra self-heat on this board.
// Tune with: new_offset = current_offset + (reported_T - reference_T)
constexpr float SCD41_TEMP_OFFSET_C = 5.0f;

// --- Refresh intervals ---
constexpr unsigned long PRINT_INTERVAL_MS   = 15000;  // serial + POST

// Display redraw cadence is display-type specific. The GC9A01 (LCD, ~10 ms
// per fillScreen at 10 MHz) can happily refresh every few seconds. E-paper
// takes ~2 s per full refresh AND each cycle counts toward the panel's
// ~1 M-cycle rated lifetime — bump to 60 s to stretch that lifetime to
// years of continuous operation.
#ifdef USE_EPAPER_DISPLAY
constexpr unsigned long DISPLAY_INTERVAL_MS = 60000;
#else
constexpr unsigned long DISPLAY_INTERVAL_MS = 5000;
#endif
