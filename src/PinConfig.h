#pragma once

#include <stdint.h>

// Two supported boards, selected by a build flag in platformio.ini:
//   BOARD_UPESY_WROOM  — uPesy ESP32-WROOM DevKit (GC9A01 or e-paper)
//   BOARD_LASKAKIT_C3  — LaskaKit ESP32-C3-LPKit v4.0 (e-paper only)

#if defined(BOARD_UPESY_WROOM)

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

// This board feeds the μSUP rail straight from 3V3 — nothing to switch on.
constexpr int PIN_USUP_EN = -1;

// --- GC9A01 240×240 round display (middle-left cluster) ---
// SCK/MOSI routed via GPIO matrix (not VSPI native 18/23) to sit on
// physically-convenient rows. The explicit SPI.begin() in the display
// class keeps GPIO 18/19 free as DC/RST.
constexpr int PIN_DISP_CS   = 5;    // row 8
constexpr int PIN_DISP_DC   = 18;   // row 9
constexpr int PIN_DISP_RST  = 19;   // row 10
constexpr int PIN_DISP_MOSI = 21;   // row 12 (display "SDA")
constexpr int PIN_DISP_SCK  = 22;   // row 15 (display "SCL")

// Extra BUSY input for the e-paper display (input only, GxEPD2 uses it to
// wait for panel refreshes). Only wired when USE_EPAPER_DISPLAY is set.
// GPIO 16 sits in the middle-left cluster next to the display's SPI pins.
constexpr int PIN_DISP_BUSY = 16;

// --- Winsen ZE15-CO (top-right cluster, needs 5 V from VIN) ---
// WARNING: GPIO 12 is the flash-voltage strapping pin (MTDI). If the
// ZE15's RX input has a pull-up strong enough to hold GPIO 12 high at
// boot, the ESP32 will configure flash SPI at 1.8 V and boot-loop with
// "boot_comm: mismatch chip ID". Migration path: move TX to GPIO 14
// (adjacent row) or add a 10 kΩ pull-down from GPIO 12 to GND.
#define ZE15_ENABLED 1
constexpr int PIN_ZE15_RX = 13;
constexpr int PIN_ZE15_TX = 12;
constexpr int ZE15_UART_NUM = 2;  // HardwareSerial peripheral index

#elif defined(BOARD_LASKAKIT_C3)

#ifndef USE_EPAPER_DISPLAY
#error "LaskaKit C3: e-paper only. The GC9A01 could not be driven reliably \
on this chip's SPI — that is why the project moved to the WROOM. Build the \
round display on env:upesy_wroom."
#endif

// LaskaKit ESP32-C3-LPKit v4.0. The C3 exposes GPIO 0-10 and 18-21 only:
//   18/19 → native USB D-/D+, unusable.
//   20/21 → UART0 pads; freed for the ZE15 because the console runs over
//           native USB (ARDUINO_USB_CDC_ON_BOOT=1).
//   2/8/9 → strapping pins. 9 is also the BOOT button.
//   0     → tied to the battery-voltage divider.
// That leaves exactly enough pins; there is no slack here.

// --- μŠup connector (SCD41 + BME688) ---
// Fixed by the board: LaskaKit's own examples call Wire.begin(8, 10) for
// LPKit v2 and later. (v1 boards used 19/18 — not supported here, those
// pins are the USB lines on this pinout.)
constexpr int PIN_SDA = 8;
constexpr int PIN_SCL = 10;

// The μŠup connector's 3V3 is fed by a second, switchable LDO. It stays OFF
// after reset, so the sensors do not appear on the bus until this pin is
// driven HIGH — an I2C scan before that returns zero devices.
constexpr int PIN_USUP_EN = 4;

// --- 2.9" e-paper (GxEPD2) ---
// SCK/MOSI on the C3's native FSPI pins; the rest are plain GPIO matrix.
//
// DC and RST sit on the old UART0 pads (21/20). Those are free because the
// console runs over native USB and the ZE15 is unpopulated on this board —
// and they are worth spending here because every remaining alternative is a
// compromised pin: 2/8/9 are strapping, 9 is the BOOT button, 0 hangs off the
// battery divider. DC in particular must be a clean, fast push-pull output:
// if it fails to toggle, the panel reads the whole SPI stream as commands and
// you get a silent no-op refresh rather than an error.
constexpr int PIN_DISP_CS   = 5;
constexpr int PIN_DISP_DC   = 21;
constexpr int PIN_DISP_RST  = 20;
constexpr int PIN_DISP_MOSI = 7;
constexpr int PIN_DISP_SCK  = 6;
constexpr int PIN_DISP_BUSY = 3;

// --- Winsen ZE15-CO (5 V, 3V3 logic) ---
// The C3 has only UART0 and UART1, so this must be 1 — a HardwareSerial(2)
// builds fine and then silently never receives a byte. UART1 has no fixed
// pads; it is routed to these pins through the GPIO matrix.
//
// GPIO 1 (input, fed by the ZE15's TX) is an ordinary pin. GPIO 2 (output,
// feeding the ZE15's RX) is a strapping pin that must be HIGH or floating at
// reset — and it is safe *in this direction* only: the ESP32 leaves it as a
// floating input until begin(), and the ZE15's RX input either floats or pulls
// up, never down. Do not swap these two pins around: putting the ZE15's TX
// driver on GPIO 2 would let the sensor hold it LOW at reset and stop the board
// booting. (Same trap as GPIO 12 on the WROOM, one block up.)
//
// VCC must come from the 5V/VBUS pad — the ZE15 will not run off 3V3, and that
// pad is only live on USB power, not on battery.
#define ZE15_ENABLED 1
constexpr int PIN_ZE15_RX = 1;   // ESP input  ← ZE15 TX
constexpr int PIN_ZE15_TX = 2;   // ESP output → ZE15 RX
constexpr int ZE15_UART_NUM = 1;

// This uses the C3's last free pins. Only GPIO 0 (battery divider) and GPIO 9
// (BOOT button) remain, and neither is a good general-purpose choice.

#else
#error "No board selected. Define BOARD_UPESY_WROOM or BOARD_LASKAKIT_C3 in platformio.ini build_flags."
#endif

// --- Board-independent settings ---

// LaskaKit BME688 module: SDO pulled high → address 0x77.
constexpr uint8_t BME688_ADDR = 0x77;

// Panel rotation: 0/1/2/3 = 0°/90°/180°/270°.
#ifdef USE_EPAPER_DISPLAY
constexpr uint8_t DISP_ROTATION = 0;
#else
constexpr uint8_t DISP_ROTATION = 1;
#endif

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
