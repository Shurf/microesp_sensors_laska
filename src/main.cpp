#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>

#include <SensirionI2cScd4x.h>
#include <bsec2.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_GC9A01A.h>

#include "wifi_credentials.h"

// Pin layout optimised for physical wire routing on a standard 30-pin
// ESP32-WROOM DevKit: each device gets a compact cluster of adjacent pins.
//
// LEFT column (top→bottom): 3V3, GND, 15, 2, 4, 16, 17, 5, 18, 19, GND,
//   21, RXD, TXD, 22, 23. Used for μSUP (top) + display (middle).
// RIGHT column (top→bottom): VIN, GND, 13, 12, 14, 27, 26, 25, ... Used
//   for ZE15 (top-right, needs 5 V from VIN).

// μSUP-4x-to-DIP adapter for SCD41 + BME688 — top-left cluster (uses the
// 3V3 pin at the very top of the DevKit). Wire the adapter's pins:
//   3V3   → adapter VCC (WROOM pin row 1)
//   GND   → adapter GND (row 2)
//   GPIO 15 → adapter SCL (row 3)
//   [GPIO 2 skipped — strapping pin; leaving it unused avoids the risk of
//    I2C bus pull-ups interfering with boot mode selection]
//   GPIO 4 → adapter SDA (row 5)
static constexpr int PIN_SDA = 4;
static constexpr int PIN_SCL = 15;

// GC9A01 240×240 round display — middle-left cluster (VCC/BLK jumper up
// to the top-left 3V3 rail; GND at row 11 is between the signal pins).
// SCK/MOSI are routed via the GPIO matrix (not VSPI's native 18/23) so
// they land on physically-convenient rows on the DevKit header. The
// explicit SPI.begin(SCK, -1, MOSI, -1) in initDisplay() pre-claims only
// these two pins, leaving GPIO 18/19 free for use as DC/RST GPIOs.
static constexpr int PIN_DISP_CS   = 5;    // row 8  (VSPI SS native, harmless as CS)
static constexpr int PIN_DISP_DC   = 18;   // row 9
static constexpr int PIN_DISP_RST  = 19;   // row 10
                                           // row 11: GND for display
static constexpr int PIN_DISP_MOSI = 21;   // row 12 (display "SDA")
                                           // row 13-14: USB console
static constexpr int PIN_DISP_SCK  = 22;   // row 15 (display "SCL")

// Panel rotation: 0/1/2/3 = 0°/90°/180°/270°. Adjust to match how the
// display is mounted on the board.
static constexpr uint8_t DISP_ROTATION = 1;
static constexpr uint32_t DISP_CAROUSEL_INTERVAL_MS = 5000;

// LaskaKit BME688 module: SDO pulled high → address 0x77.
static constexpr uint8_t BME688_ADDR = BME68X_I2C_ADDR_HIGH;

// Winsen ZE15-CO — top-right cluster (uses the DevKit's VIN pin for the
// 5 V heater, no jumpers needed). Sensor TX → board GPIO 13 (RX), sensor
// RX ← board GPIO 12 (TX). WARNING: GPIO 12 is the flash-voltage strapping
// pin (MTDI). If the ZE15's RX input has a pull-up (some batches do), it
// will hold GPIO 12 high at boot and the ESP32 will configure flash SPI at
// 1.8 V, boot-looping with `boot_comm: mismatch chip ID`. If that happens,
// move this to GPIO 14 (an adjacent row on the DevKit header) or add a
// 10 kΩ pull-down from GPIO 12 to GND.
static constexpr int PIN_ZE15_RX = 13;
static constexpr int PIN_ZE15_TX = 12;

// SCD41 temperature-offset compensation (°C). The sensor subtracts this from
// its raw reading. Default factory value is 4.0; we bump to 5.0 to account
// for a small extra self-heat on this board. Tune after observing the
// reported T against a trusted external thermometer:
//   new_offset = current_offset + (SCD41_T_reported − reference_T)
static constexpr float SCD41_TEMP_OFFSET_C = 5.0f;

// How often to print sensor readings. Measurement rates are left at their
// native cadence (SCD41 5 s, BSEC LP 3 s) — only the print is throttled.
static constexpr unsigned long PRINT_INTERVAL_MS = 15000;

SensirionI2cScd4x scd4x;
Bsec2 envSensor;
bool bsecOk = false;
bool scd41Ok = false;

static Adafruit_GC9A01A* display = nullptr;
static bool              displayOk = false;
static uint8_t           carouselIdx = 0;
static uint32_t          lastCarouselMs = 0;

// ZE15-CO is on UART2 (native pins 16/17 on WROOM). Default active-upload
// pushes 9-byte frames ~1 Hz.
static HardwareSerial zeSerial(2);
// Negative = "no reading yet", otherwise CO concentration in ppm (0–500 range).
static int16_t lastCoPpm = -1;
// Diagnostics — incremented from pollZe15, printed once per 15 s tick.
static uint32_t ze15BytesRx = 0;
static uint32_t ze15FramesOk = 0;
static uint32_t ze15FramesBad = 0;
static uint8_t  ze15LastFrame[9] = {0};
static bool     ze15HaveLastFrame = false;
static uint32_t ze15LastFrameMs = 0;

// Latest cached readings. NaN / 0 means "no data yet".
static float lastPressureHpa = NAN;
static uint16_t lastCo2Ppm = 0;
static float lastScdTempC = NAN;
static float lastScdHumRH = NAN;
static float lastIaq = NAN;
static uint8_t lastIaqAccuracy = 0;
static float lastBvoc = NAN;
static uint8_t lastStab = 255;
static uint8_t lastRunIn = 255;
// BME688/BSEC heat-compensated T/RH — used as fallback when SCD41 readings
// are not yet available (or fail). Bias is slightly different from SCD41's
// post-offset values, so a visible step is expected when SCD41 comes online.
static float lastBmeTempC = NAN;
static float lastBmeHumRH = NAN;

// BSEC2 config blob: classic IAQ algorithm, 3.3V supply, 3 s sample rate,
// 4-day learning. Ships with the bsec2 library under src/config/.
static const uint8_t bsec_config[] = {
    #include "config/bme680/bme680_iaq_33v_3s_4d/bsec_iaq.txt"
};

// NVS-backed BSEC2 state persistence
static Preferences bsecPrefs;
static constexpr const char* BSEC_NVS_NAMESPACE = "bsec";
static constexpr const char* BSEC_NVS_KEY       = "state";
// Once at accuracy 3, re-save the state at most this often.
static constexpr unsigned long BSEC_SAVE_INTERVAL_MS = 60UL * 60UL * 1000UL;  // 1 h
static uint8_t  lastSavedAccuracy = 0;
static uint32_t lastSaveMs        = 0;

static void connectWiFi() {
    Serial.println();
    Serial.printf("Connecting to WiFi SSID: %s\n", WIFI_SSID);

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    unsigned long start = millis();
    const unsigned long timeoutMs = 20000;

    while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
        delay(500);
        Serial.print('.');
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("WiFi connected");
        Serial.print("IP address:  "); Serial.println(WiFi.localIP());
        Serial.print("MAC:         "); Serial.println(WiFi.macAddress());
        Serial.print("RSSI:        "); Serial.print(WiFi.RSSI()); Serial.println(" dBm");
    } else {
        Serial.printf("WiFi connect failed, status=%d\n", WiFi.status());
    }
}

static void printErr(const char* where, int16_t err) {
    char msg[256];
    errorToString(static_cast<uint16_t>(err), msg, sizeof(msg));
    Serial.printf("SCD41 %s error: %s\n", where, msg);
}

static void scanI2C() {
    Serial.printf("Scanning I2C on SDA=%d SCL=%d...\n", PIN_SDA, PIN_SCL);
    int found = 0;
    for (uint8_t addr = 1; addr < 127; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf("  device at 0x%02X\n", addr);
            ++found;
        }
    }
    Serial.printf("I2C scan done, %d device(s) found.\n", found);
}

static void loadBsecState() {
    if (!bsecPrefs.begin(BSEC_NVS_NAMESPACE, false)) {
        Serial.println("BSEC2 NVS open failed; cannot restore state.");
        return;
    }
    if (!bsecPrefs.isKey(BSEC_NVS_KEY)) {
        Serial.println("BSEC2 NVS state not present; will learn from scratch.");
    } else {
        size_t len = bsecPrefs.getBytesLength(BSEC_NVS_KEY);
        if (len == BSEC_MAX_STATE_BLOB_SIZE) {
            uint8_t buf[BSEC_MAX_STATE_BLOB_SIZE];
            bsecPrefs.getBytes(BSEC_NVS_KEY, buf, BSEC_MAX_STATE_BLOB_SIZE);
            if (envSensor.setState(buf)) {
                Serial.println("BSEC2 state restored from NVS.");
            } else {
                Serial.printf("BSEC2 setState failed: status=%d\n", envSensor.status);
            }
        } else {
            Serial.printf("BSEC2 NVS state has unexpected size %u (expected %u); ignoring.\n",
                          (unsigned)len, (unsigned)BSEC_MAX_STATE_BLOB_SIZE);
        }
    }
    bsecPrefs.end();
}

static void saveBsecState(const char* reason) {
    uint8_t buf[BSEC_MAX_STATE_BLOB_SIZE];
    if (!envSensor.getState(buf)) {
        Serial.printf("BSEC2 getState failed: status=%d\n", envSensor.status);
        return;
    }
    if (!bsecPrefs.begin(BSEC_NVS_NAMESPACE, false)) {
        Serial.println("BSEC2 NVS open failed; cannot save state.");
        return;
    }
    size_t written = bsecPrefs.putBytes(BSEC_NVS_KEY, buf, BSEC_MAX_STATE_BLOB_SIZE);
    bsecPrefs.end();
    if (written == BSEC_MAX_STATE_BLOB_SIZE) {
        Serial.printf("BSEC2 state saved to NVS (%s, %u bytes)\n",
                      reason, (unsigned)written);
        lastSaveMs = millis();
    } else {
        Serial.printf("BSEC2 NVS putBytes short write: %u of %u\n",
                      (unsigned)written, (unsigned)BSEC_MAX_STATE_BLOB_SIZE);
    }
}

// Thresholds for the carbon-monoxide reading (ppm). Calibrated against the
// usual indoor-air-quality landmarks: WHO 8 h guideline (~9 ppm), OSHA 8 h
// TWA (50 ppm), and the onset of symptoms (~100 ppm).
static const char* coCategory(int ppm) {
    if (ppm < 9)    return "excellent";
    if (ppm < 25)   return "good";
    if (ppm < 50)   return "moderate";
    if (ppm < 100)  return "elevated";
    if (ppm < 200)  return "high";
    return "dangerous";
}

static const char* co2Category(uint16_t ppm) {
    if (ppm < 600)  return "excellent";
    if (ppm < 800)  return "good";
    if (ppm < 1000) return "acceptable";
    if (ppm < 1400) return "stuffy";
    if (ppm < 2000) return "poor";
    if (ppm < 5000) return "bad";
    return "dangerous";
}

static const char* iaqCategory(float iaq) {
    if (iaq <=  50) return "excellent";
    if (iaq <= 100) return "good";
    if (iaq <= 150) return "lightly polluted";
    if (iaq <= 200) return "moderately polluted";
    if (iaq <= 300) return "heavily polluted";
    return "severely polluted";
}

static const char* bvocCategory(float ppm) {
    if (ppm < 0.5f)  return "excellent";
    if (ppm < 1.0f)  return "good";
    if (ppm < 3.0f)  return "lightly polluted";
    if (ppm < 10.0f) return "moderately polluted";
    if (ppm < 25.0f) return "heavily polluted";
    return "severely polluted";
}

static const char* iaqAccuracyLabel(uint8_t a) {
    switch (a) {
        case 0: return "stabilizing";  // sensor still warming up
        case 1: return "uncertain";    // baseline not yet established
        case 2: return "calibrating";  // baseline tracking, values usable
        case 3: return "calibrated";   // fully trained, values trustworthy
        default: return "?";
    }
}

static void onBsecData(const bme68xData /*data*/,
                       const bsecOutputs outputs,
                       const Bsec2 /*bsec*/) {
    float iaq = -1.0f, bvoc = -1.0f, pRaw = -1.0f;
    float tBme = NAN, rhBme = NAN;
    uint8_t iaqAcc = 0;
    uint8_t stab = 255, runIn = 255;

    for (uint8_t i = 0; i < outputs.nOutputs; ++i) {
        const bsecData o = outputs.output[i];
        switch (o.sensor_id) {
            case BSEC_OUTPUT_IAQ:                                  iaq = o.signal; iaqAcc = o.accuracy; break;
            case BSEC_OUTPUT_BREATH_VOC_EQUIVALENT:                bvoc = o.signal; break;
            case BSEC_OUTPUT_RAW_PRESSURE:                         pRaw = o.signal; break;
            case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE:  tBme = o.signal; break;
            case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY:     rhBme = o.signal; break;
            case BSEC_OUTPUT_STABILIZATION_STATUS:                 stab = (uint8_t)o.signal; break;
            case BSEC_OUTPUT_RUN_IN_STATUS:                        runIn = (uint8_t)o.signal; break;
        }
    }

    // BSEC2 reports raw pressure already in hPa, despite the header comment
    // labelling it Pa — confirmed empirically and matches Bosch's own examples.
    lastPressureHpa  = pRaw;
    lastIaq          = iaq;
    lastIaqAccuracy  = iaqAcc;
    lastBvoc         = bvoc;
    lastStab         = stab;
    lastRunIn        = runIn;
    lastBmeTempC     = tBme;
    lastBmeHumRH     = rhBme;

    // Persist BSEC's learned state so calibration survives reboots.
    if (iaqAcc > lastSavedAccuracy) {
        saveBsecState("accuracy upgrade");
        lastSavedAccuracy = iaqAcc;
    } else if (iaqAcc >= 3 &&
               (uint32_t)(millis() - lastSaveMs) >= BSEC_SAVE_INTERVAL_MS) {
        saveBsecState("periodic");
    }
}

static void initBsec() {
    if (!envSensor.begin(BME688_ADDR, Wire)) {
        Serial.printf("BSEC2 begin failed: status=%d\n", envSensor.status);
        return;
    }

    // Load the IAQ@3.3V/3s/4d config blob (must precede setState/subscription).
    if (!envSensor.setConfig(bsec_config)) {
        Serial.printf("BSEC2 setConfig failed: status=%d\n", envSensor.status);
        return;
    }

    // Restore previously learned calibration if we have it.
    loadBsecState();

    bsecSensor sensorList[] = {
        BSEC_OUTPUT_IAQ,
        BSEC_OUTPUT_BREATH_VOC_EQUIVALENT,
        BSEC_OUTPUT_RAW_PRESSURE,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY,
        BSEC_OUTPUT_STABILIZATION_STATUS,
        BSEC_OUTPUT_RUN_IN_STATUS,
    };

    if (!envSensor.updateSubscription(sensorList,
                                      sizeof(sensorList) / sizeof(sensorList[0]),
                                      BSEC_SAMPLE_RATE_LP)) {
        Serial.printf("BSEC2 updateSubscription failed: status=%d\n", envSensor.status);
        return;
    }

    envSensor.attachCallback(onBsecData);
    bsecOk = true;
    Serial.println("BSEC2 initialised (LP mode, 3 s sample rate).");
    Serial.println("IAQ accuracy will progress 0→1→2→3 over the first ~5 minutes of run-in.");
}

// ZE15-CO active-upload frame layout (9 bytes at 9600 8N1, ~1 Hz):
//   [0] 0xFF (start)
//   [1] 0x04 (gas type marker, CO)
//   [2] gas unit              (informational; 0x03 = ppm)
//   [3] decimal-point position (0 = integer ppm; 1 = value × 0.1)
//   [4] concentration high byte
//   [5] concentration low byte
//   [6] full-scale high byte   (e.g. 0x01 0xF4 = 500 ppm)
//   [7] full-scale low byte
//   [8] checksum  =  (~Σ bytes[1..7]) + 1
static uint8_t ze15Checksum(const uint8_t* b) {
    uint8_t s = 0;
    for (int i = 1; i < 8; ++i) s += b[i];
    return (uint8_t)((~s) + 1);
}

static void pollZe15() {
    static uint8_t buf[9];
    static int idx = 0;
    while (zeSerial.available()) {
        uint8_t c = zeSerial.read();
        ++ze15BytesRx;
        if (idx == 0 && c != 0xFF) {
            continue;  // wait for start byte
        }
        buf[idx++] = c;
        if (idx == 9) {
            idx = 0;
            memcpy(ze15LastFrame, buf, 9);
            ze15HaveLastFrame = true;
            ze15LastFrameMs = millis();
            if (ze15Checksum(buf) != buf[8]) {
                ++ze15FramesBad;
                continue;
            }
            int ppm = -1;
            if (buf[1] == 0x86) {
                // Q&A response to "read concentration": ppm at bytes 2..3.
                ppm = ((int)buf[2] << 8) | buf[3];
            } else if (buf[1] == 0x04) {
                // Active-upload frame: ppm at bytes 4..5, byte 3 = decimals.
                int raw = ((int)buf[4] << 8) | buf[5];
                ppm = (buf[3] == 0x01) ? (raw / 10) : raw;
            } else {
                ++ze15FramesBad;
                continue;
            }
            ++ze15FramesOk;
            lastCoPpm = (int16_t)ppm;
        }
    }
}

// Send the documented "read gas concentration" Q&A query. Sensor replies
// with a single 9-byte frame starting FF 86. Safe to send periodically;
// works in both active and Q&A modes.
static void queryZe15() {
    static const uint8_t QUERY[9] = {
        0xFF, 0x01, 0x86, 0x00, 0x00, 0x00, 0x00, 0x00, 0x79
    };
    zeSerial.write(QUERY, sizeof(QUERY));
}

static void initZe15() {
    zeSerial.begin(9600, SERIAL_8N1, PIN_ZE15_RX, PIN_ZE15_TX);
    Serial.println("ZE15-CO UART started in Q&A polling mode. "
                   "Awaiting first response (warm-up ~3 min for stable readings).");
}

// -------- Display / carousel --------

// Forward decls (definitions come later in the file).
static float tempCWithFallback(bool& usingBme);
static float humRHWithFallback(bool& usingBme);

// 16-bit RGB565 colour for a category tier (0=best, higher=worse). Neutral
// grey when the metric has no category (e.g. raw temperature, pressure).
static uint16_t colorForTier(int tier) {
    switch (tier) {
        case 0:  return 0x07E0;  // excellent — bright green
        case 1:  return 0x8FE0;  // good — lime
        case 2:  return 0xFFE0;  // acceptable / lightly polluted — yellow
        case 3:  return 0xFD20;  // stuffy / moderately polluted — orange
        case 4:  return 0xFA00;  // poor / heavily polluted — red-orange
        case 5:  return 0xF800;  // bad / dangerous — red
        default: return 0x8410;  // no category — grey
    }
}

// Tier ordering for the on-device category labels. Matches the firmware's
// coCategory / co2Category / iaqCategory / bvocCategory strings.
static int tierForCo2(uint16_t ppm) {
    if (ppm < 600)  return 0;
    if (ppm < 800)  return 1;
    if (ppm < 1000) return 2;
    if (ppm < 1400) return 3;
    if (ppm < 2000) return 4;
    return 5;
}
static int tierForCo(int ppm) {
    if (ppm < 9)   return 0;
    if (ppm < 25)  return 1;
    if (ppm < 50)  return 2;
    if (ppm < 100) return 3;
    if (ppm < 200) return 4;
    return 5;
}
static int tierForIaq(float iaq) {
    if (iaq <= 50)  return 0;
    if (iaq <= 100) return 1;
    if (iaq <= 150) return 2;
    if (iaq <= 200) return 3;
    if (iaq <= 300) return 4;
    return 5;
}
static int tierForBvoc(float ppm) {
    if (ppm < 0.5f)  return 0;
    if (ppm < 1.0f)  return 1;
    if (ppm < 3.0f)  return 2;
    if (ppm < 10.0f) return 3;
    if (ppm < 25.0f) return 4;
    return 5;
}
static int tierForRh(float rh) {
    // Comfort band 40-60 % is best; drier or more humid gets worse tiers.
    if (rh >= 40 && rh <= 60) return 0;
    if (rh >= 30 && rh <= 70) return 1;
    if (rh >= 25 && rh <= 75) return 2;
    return 3;
}

// Draw one horizontally-centred line at the given y. `tier` -1 = white
// (no category, use white). Any other tier gets its category colour.
static void drawRow(const char* text, int y, int tier) {
    uint16_t color = (tier < 0) ? 0xFFFF : colorForTier(tier);
    display->setTextColor(color);
    int16_t x1, y1; uint16_t w, h;
    display->getTextBounds(text, 0, 0, &x1, &y1, &w, &h);
    display->setCursor((240 - w) / 2, y);
    display->print(text);
}

// One-shot render of every metric in a vertical stack, each row colour-coded
// by its quality tier. Called on the same 5-second timer that used to drive
// the carousel.
static void drawAllValues() {
    if (!displayOk) return;
    display->fillScreen(0x0000);
    display->setTextSize(2);

    char buf[24];

    // Row 1: Temperature (SCD41 with BME688 fallback). No category.
    bool fromBme = false;
    float t = tempCWithFallback(fromBme);
    if (isnan(t)) snprintf(buf, sizeof(buf), "T --- \xF7""C");
    else          snprintf(buf, sizeof(buf), "%.1f \xF7""C", t);
    drawRow(buf, 25, -1);

    // Row 2: Humidity — categorised by RH comfort band.
    float rh = humRHWithFallback(fromBme);
    if (isnan(rh)) { snprintf(buf, sizeof(buf), "RH --- %%"); drawRow(buf, 55, -1); }
    else           { snprintf(buf, sizeof(buf), "%.1f %%", rh); drawRow(buf, 55, tierForRh(rh)); }

    // Row 3: Pressure in mmHg. No category.
    if (isnan(lastPressureHpa)) snprintf(buf, sizeof(buf), "P --- mm");
    else                        snprintf(buf, sizeof(buf), "%.1f mm", lastPressureHpa * 0.7500617f);
    drawRow(buf, 85, -1);

    // Row 4: CO2 from SCD41.
    if (lastCo2Ppm == 0) { snprintf(buf, sizeof(buf), "co2=---"); drawRow(buf, 115, -1); }
    else                 { snprintf(buf, sizeof(buf), "co2=%u", (unsigned)lastCo2Ppm);
                           drawRow(buf, 115, tierForCo2(lastCo2Ppm)); }

    // Row 5: CO from ZE15.
    if (lastCoPpm < 0) { snprintf(buf, sizeof(buf), "CO=---"); drawRow(buf, 145, -1); }
    else               { snprintf(buf, sizeof(buf), "CO=%d", (int)lastCoPpm);
                         drawRow(buf, 145, tierForCo(lastCoPpm)); }

    // Row 6: IAQ from BSEC2.
    if (isnan(lastIaq)) { snprintf(buf, sizeof(buf), "IAQ=---"); drawRow(buf, 175, -1); }
    else                { snprintf(buf, sizeof(buf), "IAQ=%.1f", lastIaq);
                          drawRow(buf, 175, tierForIaq(lastIaq)); }

    // Row 7: bVOC from BSEC2.
    if (isnan(lastBvoc)) { snprintf(buf, sizeof(buf), "VOC=---"); drawRow(buf, 205, -1); }
    else                 { snprintf(buf, sizeof(buf), "VOC=%.2f", lastBvoc);
                           drawRow(buf, 205, tierForBvoc(lastBvoc)); }
}

static void initDisplay() {
    // SCK/MOSI/CS are on native VSPI pins (18/23/5). We still need this
    // explicit SPI.begin() with MISO=-1 to prevent the SPI peripheral from
    // claiming GPIO 19 (native MISO) — we use GPIO 19 for DC instead, and
    // arduino-esp32's peripheral manager will otherwise reject digitalWrite
    // on it with "IO 19 is not set as GPIO".
    SPI.begin(PIN_DISP_SCK, /*miso*/ -1, PIN_DISP_MOSI, /*ss*/ -1);

    display = new Adafruit_GC9A01A(PIN_DISP_CS, PIN_DISP_DC, PIN_DISP_RST);
    display->begin(10000000);
    display->setRotation(DISP_ROTATION);

    display->fillScreen(0x0000);
    display->setTextColor(0xFFFF);
    display->setTextSize(2);
    display->setCursor(60, 110);
    display->print("Booting...");
    displayOk = true;
    Serial.println("GC9A01 display initialised.");
}

// -------- End display --------

static void initScd41() {
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(100000);
    delay(30);  // SCD41 power-up time
    scanI2C();

    // Probe: is anything at the SCD41 address? If not, skip all the
    // configuration commands so we don't spam I2C errors every 1 s from
    // the polling loop. Rest of the system (BME688, ZE15, display, WiFi)
    // still comes up normally.
    Wire.beginTransmission(SCD41_I2C_ADDR_62);
    if (Wire.endTransmission() != 0) {
        Serial.println("SCD41 not detected on μSUP bus; skipping init.");
        return;
    }

    scd4x.begin(Wire, SCD41_I2C_ADDR_62);

    // Make sure we start from a known state.
    int16_t err = scd4x.stopPeriodicMeasurement();
    if (err) printErr("stopPeriodicMeasurement", err);
    delay(500);

    // Apply the temperature-offset compensation. This sits in volatile RAM
    // (no EEPROM wear). To persist across power-cycles, call persistSettings()
    // — we don't, since we re-apply it on every boot.
    err = scd4x.setTemperatureOffset(SCD41_TEMP_OFFSET_C);
    if (err) {
        printErr("setTemperatureOffset", err);
    } else {
        Serial.printf("SCD41 temperature offset set to %.2f °C\n", SCD41_TEMP_OFFSET_C);
    }

    uint64_t serial = 0;
    err = scd4x.getSerialNumber(serial);
    if (err) {
        printErr("getSerialNumber", err);
    } else {
        Serial.printf("SCD41 serial: 0x%012llX\n", serial);
    }

    err = scd4x.startPeriodicMeasurement();
    if (err) {
        printErr("startPeriodicMeasurement", err);
    } else {
        Serial.println("SCD41 periodic measurement started (new sample every 5 s).");
        scd41Ok = true;
    }
}

static void printUnified();

// Return the SCD41 reading if available, otherwise fall back to the
// (heat-compensated) BME688 reading. `usingBme` is set to true when the
// fallback was taken so the caller can flag the source if it wants to.
static float tempCWithFallback(bool& usingBme) {
    if (!isnan(lastScdTempC)) { usingBme = false; return lastScdTempC; }
    usingBme = true; return lastBmeTempC;
}
static float humRHWithFallback(bool& usingBme) {
    if (!isnan(lastScdHumRH)) { usingBme = false; return lastScdHumRH; }
    usingBme = true; return lastBmeHumRH;
}

// Format a float into `buf` as JSON: a finite number, or the literal `null`.
static void jsonFloat(char* buf, size_t n, float v, int decimals) {
    if (isnan(v) || isinf(v)) {
        snprintf(buf, n, "null");
    } else {
        snprintf(buf, n, "%.*f", decimals, v);
    }
}

// Ship the latest cached readings to the Django ingest endpoint. Silently
// skips when WiFi is down; the next 15 s tick will retry. A missed POST is
// one missing 15 s sample, which the dashboard's bucketed query handles
// natively (the bucket either has fewer samples to average, or becomes null).
static void postReadings() {
    if (WiFi.status() != WL_CONNECTED) return;

    char co2Buf[16], coBuf[16], tempBuf[16], rhBuf[16], pBuf[16], iaqBuf[16], bvocBuf[16];
    if (lastCo2Ppm == 0) snprintf(co2Buf, sizeof(co2Buf), "null");
    else                 snprintf(co2Buf, sizeof(co2Buf), "%u", (unsigned)lastCo2Ppm);
    if (lastCoPpm < 0)   snprintf(coBuf,  sizeof(coBuf),  "null");
    else                 snprintf(coBuf,  sizeof(coBuf),  "%d", (int)lastCoPpm);
    bool tFromBme = false, rhFromBme = false;
    jsonFloat(tempBuf, sizeof(tempBuf), tempCWithFallback(tFromBme), 2);
    jsonFloat(rhBuf,   sizeof(rhBuf),   humRHWithFallback(rhFromBme), 2);
    jsonFloat(pBuf,    sizeof(pBuf),    lastPressureHpa, 2);
    jsonFloat(iaqBuf,  sizeof(iaqBuf),  lastIaq,         2);
    jsonFloat(bvocBuf, sizeof(bvocBuf), lastBvoc,        3);

    char body[416];
    int n = snprintf(body, sizeof(body),
        "{\"mac\":\"%s\","
        "\"co2_ppm\":%s,"
        "\"co_ppm\":%s,"
        "\"temp_c\":%s,"
        "\"humidity_pct\":%s,"
        "\"pressure_hpa\":%s,"
        "\"iaq\":%s,"
        "\"iaq_accuracy\":%u,"
        "\"bvoc_ppm\":%s}",
        WiFi.macAddress().c_str(),
        co2Buf, coBuf, tempBuf, rhBuf, pBuf, iaqBuf,
        (unsigned)lastIaqAccuracy, bvocBuf);
    if (n <= 0 || n >= (int)sizeof(body)) {
        Serial.println("ingest: body truncated, skipping");
        return;
    }

    HTTPClient http;
    http.setConnectTimeout(2000);
    http.setTimeout(3000);
    if (!http.begin(INGEST_URL)) {
        Serial.println("ingest: http.begin failed");
        return;
    }
    http.addHeader("Content-Type", "application/json");
    int code = http.POST((uint8_t*)body, (size_t)n);
    if (code <= 0) {
        Serial.printf("ingest: POST failed: %s\n", http.errorToString(code).c_str());
    } else if (code >= 400) {
        Serial.printf("ingest: POST status %d\n", code);
    }
    http.end();
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    initDisplay();
    connectWiFi();
    initScd41();
    initBsec();
    initZe15();
}

void loop() {
    // BSEC needs to be ticked frequently; it internally schedules the next
    // BME688 read based on the subscription rate and calls bsecCallback when
    // a new sample is ready.
    if (bsecOk) {
        envSensor.run();
    }

    // ZE15-CO active-upload: drain any available bytes on each loop tick so
    // the UART RX buffer never overflows between 1 Hz frames.
    pollZe15();

    // GC9A01 carousel — advance one metric every DISP_CAROUSEL_INTERVAL_MS.
    if (displayOk) {
        uint32_t now32 = millis();
        if ((uint32_t)(now32 - lastCarouselMs) >= DISP_CAROUSEL_INTERVAL_MS) {
            lastCarouselMs = now32;
            drawAllValues();
        }
    }

    static unsigned long lastPrintMs = 0;
    unsigned long now = millis();
    if (now - lastPrintMs >= PRINT_INTERVAL_MS) {
        lastPrintMs = now;
        printUnified();
        postReadings();
    }

    static unsigned long lastPoll = 0;
    if (now - lastPoll < 1000) {
        return;
    }
    lastPoll = now;

    // Ask the ZE15-CO for a concentration sample on each 1 s tick. The
    // response (FF 86 …) is drained from the UART by pollZe15() above.
    queryZe15();

    if (!scd41Ok) return;  // no SCD41 → skip polling to keep the log clean

    bool ready = false;
    int16_t err = scd4x.getDataReadyStatus(ready);
    if (err) {
        printErr("getDataReadyStatus", err);
        return;
    }
    if (!ready) {
        return;
    }

    uint16_t co2 = 0;
    float tempC = 0.0f;
    float humRH = 0.0f;
    err = scd4x.readMeasurement(co2, tempC, humRH);
    if (err) {
        printErr("readMeasurement", err);
        return;
    }
    if (co2 == 0) {
        return;  // Sensor still warming up; ignore.
    }

    lastCo2Ppm   = co2;
    lastScdTempC = tempC;
    lastScdHumRH = humRH;

    if (WiFi.status() != WL_CONNECTED) {
        WiFi.reconnect();
    }
}

static void printValueFloat(const char* label, float value, const char* unit,
                            const char* fmt = "%7.2f") {
    Serial.printf("  %-6s ", label);
    if (isnan(value)) {
        Serial.print("    ---");
    } else {
        Serial.printf(fmt, value);
    }
    Serial.printf(" %s\n", unit);
}

static void printUnified() {
    Serial.println("────────────────────────────────────────");

    // SCD41
    if (lastCo2Ppm == 0) {
        Serial.println("  CO2        --- ppm");
    } else {
        Serial.printf("  CO2     %5u ppm     (%s)\n",
                      lastCo2Ppm, co2Category(lastCo2Ppm));
    }

    // ZE15-CO carbon monoxide
    if (lastCoPpm < 0) {
        Serial.println("  CO         --- ppm");
    } else {
        Serial.printf("  CO      %5d ppm     (%s)\n",
                      (int)lastCoPpm, coCategory(lastCoPpm));
    }
    // ZE15 diagnostics: always print so we can see whether frames keep
    // arriving, or whether the displayed CO value is stale.
    Serial.printf("  ZE15  bytes=%u  framesOK=%u  framesBad=%u\n",
                  (unsigned)ze15BytesRx, (unsigned)ze15FramesOk,
                  (unsigned)ze15FramesBad);
    if (ze15HaveLastFrame) {
        uint32_t ageMs = millis() - ze15LastFrameMs;
        Serial.printf("  ZE15  last frame (age %u.%03u s):",
                      (unsigned)(ageMs / 1000), (unsigned)(ageMs % 1000));
        for (int i = 0; i < 9; ++i) {
            Serial.printf(" %02X", ze15LastFrame[i]);
        }
        Serial.println();
    }
    bool tFromBme = false, rhFromBme = false;
    float t  = tempCWithFallback(tFromBme);
    float rh = humRHWithFallback(rhFromBme);
    if (isnan(t)) Serial.println("  T          --- °C");
    else          Serial.printf("  T      %7.2f °C%s\n",
                                t, tFromBme ? "  (BME688)" : "");
    if (isnan(rh)) Serial.println("  RH         --- %");
    else           Serial.printf("  RH     %7.2f %%%s\n",
                                 rh, rhFromBme ? "  (BME688)" : "");

    // Pressure (from BME688)
    if (isnan(lastPressureHpa)) {
        Serial.println("  P          --- hPa (   --- mmHg)");
    } else {
        Serial.printf("  P      %7.2f hPa (%6.2f mmHg)\n",
                      lastPressureHpa, lastPressureHpa * 0.7500617f);
    }

    // BSEC2-derived air-quality values. The category labels are only really
    // meaningful once iaqAccuracy >= 2; before that the underlying value is a
    // BSEC seed, not a measurement.
    if (isnan(lastIaq)) {
        Serial.println("  IAQ        --- ");
    } else {
        Serial.printf("  IAQ    %7.1f       (%s, %s)\n",
                      lastIaq, iaqCategory(lastIaq),
                      iaqAccuracyLabel(lastIaqAccuracy));
    }
    Serial.println("           ↳ Indoor Air Quality (0–500, lower = cleaner)");
    if (isnan(lastBvoc)) {
        Serial.println("  bVOC       --- ppm");
    } else {
        Serial.printf("  bVOC    %5.2f ppm     (%s)\n",
                      lastBvoc, bvocCategory(lastBvoc));
    }
    Serial.println("           ↳ breath-VOC equivalent (exhaled-like organic gases)");

    if (lastStab != 1 || lastRunIn != 1) {
        Serial.printf("  BSEC   stab=%u  run-in=%u\n", lastStab, lastRunIn);
    }
}
