#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <WiFi.h>
#include <HTTPClient.h>

#include <SensirionI2cScd4x.h>
#include <bsec2.h>

#include "wifi_credentials.h"

// LaskaKit microESP μSUP I2C pins (per LaskaKit docs)
static constexpr int PIN_SDA = 8;
static constexpr int PIN_SCL = 10;

// LaskaKit BME688 module: SDO pulled high → address 0x77.
static constexpr uint8_t BME688_ADDR = BME68X_I2C_ADDR_HIGH;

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
    uint8_t iaqAcc = 0;
    uint8_t stab = 255, runIn = 255;

    for (uint8_t i = 0; i < outputs.nOutputs; ++i) {
        const bsecData o = outputs.output[i];
        switch (o.sensor_id) {
            case BSEC_OUTPUT_IAQ:                    iaq = o.signal; iaqAcc = o.accuracy; break;
            case BSEC_OUTPUT_BREATH_VOC_EQUIVALENT:  bvoc = o.signal; break;
            case BSEC_OUTPUT_RAW_PRESSURE:           pRaw = o.signal; break;
            case BSEC_OUTPUT_STABILIZATION_STATUS:   stab = (uint8_t)o.signal; break;
            case BSEC_OUTPUT_RUN_IN_STATUS:          runIn = (uint8_t)o.signal; break;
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

static void initScd41() {
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(100000);
    delay(30);  // SCD41 power-up time
    scanI2C();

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
    }
}

static void printUnified();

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

    char co2Buf[16], tempBuf[16], rhBuf[16], pBuf[16], iaqBuf[16], bvocBuf[16];
    if (lastCo2Ppm == 0) snprintf(co2Buf, sizeof(co2Buf), "null");
    else                 snprintf(co2Buf, sizeof(co2Buf), "%u", (unsigned)lastCo2Ppm);
    jsonFloat(tempBuf, sizeof(tempBuf), lastScdTempC,    2);
    jsonFloat(rhBuf,   sizeof(rhBuf),   lastScdHumRH,    2);
    jsonFloat(pBuf,    sizeof(pBuf),    lastPressureHpa, 2);
    jsonFloat(iaqBuf,  sizeof(iaqBuf),  lastIaq,         2);
    jsonFloat(bvocBuf, sizeof(bvocBuf), lastBvoc,        3);

    char body[384];
    int n = snprintf(body, sizeof(body),
        "{\"mac\":\"%s\","
        "\"co2_ppm\":%s,"
        "\"temp_c\":%s,"
        "\"humidity_pct\":%s,"
        "\"pressure_hpa\":%s,"
        "\"iaq\":%s,"
        "\"iaq_accuracy\":%u,"
        "\"bvoc_ppm\":%s}",
        WiFi.macAddress().c_str(),
        co2Buf, tempBuf, rhBuf, pBuf, iaqBuf,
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

    connectWiFi();
    initScd41();
    initBsec();
}

void loop() {
    // BSEC needs to be ticked frequently; it internally schedules the next
    // BME688 read based on the subscription rate and calls bsecCallback when
    // a new sample is ready.
    if (bsecOk) {
        envSensor.run();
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
    printValueFloat("T",  lastScdTempC, "°C");
    printValueFloat("RH", lastScdHumRH, "%");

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
