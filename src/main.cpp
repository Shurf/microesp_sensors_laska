#include <Arduino.h>
#include <Wire.h>

#include "wifi_credentials.h"

#include "PinConfig.h"
#include "SensorReadings.h"

#include "sensors/ScdSensor.h"
#include "sensors/BsecSensor.h"
#include "sensors/Ze15Sensor.h"

#include "displays/Gc9a01Display.h"

#include "reporting/SerialReporter.h"
#include "reporting/NetworkReporter.h"

// ---- Global state ----
static SensorReadings   readings;

static ScdSensor        scd  (Wire, SCD41_TEMP_OFFSET_C);
static BsecSensor       bsec (Wire, BME688_ADDR);
static Ze15Sensor       ze15 (ZE15_UART_NUM, PIN_ZE15_RX, PIN_ZE15_TX);

static Gc9a01Display    display({
    /*.cs=*/  PIN_DISP_CS,
    /*.dc=*/  PIN_DISP_DC,
    /*.rst=*/ PIN_DISP_RST,
    /*.mosi=*/PIN_DISP_MOSI,
    /*.sck=*/ PIN_DISP_SCK,
}, DISP_ROTATION);

static SerialReporter   serialReporter;
static NetworkReporter  network(WIFI_SSID, WIFI_PASSWORD, INGEST_URL);

// ---- Scan the μSUP bus so we can see what enumerated on boot. ----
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

void setup() {
    Serial.begin(115200);
    delay(1000);

    display.begin();
    display.showBoot("Booting...");

    network.connectWiFi();

    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(100000);
    delay(30);
    scanI2C();

    scd.begin();
    bsec.begin();
    ze15.begin();
}

void loop() {
    // Sensors handle their own internal timing inside tick().
    bsec.tick(readings);
    ze15.tick(readings);
    scd.tick(readings);

    // Periodic outputs.
    uint32_t now = millis();

    static uint32_t lastPrintMs = 0;
    if ((uint32_t)(now - lastPrintMs) >= PRINT_INTERVAL_MS) {
        lastPrintMs = now;
        serialReporter.printReadings(readings);
        network.postReadings(readings);
        network.ensureConnected();
    }

    static uint32_t lastDisplayMs = 0;
    if ((uint32_t)(now - lastDisplayMs) >= DISPLAY_INTERVAL_MS) {
        lastDisplayMs = now;
        display.render(readings);
    }
}
