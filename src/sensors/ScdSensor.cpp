#include "ScdSensor.h"

#include <Arduino.h>

ScdSensor::ScdSensor(TwoWire& wire, float tempOffsetC, uint8_t address)
    : wire_(wire), tempOffsetC_(tempOffsetC), address_(address) {}

void ScdSensor::printErr(const char* where, int16_t err) {
    char msg[256];
    errorToString(static_cast<uint16_t>(err), msg, sizeof(msg));
    Serial.printf("SCD41 %s error: %s\n", where, msg);
}

bool ScdSensor::begin() {
    // Probe: is anything at the SCD41 address? If not, skip all the
    // configuration commands so we don't spam I2C errors every 1 s from
    // the polling loop.
    wire_.beginTransmission(address_);
    if (wire_.endTransmission() != 0) {
        Serial.println("SCD41 not detected on μSUP bus; skipping init.");
        return false;
    }

    scd4x_.begin(wire_, address_);

    int16_t err = scd4x_.stopPeriodicMeasurement();
    if (err) printErr("stopPeriodicMeasurement", err);
    delay(500);

    // Apply the temperature-offset compensation. Volatile RAM only —
    // re-applied on each boot instead of persisting to EEPROM.
    err = scd4x_.setTemperatureOffset(tempOffsetC_);
    if (err) {
        printErr("setTemperatureOffset", err);
    } else {
        Serial.printf("SCD41 temperature offset set to %.2f °C\n", tempOffsetC_);
    }

    uint64_t serial = 0;
    err = scd4x_.getSerialNumber(serial);
    if (err) {
        printErr("getSerialNumber", err);
    } else {
        Serial.printf("SCD41 serial: 0x%012llX\n", serial);
    }

    err = scd4x_.startPeriodicMeasurement();
    if (err) {
        printErr("startPeriodicMeasurement", err);
        return false;
    }

    Serial.println("SCD41 periodic measurement started (new sample every 5 s).");
    present_ = true;
    return true;
}

void ScdSensor::tick(SensorReadings& readings) {
    if (!present_) return;

    uint32_t now = millis();
    if ((uint32_t)(now - lastPollMs_) < 1000) return;
    lastPollMs_ = now;

    bool ready = false;
    int16_t err = scd4x_.getDataReadyStatus(ready);
    if (err) { printErr("getDataReadyStatus", err); return; }
    if (!ready) return;

    uint16_t co2 = 0;
    float tempC = 0.0f, humRH = 0.0f;
    err = scd4x_.readMeasurement(co2, tempC, humRH);
    if (err) { printErr("readMeasurement", err); return; }
    if (co2 == 0) return;  // sensor still warming up

    readings.co2Ppm   = co2;
    readings.scdTempC = tempC;
    readings.scdHumRH = humRH;
}
