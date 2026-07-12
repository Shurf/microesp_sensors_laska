#pragma once

#include <stdint.h>
#include <math.h>

// Diagnostics buffered by Ze15Sensor for the serial reporter. Kept in the
// shared readings struct so nothing except the reporter needs a reference
// to the sensor object itself.
struct Ze15Diagnostics {
    uint32_t bytesRx     = 0;
    uint32_t framesOk    = 0;
    uint32_t framesBad   = 0;
    uint8_t  lastFrame[9] = {0};
    bool     haveLastFrame = false;
    uint32_t lastFrameMs = 0;
};

// Central snapshot of everything the sensors have reported so far.
// Producers (sensor classes) fill in fields; consumers (display, serial
// reporter, network reporter) read from a single reference. `NaN` or 0
// means "no data yet" per the field's convention.
struct SensorReadings {
    // SCD41 (I2C, 0x62): true CO2 via NDIR, plus temperature and humidity.
    uint16_t co2Ppm    = 0;      // 0 = no reading
    float    scdTempC  = NAN;
    float    scdHumRH  = NAN;

    // Winsen ZE15-CO (UART): true CO ppm via electrochemical cell.
    int16_t coPpm      = -1;     // -1 = no reading

    // BME688 + BSEC2 (I2C, 0x77): IAQ index, breath-VOC equivalent, raw
    // pressure, plus BSEC's heat-compensated T/RH (used as fallback for
    // SCD41's T/RH when SCD41 is not present).
    float   pressureHpa  = NAN;
    float   iaq          = NAN;
    uint8_t iaqAccuracy  = 0;    // 0=stabilizing → 3=calibrated
    float   bvoc         = NAN;
    uint8_t stab         = 255;  // BSEC stabilization status
    uint8_t runIn        = 255;  // BSEC run-in status
    float   bmeTempC     = NAN;
    float   bmeHumRH     = NAN;

    // ZE15 UART-level diagnostics (bytes seen, frames parsed, last raw frame).
    Ze15Diagnostics ze15;

    // Preferred temperature: SCD41 first, BME688 fallback. Sets `fromBme`
    // so callers can annotate the source.
    float tempC(bool& fromBme) const {
        if (!isnan(scdTempC)) { fromBme = false; return scdTempC; }
        fromBme = true;  return bmeTempC;
    }
    float humRH(bool& fromBme) const {
        if (!isnan(scdHumRH)) { fromBme = false; return scdHumRH; }
        fromBme = true;  return bmeHumRH;
    }
};
