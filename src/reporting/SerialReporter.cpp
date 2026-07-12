#include "SerialReporter.h"

#include <Arduino.h>
#include <math.h>

#include "Categories.h"

void SerialReporter::printReadings(const SensorReadings& r) {
    Serial.println("────────────────────────────────────────");

    // CO2 (SCD41)
    if (r.co2Ppm == 0) {
        Serial.println("  CO2        --- ppm");
    } else {
        Serial.printf("  CO2     %5u ppm     (%s)\n",
                      r.co2Ppm, Categories::co2Label(r.co2Ppm));
    }

    // CO (ZE15)
    if (r.coPpm < 0) {
        Serial.println("  CO         --- ppm");
    } else {
        Serial.printf("  CO      %5d ppm     (%s)\n",
                      (int)r.coPpm, Categories::coLabel(r.coPpm));
    }

    // ZE15 diagnostics — always shown so we can spot stale/failing frames.
    Serial.printf("  ZE15  bytes=%u  framesOK=%u  framesBad=%u\n",
                  (unsigned)r.ze15.bytesRx, (unsigned)r.ze15.framesOk,
                  (unsigned)r.ze15.framesBad);
    if (r.ze15.haveLastFrame) {
        uint32_t ageMs = millis() - r.ze15.lastFrameMs;
        Serial.printf("  ZE15  last frame (age %u.%03u s):",
                      (unsigned)(ageMs / 1000), (unsigned)(ageMs % 1000));
        for (int i = 0; i < 9; ++i) Serial.printf(" %02X", r.ze15.lastFrame[i]);
        Serial.println();
    }

    // T / RH — SCD41 preferred with BME688 fallback annotation.
    bool tFromBme = false, rhFromBme = false;
    float t  = r.tempC (tFromBme);
    float rh = r.humRH (rhFromBme);
    if (isnan(t)) Serial.println("  T          --- °C");
    else          Serial.printf("  T      %7.2f °C%s\n", t,
                                tFromBme ? "  (BME688)" : "");
    if (isnan(rh)) Serial.println("  RH         --- %");
    else           Serial.printf("  RH     %7.2f %%%s\n", rh,
                                 rhFromBme ? "  (BME688)" : "");

    // Pressure (BME688)
    if (isnan(r.pressureHpa)) {
        Serial.println("  P          --- hPa (   --- mmHg)");
    } else {
        Serial.printf("  P      %7.2f hPa (%6.2f mmHg)\n",
                      r.pressureHpa, r.pressureHpa * 0.7500617f);
    }

    // BSEC — IAQ + bVOC
    if (isnan(r.iaq)) {
        Serial.println("  IAQ        --- ");
    } else {
        Serial.printf("  IAQ    %7.1f       (%s, %s)\n",
                      r.iaq, Categories::iaqLabel(r.iaq),
                      Categories::iaqAccuracyLabel(r.iaqAccuracy));
    }
    Serial.println("           ↳ Indoor Air Quality (0–500, lower = cleaner)");

    if (isnan(r.bvoc)) {
        Serial.println("  bVOC       --- ppm");
    } else {
        Serial.printf("  bVOC    %5.2f ppm     (%s)\n",
                      r.bvoc, Categories::bvocLabel(r.bvoc));
    }
    Serial.println("           ↳ breath-VOC equivalent (exhaled-like organic gases)");

    if (r.stab != 1 || r.runIn != 1) {
        Serial.printf("  BSEC   stab=%u  run-in=%u\n", r.stab, r.runIn);
    }
}
