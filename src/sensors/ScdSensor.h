#pragma once

#include <Wire.h>
#include <SensirionI2cScd4x.h>

#include "../ISensor.h"

// Sensirion SCD41 driver — true NDIR CO2, plus temperature and humidity.
// Polls the sensor at 1 Hz; internal periodic-measurement mode produces a
// fresh sample every 5 s, so most poll ticks find no new data (fast path).
class ScdSensor : public ISensor {
public:
    ScdSensor(TwoWire& wire, float tempOffsetC, uint8_t address = 0x62);

    bool begin() override;
    void tick(SensorReadings& readings) override;

    bool isPresent() const { return present_; }

private:
    TwoWire&           wire_;
    float              tempOffsetC_;
    uint8_t            address_;
    SensirionI2cScd4x  scd4x_;
    bool               present_ = false;
    uint32_t           lastPollMs_ = 0;

    void printErr(const char* where, int16_t err);
};
