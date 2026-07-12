#pragma once

#include "SensorReadings.h"

// Every sensor implements this. `begin()` runs once at boot, `tick()` is
// called on every main-loop iteration and handles its own internal
// timing (BSEC frequent tick, ZE15 1 Hz poll, SCD41 1 s read, etc.).
class ISensor {
public:
    virtual ~ISensor() = default;

    // Initialise the underlying hardware. Prints its own status to
    // Serial. Returns true if the sensor is present and usable; a
    // false return leaves the sensor's fields in SensorReadings at
    // their "no data" defaults but does not abort the rest of the
    // system.
    virtual bool begin() = 0;

    // Called every loop iteration. Implementations that need periodic
    // work (SCD41 polling every 1 s, ZE15 query every 1 s) track their
    // own timers internally.
    virtual void tick(SensorReadings& readings) = 0;
};
