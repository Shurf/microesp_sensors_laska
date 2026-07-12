#pragma once

#include "../SensorReadings.h"

// Prints the current readings as a human-readable block to Serial.
// Format: banner line, then per-metric rows with category labels and
// diagnostic info for the ZE15 UART.
class SerialReporter {
public:
    void printReadings(const SensorReadings& readings);
};
