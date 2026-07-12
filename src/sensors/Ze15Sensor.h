#pragma once

#include <HardwareSerial.h>

#include "../ISensor.h"

// Winsen ZE15-CO driver — electrochemical CO sensor over UART. Operates in
// Q&A mode: we send a "read gas concentration" query once per second and
// parse the 9-byte response frame the sensor replies with.
//
// The active-upload frame format is also recognised (in case a batch ships
// configured for it):
//   [0] 0xFF (start)
//   [1] 0x04 (gas type = CO)  |  0x86 (Q&A read-gas response)
//   [2] gas unit (0x03 = ppm)  |  conc high (Q&A)
//   [3] decimal position       |  conc low  (Q&A)
//   [4] conc high              |  reserved
//   [5] conc low               |  reserved
//   [6-7] full-scale range
//   [8] checksum = (~Σ bytes[1..7]) + 1
class Ze15Sensor : public ISensor {
public:
    Ze15Sensor(uint8_t uartNumber, int rxPin, int txPin);

    bool begin() override;
    void tick(SensorReadings& readings) override;

private:
    HardwareSerial serial_;
    int rxPin_;
    int txPin_;

    // Frame parser state
    uint8_t buf_[9] = {0};
    int idx_ = 0;

    // Query timer
    uint32_t lastQueryMs_ = 0;

    static uint8_t checksum(const uint8_t* b);
    void drainFrames(SensorReadings& readings);
    void sendQuery();
};
