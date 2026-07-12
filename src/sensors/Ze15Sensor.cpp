#include "Ze15Sensor.h"

#include <Arduino.h>
#include <string.h>

Ze15Sensor::Ze15Sensor(uint8_t uartNumber, int rxPin, int txPin)
    : serial_(uartNumber), rxPin_(rxPin), txPin_(txPin) {}

bool Ze15Sensor::begin() {
    serial_.begin(9600, SERIAL_8N1, rxPin_, txPin_);
    Serial.println("ZE15-CO UART started in Q&A polling mode. "
                   "Awaiting first response (warm-up ~3 min for stable readings).");
    return true;
}

void Ze15Sensor::tick(SensorReadings& readings) {
    drainFrames(readings);

    uint32_t now = millis();
    if ((uint32_t)(now - lastQueryMs_) >= 1000) {
        lastQueryMs_ = now;
        sendQuery();
    }
}

uint8_t Ze15Sensor::checksum(const uint8_t* b) {
    uint8_t s = 0;
    for (int i = 1; i < 8; ++i) s += b[i];
    return (uint8_t)((~s) + 1);
}

void Ze15Sensor::drainFrames(SensorReadings& readings) {
    while (serial_.available()) {
        uint8_t c = serial_.read();
        ++readings.ze15.bytesRx;
        if (idx_ == 0 && c != 0xFF) continue;  // resync on start byte
        buf_[idx_++] = c;
        if (idx_ != 9) continue;

        idx_ = 0;
        memcpy(readings.ze15.lastFrame, buf_, 9);
        readings.ze15.haveLastFrame = true;
        readings.ze15.lastFrameMs   = millis();

        if (checksum(buf_) != buf_[8]) {
            ++readings.ze15.framesBad;
            continue;
        }

        int ppm = -1;
        if (buf_[1] == 0x86) {
            // Q&A response: concentration at bytes 2..3 (big-endian).
            ppm = ((int)buf_[2] << 8) | buf_[3];
        } else if (buf_[1] == 0x04) {
            // Active-upload frame: conc at 4..5, byte 3 = decimal position.
            int raw = ((int)buf_[4] << 8) | buf_[5];
            ppm = (buf_[3] == 0x01) ? (raw / 10) : raw;
        } else {
            ++readings.ze15.framesBad;
            continue;
        }
        ++readings.ze15.framesOk;
        readings.coPpm = (int16_t)ppm;
    }
}

void Ze15Sensor::sendQuery() {
    // Documented "read gas concentration" Q&A query. Response starts FF 86.
    static const uint8_t QUERY[9] = {
        0xFF, 0x01, 0x86, 0x00, 0x00, 0x00, 0x00, 0x00, 0x79
    };
    serial_.write(QUERY, sizeof(QUERY));
}
