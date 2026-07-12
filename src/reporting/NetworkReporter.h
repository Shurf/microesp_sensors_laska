#pragma once

#include "../SensorReadings.h"

// Owns the WiFi connection and pushes readings to a Django ingest endpoint.
// A missed POST is not retried — the dashboard's bucketed query handles
// gaps natively.
class NetworkReporter {
public:
    NetworkReporter(const char* ssid, const char* password, const char* ingestUrl);

    // Blocks until connected or timeout expires. Prints status to Serial.
    bool connectWiFi(uint32_t timeoutMs = 20000);

    // Best-effort. Silently no-ops if WiFi is down.
    void postReadings(const SensorReadings& readings);

    // If the WiFi link has dropped, request an async reconnect.
    void ensureConnected();

private:
    const char* ssid_;
    const char* password_;
    const char* ingestUrl_;
};
