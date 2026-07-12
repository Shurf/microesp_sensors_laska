#include "NetworkReporter.h"

#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <math.h>

NetworkReporter::NetworkReporter(const char* ssid, const char* password, const char* ingestUrl)
    : ssid_(ssid), password_(password), ingestUrl_(ingestUrl) {}

bool NetworkReporter::connectWiFi(uint32_t timeoutMs) {
    Serial.println();
    Serial.printf("Connecting to WiFi SSID: %s\n", ssid_);

    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid_, password_);

    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
        delay(500);
        Serial.print('.');
    }
    Serial.println();

    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("WiFi connected");
        Serial.print("IP address:  "); Serial.println(WiFi.localIP());
        Serial.print("MAC:         "); Serial.println(WiFi.macAddress());
        Serial.print("RSSI:        "); Serial.print(WiFi.RSSI()); Serial.println(" dBm");
        return true;
    }
    Serial.printf("WiFi connect failed, status=%d\n", WiFi.status());
    return false;
}

void NetworkReporter::ensureConnected() {
    if (WiFi.status() != WL_CONNECTED) WiFi.reconnect();
}

// Convert a float to JSON: a finite number, or the literal `null`.
static void jsonFloat(char* buf, size_t n, float v, int decimals) {
    if (isnan(v) || isinf(v)) snprintf(buf, n, "null");
    else                       snprintf(buf, n, "%.*f", decimals, v);
}

void NetworkReporter::postReadings(const SensorReadings& r) {
    if (WiFi.status() != WL_CONNECTED) return;

    char co2Buf[16], coBuf[16], tempBuf[16], rhBuf[16], pBuf[16], iaqBuf[16], bvocBuf[16];
    if (r.co2Ppm == 0) snprintf(co2Buf, sizeof(co2Buf), "null");
    else               snprintf(co2Buf, sizeof(co2Buf), "%u", (unsigned)r.co2Ppm);
    if (r.coPpm < 0)   snprintf(coBuf,  sizeof(coBuf),  "null");
    else               snprintf(coBuf,  sizeof(coBuf),  "%d", (int)r.coPpm);

    bool tFromBme = false, rhFromBme = false;
    jsonFloat(tempBuf, sizeof(tempBuf), r.tempC(tFromBme),  2);
    jsonFloat(rhBuf,   sizeof(rhBuf),   r.humRH(rhFromBme), 2);
    jsonFloat(pBuf,    sizeof(pBuf),    r.pressureHpa, 2);
    jsonFloat(iaqBuf,  sizeof(iaqBuf),  r.iaq,          2);
    jsonFloat(bvocBuf, sizeof(bvocBuf), r.bvoc,         3);

    char body[416];
    int n = snprintf(body, sizeof(body),
        "{\"mac\":\"%s\","
        "\"co2_ppm\":%s,"
        "\"co_ppm\":%s,"
        "\"temp_c\":%s,"
        "\"humidity_pct\":%s,"
        "\"pressure_hpa\":%s,"
        "\"iaq\":%s,"
        "\"iaq_accuracy\":%u,"
        "\"bvoc_ppm\":%s}",
        WiFi.macAddress().c_str(),
        co2Buf, coBuf, tempBuf, rhBuf, pBuf, iaqBuf,
        (unsigned)r.iaqAccuracy, bvocBuf);
    if (n <= 0 || n >= (int)sizeof(body)) {
        Serial.println("ingest: body truncated, skipping");
        return;
    }

    HTTPClient http;
    http.setConnectTimeout(2000);
    http.setTimeout(3000);
    if (!http.begin(ingestUrl_)) {
        Serial.println("ingest: http.begin failed");
        return;
    }
    http.addHeader("Content-Type", "application/json");
    int code = http.POST((uint8_t*)body, (size_t)n);
    if (code <= 0) {
        Serial.printf("ingest: POST failed: %s\n", http.errorToString(code).c_str());
    } else if (code >= 400) {
        Serial.printf("ingest: POST status %d\n", code);
    }
    http.end();
}
