#include "Gc9a01Display.h"

#include <Arduino.h>
#include <SPI.h>
#include <math.h>

#include "../reporting/Categories.h"

Gc9a01Display::Gc9a01Display(const Pins& pins, uint8_t rotation, uint32_t spiFreqHz)
    : pins_(pins), rotation_(rotation), spiFreqHz_(spiFreqHz) {}

Gc9a01Display::~Gc9a01Display() {
    delete display_;
}

bool Gc9a01Display::begin() {
    // Pre-claim SPI on our custom pins with MISO/SS=-1. This keeps the
    // peripheral manager from grabbing GPIO 19 (VSPI MISO default) so we
    // can use it as DC (or RST/CS) via digitalWrite.
    SPI.begin(pins_.sck, /*miso*/ -1, pins_.mosi, /*ss*/ -1);

    display_ = new Adafruit_GC9A01A(pins_.cs, pins_.dc, pins_.rst);
    display_->begin(spiFreqHz_);
    display_->setRotation(rotation_);

    ok_ = true;
    Serial.println("GC9A01 display initialised.");
    return true;
}

void Gc9a01Display::showBoot(const char* message) {
    if (!ok_) return;
    display_->fillScreen(0x0000);
    display_->setTextColor(0xFFFF);
    display_->setTextSize(2);
    display_->setCursor(60, 110);
    display_->print(message);
}

void Gc9a01Display::drawRow(const char* text, int y, int tier) {
    uint16_t color = (tier < 0) ? 0xFFFF : Categories::tierColor(tier);
    display_->setTextColor(color);
    int16_t x1, y1; uint16_t w, h;
    display_->getTextBounds(text, 0, 0, &x1, &y1, &w, &h);
    display_->setCursor((240 - w) / 2, y);
    display_->print(text);
}

void Gc9a01Display::render(const SensorReadings& readings) {
    if (!ok_) return;
    display_->fillScreen(0x0000);
    display_->setTextSize(2);

    char buf[24];

    // Row 1: Temperature — SCD41 preferred, BME688 fallback. No category.
    bool fromBme = false;
    float t = readings.tempC(fromBme);
    if (isnan(t)) snprintf(buf, sizeof(buf), "T --- \xF7""C");
    else          snprintf(buf, sizeof(buf), "%.1f \xF7""C", t);
    drawRow(buf, 25, -1);

    // Row 2: Humidity — categorised by comfort band.
    float rh = readings.humRH(fromBme);
    if (isnan(rh)) { snprintf(buf, sizeof(buf), "RH --- %%"); drawRow(buf, 55, -1); }
    else           { snprintf(buf, sizeof(buf), "%.1f %%", rh);
                     drawRow(buf, 55, Categories::rhTier(rh)); }

    // Row 3: Pressure in mmHg.
    if (isnan(readings.pressureHpa)) snprintf(buf, sizeof(buf), "P --- mm");
    else                              snprintf(buf, sizeof(buf), "%.1f mm",
                                                readings.pressureHpa * 0.7500617f);
    drawRow(buf, 85, -1);

    // Row 4: CO2 (SCD41).
    if (readings.co2Ppm == 0) { snprintf(buf, sizeof(buf), "co2=---"); drawRow(buf, 115, -1); }
    else                      { snprintf(buf, sizeof(buf), "co2=%u", (unsigned)readings.co2Ppm);
                                drawRow(buf, 115, Categories::co2Tier(readings.co2Ppm)); }

    // Row 5: CO (ZE15).
    if (readings.coPpm < 0) { snprintf(buf, sizeof(buf), "CO=---"); drawRow(buf, 145, -1); }
    else                    { snprintf(buf, sizeof(buf), "CO=%d", (int)readings.coPpm);
                              drawRow(buf, 145, Categories::coTier(readings.coPpm)); }

    // Row 6: IAQ (BSEC2).
    if (isnan(readings.iaq)) { snprintf(buf, sizeof(buf), "IAQ=---"); drawRow(buf, 175, -1); }
    else                     { snprintf(buf, sizeof(buf), "IAQ=%.1f", readings.iaq);
                               drawRow(buf, 175, Categories::iaqTier(readings.iaq)); }

    // Row 7: bVOC (BSEC2).
    if (isnan(readings.bvoc)) { snprintf(buf, sizeof(buf), "VOC=---"); drawRow(buf, 205, -1); }
    else                      { snprintf(buf, sizeof(buf), "VOC=%.2f", readings.bvoc);
                                drawRow(buf, 205, Categories::bvocTier(readings.bvoc)); }
}
