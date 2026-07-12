#pragma once

#include <Adafruit_GC9A01A.h>

#include "../IDisplay.h"

// 240×240 round GC9A01 driven via Adafruit_GC9A01A. Layout: seven
// vertically-stacked, horizontally-centred colour-coded rows.
//
// NOTE: When SCK/MOSI don't match VSPI's native pins (18/23), or when
// DC/RST/CS overlap with SPI native pins, explicit SPI.begin() with
// MISO=-1/SS=-1 is required before begin() so the peripheral manager
// doesn't claim pins we need as GPIOs. This class does both internally.
class Gc9a01Display : public IDisplay {
public:
    struct Pins {
        int cs;
        int dc;
        int rst;
        int mosi;
        int sck;
    };

    Gc9a01Display(const Pins& pins,
                  uint8_t rotation      = 1,
                  uint32_t spiFreqHz    = 10000000);
    ~Gc9a01Display() override;

    bool begin() override;
    void showBoot(const char* message) override;
    void render(const SensorReadings& readings) override;

private:
    Pins               pins_;
    uint8_t            rotation_;
    uint32_t           spiFreqHz_;
    Adafruit_GC9A01A*  display_ = nullptr;
    bool               ok_ = false;

    void drawRow(const char* text, int y, int tier);
};
