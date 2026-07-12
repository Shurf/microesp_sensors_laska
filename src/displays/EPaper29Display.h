#pragma once

// GxEPD2 pulls in a lot of headers; keep them inside the .cpp where possible.
// Forward-declare the underlying panel type via a pImpl-style opaque handle
// so main.cpp only needs to include this file to switch displays.

#include "../IDisplay.h"

// 2.9" 296×128 monochrome e-paper via GxEPD2, driven over the same SPI bus
// as the GC9A01. Suitable for LaFvin / generic Chinese SSD1680-based
// 2.9" e-paper modules with the header pin order:
//   GND VCC SCL SDA RES DC CS BUSY
//
// Compared to the GC9A01 driver, this class:
//   - reuses the same SCK/MOSI/CS/DC/RST pins (only BUSY is new);
//   - refreshes at a lower cadence — e-paper full refresh takes ~2-3 s and
//     each refresh counts against the panel's rated lifetime;
//   - is monochrome, so category labels are shown textually in brackets
//     rather than as row colour.
class EPaper29Display : public IDisplay {
public:
    struct Pins {
        int cs;
        int dc;
        int rst;
        int mosi;
        int sck;
        int busy;
    };

    EPaper29Display(const Pins& pins, uint8_t rotation = 1);
    ~EPaper29Display() override;

    bool begin() override;
    void showBoot(const char* message) override;
    void render(const SensorReadings& readings) override;

private:
    struct Impl;   // GxEPD2 buffer + driver instance
    Impl*   impl_ = nullptr;
    Pins    pins_;
    uint8_t rotation_;
    bool    ok_ = false;
};
