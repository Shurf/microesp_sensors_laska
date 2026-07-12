#include "EPaper29Display.h"

#ifdef USE_EPAPER_DISPLAY

#include <Arduino.h>
#include <SPI.h>
#include <math.h>

#include <GxEPD2_BW.h>
#include <epd/GxEPD2_290_T94.h>   // SSD1680, 296×128 — most common variant
                                  // on generic Chinese 2.9" e-paper modules.
                                  // If your panel uses a different driver IC,
                                  // swap this include and the type in Impl.

#include "../reporting/Categories.h"

// Colours as defined by GxEPD2_BW.
static constexpr uint16_t EPD_BLACK = 0x0000;
static constexpr uint16_t EPD_WHITE = 0xFFFF;

struct EPaper29Display::Impl {
    // Buffered display for full page-based drawing. Template args are the
    // driver class and the page-buffer height (full framebuffer = 4736 B).
    GxEPD2_BW<GxEPD2_290_T94, GxEPD2_290_T94::HEIGHT> display;

    Impl(int cs, int dc, int rst, int busy)
        : display(GxEPD2_290_T94(cs, dc, rst, busy)) {}
};

EPaper29Display::EPaper29Display(const Pins& pins, uint8_t rotation)
    : pins_(pins), rotation_(rotation) {}

EPaper29Display::~EPaper29Display() {
    delete impl_;
}

bool EPaper29Display::begin() {
    Serial.printf("[EPD] begin(): SPI.begin(sck=%d, mosi=%d)\n",
                  pins_.sck, pins_.mosi);
    SPI.begin(pins_.sck, /*miso*/ -1, pins_.mosi, /*ss*/ -1);

    Serial.printf("[EPD] constructing driver (cs=%d dc=%d rst=%d busy=%d)\n",
                  pins_.cs, pins_.dc, pins_.rst, pins_.busy);
    impl_ = new Impl(pins_.cs, pins_.dc, pins_.rst, pins_.busy);

    Serial.println("[EPD] calling display.init() ...");
    impl_->display.init(0     /* diag baud (0 = don't touch Serial) */,
                        true  /* initial full refresh */,
                        10    /* reset duration ms */,
                        false /* pull-down reset polarity */);
    Serial.println("[EPD] display.init() returned");

    impl_->display.setRotation(rotation_);

    ok_ = true;
    Serial.println("2.9\" e-paper (GxEPD2_290_T94) initialised.");
    return true;
}

void EPaper29Display::showBoot(const char* message) {
    if (!ok_) return;
    Serial.println("[EPD] showBoot(): starting full refresh");
    auto& d = impl_->display;
    d.setFullWindow();
    d.firstPage();
    do {
        d.fillScreen(EPD_WHITE);
        d.setTextColor(EPD_BLACK);
        d.setTextSize(2);
        int16_t x1, y1; uint16_t w, h;
        d.getTextBounds(message, 0, 0, &x1, &y1, &w, &h);
        d.setCursor((d.width() - w) / 2, (d.height() - h) / 2);
        d.print(message);
    } while (d.nextPage());
    Serial.println("[EPD] showBoot(): full refresh complete");
}

// Print `text` left-aligned at (x, y). Kept simple — layout constants are
// tuned for portrait 128×296 with size-2 font.
static void drawLine(GxEPD2_BW<GxEPD2_290_T94, GxEPD2_290_T94::HEIGHT>& d,
                     const char* text, int y) {
    d.setCursor(4, y);
    d.print(text);
}

void EPaper29Display::render(const SensorReadings& r) {
    if (!ok_) return;
    auto& d = impl_->display;
    d.setFullWindow();
    d.firstPage();
    do {
        d.fillScreen(EPD_WHITE);
        d.setTextColor(EPD_BLACK);
        d.setTextSize(2);

        char buf[32];

        // Row layout: 7 rows across a 128×296 portrait window.
        // Rows start at y=6 and space every ~38 px so descenders don't clip.

        bool fromBme = false;
        float t = r.tempC(fromBme);
        if (isnan(t)) snprintf(buf, sizeof(buf), "T ---");
        else          snprintf(buf, sizeof(buf), "%.1f \xF7""C", t);
        drawLine(d, buf, 6);

        float rh = r.humRH(fromBme);
        if (isnan(rh)) snprintf(buf, sizeof(buf), "RH ---");
        else           snprintf(buf, sizeof(buf), "%.1f %%", rh);
        drawLine(d, buf, 44);

        if (isnan(r.pressureHpa)) snprintf(buf, sizeof(buf), "P ---");
        else                      snprintf(buf, sizeof(buf), "%.1f mm",
                                            r.pressureHpa * 0.7500617f);
        drawLine(d, buf, 82);

        if (r.co2Ppm == 0) snprintf(buf, sizeof(buf), "co2=---");
        else               snprintf(buf, sizeof(buf), "co2=%u", (unsigned)r.co2Ppm);
        drawLine(d, buf, 120);

        if (r.coPpm < 0) snprintf(buf, sizeof(buf), "CO=---");
        else             snprintf(buf, sizeof(buf), "CO=%d", (int)r.coPpm);
        drawLine(d, buf, 158);

        if (isnan(r.iaq)) snprintf(buf, sizeof(buf), "IAQ=---");
        else              snprintf(buf, sizeof(buf), "IAQ=%.1f", r.iaq);
        drawLine(d, buf, 196);

        if (isnan(r.bvoc)) snprintf(buf, sizeof(buf), "VOC=---");
        else               snprintf(buf, sizeof(buf), "VOC=%.2f", r.bvoc);
        drawLine(d, buf, 234);

        // Small footer with BSEC accuracy so we know if IAQ can be trusted.
        d.setTextSize(1);
        snprintf(buf, sizeof(buf), "IAQ acc: %s",
                 Categories::iaqAccuracyLabel(r.iaqAccuracy));
        d.setCursor(4, 278);
        d.print(buf);
    } while (d.nextPage());
}

#else  // USE_EPAPER_DISPLAY

// When the e-paper display isn't selected at compile time, ship trivial
// stubs so the class type exists (main.cpp doesn't include this file in
// that case, but the linker still sees the .cpp).
#include <Arduino.h>
EPaper29Display::EPaper29Display(const Pins& p, uint8_t r) : pins_(p), rotation_(r) {}
EPaper29Display::~EPaper29Display() {}
bool EPaper29Display::begin() { return false; }
void EPaper29Display::showBoot(const char*) {}
void EPaper29Display::render(const SensorReadings&) {}

#endif  // USE_EPAPER_DISPLAY
