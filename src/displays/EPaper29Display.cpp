#include "EPaper29Display.h"

#ifdef USE_EPAPER_DISPLAY

#include <Arduino.h>
#include <SPI.h>
#include <math.h>

#include <GxEPD2_BW.h>

// SSD1680, 296×128. This is the confirmed-good driver for our panel — it
// renders correctly on the WROOM board, so treat a blank screen elsewhere as
// a wiring/pin fault, NOT as a reason to go guessing at other panel classes.
// Overridable only for the case where a future panel really is different:
//   build_flags = -D EPD_PANEL=GxEPD2_290_BS
#ifndef EPD_PANEL
#define EPD_PANEL GxEPD2_290_T94
#endif

#define EPD_STRINGIFY(x) #x
#define EPD_HEADER(x) EPD_STRINGIFY(epd/x.h)
#include EPD_HEADER(EPD_PANEL)

#include "../reporting/Categories.h"

// Colours as defined by GxEPD2_BW.
static constexpr uint16_t EPD_BLACK = 0x0000;
static constexpr uint16_t EPD_WHITE = 0xFFFF;

// The selected panel, and the page-buffered display wrapping it (full
// framebuffer = 4736 B).
using EpdPanel   = EPD_PANEL;
using EpdDisplay = GxEPD2_BW<EpdPanel, EpdPanel::HEIGHT>;

struct EPaper29Display::Impl {
    EpdDisplay display;

    Impl(int cs, int dc, int rst, int busy)
        : display(EpdPanel(cs, dc, rst, busy)) {}
};

EPaper29Display::EPaper29Display(const Pins& pins, uint8_t rotation)
    : pins_(pins), rotation_(rotation) {}

EPaper29Display::~EPaper29Display() {
    delete impl_;
}

#ifdef EPD_PIN_WIGGLE_TEST
// Build with -D EPD_PIN_WIGGLE_TEST to prove the wiring physically. Each
// display line is held HIGH for 2 s, then LOW for 2 s, one at a time, forever.
// Put a multimeter (or an LED to GND) on the *panel* end of the wire — not the
// board pad — and confirm it follows. A line that never moves is either not
// broken out on this header or not connected.
//
// This exists because a bad DC line is invisible in software: the panel resets,
// twitches BUSY, reports a successful refresh, and shows nothing.
static void wigglePins(const EPaper29Display::Pins& p) {
    const struct { const char* name; int pin; } lines[] = {
        {"CS",   p.cs},
        {"DC",   p.dc},
        {"RST",  p.rst},
        {"MOSI", p.mosi},
        {"SCK",  p.sck},
    };
    for (auto& l : lines) pinMode(l.pin, OUTPUT);
    pinMode(p.busy, INPUT);

    Serial.println("[EPD] PIN WIGGLE TEST — probe each wire at the panel end.");
    for (;;) {
        for (auto& l : lines) {
            Serial.printf("[EPD] %s (GPIO %d) HIGH ... BUSY=%s\n",
                          l.name, l.pin, digitalRead(p.busy) ? "H" : "L");
            digitalWrite(l.pin, HIGH);
            delay(2000);
            Serial.printf("[EPD] %s (GPIO %d) LOW\n", l.name, l.pin);
            digitalWrite(l.pin, LOW);
            delay(2000);
        }
    }
}
#endif

bool EPaper29Display::begin() {
#ifdef EPD_PIN_WIGGLE_TEST
    wigglePins(pins_);   // never returns
#endif

    Serial.printf("[EPD] begin(): SPI.begin(sck=%d, mosi=%d)\n",
                  pins_.sck, pins_.mosi);
    SPI.begin(pins_.sck, /*miso*/ -1, pins_.mosi, /*ss*/ -1);

    // GxEPD2 drives these pins before it calls pinMode() on them, which makes
    // the ESP32 core log "IO n is not set as GPIO". Claim them up front so the
    // log stays readable — the errors were harmless, but they hide real ones.
    pinMode(pins_.cs,  OUTPUT);
    pinMode(pins_.dc,  OUTPUT);
    pinMode(pins_.rst, OUTPUT);
    pinMode(pins_.busy, INPUT);

    // Is anything actually on the other end of the BUSY wire? A powered panel
    // drives BUSY hard enough to beat the ESP32's ~45 kΩ internal pulls, so its
    // level won't follow them. A floating line — panel unpowered, or the wire
    // not landing on a real pad — follows whichever pull we enable.
    //
    // This matters because a floating BUSY reads LOW, GxEPD2 reads LOW as
    // "panel idle", and every refresh then returns instantly with no error and
    // a blank screen. It is the failure that looks most like success.
    pinMode(pins_.busy, INPUT_PULLUP);
    delayMicroseconds(50);
    bool pulledUp = digitalRead(pins_.busy);
    pinMode(pins_.busy, INPUT_PULLDOWN);
    delayMicroseconds(50);
    bool pulledDown = digitalRead(pins_.busy);
    pinMode(pins_.busy, INPUT);

    if (pulledUp != pulledDown) {
        Serial.printf("[EPD] *** BUSY (GPIO %d) is FLOATING — it follows the "
                      "internal pulls (up=%d, down=%d). Nothing is driving it: "
                      "check panel VCC/GND and the BUSY wire. ***\n",
                      pins_.busy, pulledUp, pulledDown);
    } else {
        Serial.printf("[EPD] BUSY (GPIO %d) is driven %s by the panel — good.\n",
                      pins_.busy, pulledUp ? "HIGH" : "LOW");
    }

    Serial.printf("[EPD] constructing driver (cs=%d dc=%d rst=%d busy=%d)\n",
                  pins_.cs, pins_.dc, pins_.rst, pins_.busy);
    impl_ = new Impl(pins_.cs, pins_.dc, pins_.rst, pins_.busy);

    Serial.println("[EPD] calling display.init() ...");
    uint32_t t0 = millis();
    impl_->display.init(115200 /* diag baud: let GxEPD2 log busy timeouts */,
                        true  /* initial full refresh */,
                        10    /* reset duration ms */,
                        false /* pull-down reset polarity */);
    Serial.printf("[EPD] display.init() returned after %lu ms, BUSY now %s\n",
                  (unsigned long)(millis() - t0),
                  digitalRead(pins_.busy) ? "HIGH" : "LOW");

    impl_->display.setRotation(rotation_);

    ok_ = true;
    Serial.println("2.9\" e-paper (GxEPD2_290_T94) initialised.");
    return true;
}

void EPaper29Display::showBoot(const char* message) {
    if (!ok_) return;
    Serial.println("[EPD] showBoot(): starting full refresh");
    uint32_t t0 = millis();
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
    // A real 2.9" full refresh takes ~2-3 s. Anything near-instant means the
    // panel never asserted BUSY, i.e. it isn't seeing our commands.
    Serial.printf("[EPD] showBoot(): full refresh complete in %lu ms\n",
                  (unsigned long)(millis() - t0));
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
