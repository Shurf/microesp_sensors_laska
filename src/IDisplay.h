#pragma once

#include "SensorReadings.h"

// Abstract display interface. Concrete implementations own their driver
// library, colour palette, and layout. Everything the main loop needs to
// know about a display is: init it once, ask it to show a boot message,
// and hand it the readings periodically.
//
// Adding a new display type (e.g. SSD1306 OLED, e-paper) is done by
// implementing this interface — no other module changes.
class IDisplay {
public:
    virtual ~IDisplay() = default;

    // Bring up the hardware. Returns true on success. Prints its own
    // status to Serial.
    virtual bool begin() = 0;

    // Simple centered message shown before sensors have data. Used
    // once during setup(); implementations may render however they like.
    virtual void showBoot(const char* message) = 0;

    // Render the current readings. Called periodically from the main
    // loop (currently every DISPLAY_INTERVAL_MS).
    virtual void render(const SensorReadings& readings) = 0;
};
