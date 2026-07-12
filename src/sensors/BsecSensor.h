#pragma once

#include <Wire.h>
#include <Preferences.h>
#include <bsec2.h>

#include "../ISensor.h"

// BME688 + BSEC2 driver. Feeds four "cooked" outputs (IAQ, breath-VOC
// equivalent, raw pressure, and heat-compensated T/RH) into SensorReadings.
// Persists BSEC's learned calibration state to NVS so the algorithm resumes
// its baseline after a reboot instead of running the ~5-minute learn-in.
//
// BSEC's C-style callback takes a function pointer, so this class uses a
// single-instance trampoline (`instance_` static pointer) — instantiating
// more than one BsecSensor at a time will confuse the callback routing.
class BsecSensor : public ISensor {
public:
    BsecSensor(TwoWire& wire, uint8_t address);

    bool begin() override;
    void tick(SensorReadings& readings) override;

private:
    TwoWire&    wire_;
    uint8_t     address_;
    Bsec2       envSensor_;
    Preferences prefs_;
    bool        ok_ = false;

    // Where tick() should stash the parsed BSEC outputs. Set at the top of
    // each tick() call so the static callback can push straight into the
    // caller's SensorReadings object.
    SensorReadings* activeReadings_ = nullptr;

    // NVS state persistence
    uint8_t  lastSavedAccuracy_ = 0;
    uint32_t lastSaveMs_        = 0;

    static BsecSensor* instance_;
    static void trampoline(const bme68xData data,
                           const bsecOutputs outputs,
                           const Bsec2 bsec);
    void onData(const bsecOutputs& outputs);

    void loadState();
    void saveState(const char* reason);
};
