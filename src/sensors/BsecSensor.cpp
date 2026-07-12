#include "BsecSensor.h"

#include <Arduino.h>

// BSEC2 config blob: classic IAQ algorithm, 3.3 V supply, 3 s sample rate,
// 4-day learning. Ships with the bsec2 library under src/config/.
static const uint8_t bsec_config[] = {
    #include "config/bme680/bme680_iaq_33v_3s_4d/bsec_iaq.txt"
};

// NVS namespace / key for persisting BSEC's learned calibration state.
static constexpr const char* BSEC_NVS_NAMESPACE = "bsec";
static constexpr const char* BSEC_NVS_KEY       = "state";
// At accuracy 3, re-save at most this often to keep NVS wear bounded.
static constexpr unsigned long BSEC_SAVE_INTERVAL_MS = 60UL * 60UL * 1000UL;

BsecSensor* BsecSensor::instance_ = nullptr;

BsecSensor::BsecSensor(TwoWire& wire, uint8_t address)
    : wire_(wire), address_(address) {}

void BsecSensor::trampoline(const bme68xData /*data*/,
                            const bsecOutputs outputs,
                            const Bsec2 /*bsec*/) {
    if (instance_) instance_->onData(outputs);
}

bool BsecSensor::begin() {
    instance_ = this;

    if (!envSensor_.begin(address_, wire_)) {
        Serial.printf("BSEC2 begin failed: status=%d\n", envSensor_.status);
        return false;
    }

    if (!envSensor_.setConfig(bsec_config)) {
        Serial.printf("BSEC2 setConfig failed: status=%d\n", envSensor_.status);
        return false;
    }

    loadState();

    bsecSensor sensorList[] = {
        BSEC_OUTPUT_IAQ,
        BSEC_OUTPUT_BREATH_VOC_EQUIVALENT,
        BSEC_OUTPUT_RAW_PRESSURE,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY,
        BSEC_OUTPUT_STABILIZATION_STATUS,
        BSEC_OUTPUT_RUN_IN_STATUS,
    };
    if (!envSensor_.updateSubscription(sensorList,
                                       sizeof(sensorList) / sizeof(sensorList[0]),
                                       BSEC_SAMPLE_RATE_LP)) {
        Serial.printf("BSEC2 updateSubscription failed: status=%d\n", envSensor_.status);
        return false;
    }

    envSensor_.attachCallback(&BsecSensor::trampoline);
    ok_ = true;
    Serial.println("BSEC2 initialised (LP mode, 3 s sample rate).");
    Serial.println("IAQ accuracy will progress 0→1→2→3 over the first ~5 minutes of run-in.");
    return true;
}

void BsecSensor::tick(SensorReadings& readings) {
    if (!ok_) return;
    activeReadings_ = &readings;
    envSensor_.run();  // may synchronously invoke trampoline() → onData()
    activeReadings_ = nullptr;
}

void BsecSensor::onData(const bsecOutputs& outputs) {
    if (!activeReadings_) return;

    float iaq = NAN, bvoc = NAN, pRaw = NAN;
    float tBme = NAN, rhBme = NAN;
    uint8_t iaqAcc = 0;
    uint8_t stab = 255, runIn = 255;

    for (uint8_t i = 0; i < outputs.nOutputs; ++i) {
        const bsecData o = outputs.output[i];
        switch (o.sensor_id) {
            case BSEC_OUTPUT_IAQ:                                  iaq   = o.signal; iaqAcc = o.accuracy; break;
            case BSEC_OUTPUT_BREATH_VOC_EQUIVALENT:                bvoc  = o.signal; break;
            case BSEC_OUTPUT_RAW_PRESSURE:                         pRaw  = o.signal; break;
            case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE:  tBme  = o.signal; break;
            case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY:     rhBme = o.signal; break;
            case BSEC_OUTPUT_STABILIZATION_STATUS:                 stab  = (uint8_t)o.signal; break;
            case BSEC_OUTPUT_RUN_IN_STATUS:                        runIn = (uint8_t)o.signal; break;
        }
    }

    // BSEC2 reports raw pressure already in hPa despite the header comment
    // labelling it Pa (confirmed empirically, matches Bosch's own examples).
    activeReadings_->pressureHpa = pRaw;
    activeReadings_->iaq         = iaq;
    activeReadings_->iaqAccuracy = iaqAcc;
    activeReadings_->bvoc        = bvoc;
    activeReadings_->stab        = stab;
    activeReadings_->runIn       = runIn;
    activeReadings_->bmeTempC    = tBme;
    activeReadings_->bmeHumRH    = rhBme;

    if (iaqAcc > lastSavedAccuracy_) {
        saveState("accuracy upgrade");
        lastSavedAccuracy_ = iaqAcc;
    } else if (iaqAcc >= 3 &&
               (uint32_t)(millis() - lastSaveMs_) >= BSEC_SAVE_INTERVAL_MS) {
        saveState("periodic");
    }
}

void BsecSensor::loadState() {
    if (!prefs_.begin(BSEC_NVS_NAMESPACE, false)) {
        Serial.println("BSEC2 NVS open failed; cannot restore state.");
        return;
    }
    if (!prefs_.isKey(BSEC_NVS_KEY)) {
        Serial.println("BSEC2 NVS state not present; will learn from scratch.");
    } else {
        size_t len = prefs_.getBytesLength(BSEC_NVS_KEY);
        if (len == BSEC_MAX_STATE_BLOB_SIZE) {
            uint8_t buf[BSEC_MAX_STATE_BLOB_SIZE];
            prefs_.getBytes(BSEC_NVS_KEY, buf, BSEC_MAX_STATE_BLOB_SIZE);
            if (envSensor_.setState(buf)) {
                Serial.println("BSEC2 state restored from NVS.");
            } else {
                Serial.printf("BSEC2 setState failed: status=%d\n", envSensor_.status);
            }
        } else {
            Serial.printf("BSEC2 NVS state has unexpected size %u (expected %u); ignoring.\n",
                          (unsigned)len, (unsigned)BSEC_MAX_STATE_BLOB_SIZE);
        }
    }
    prefs_.end();
}

void BsecSensor::saveState(const char* reason) {
    uint8_t buf[BSEC_MAX_STATE_BLOB_SIZE];
    if (!envSensor_.getState(buf)) {
        Serial.printf("BSEC2 getState failed: status=%d\n", envSensor_.status);
        return;
    }
    if (!prefs_.begin(BSEC_NVS_NAMESPACE, false)) {
        Serial.println("BSEC2 NVS open failed; cannot save state.");
        return;
    }
    size_t written = prefs_.putBytes(BSEC_NVS_KEY, buf, BSEC_MAX_STATE_BLOB_SIZE);
    prefs_.end();
    if (written == BSEC_MAX_STATE_BLOB_SIZE) {
        Serial.printf("BSEC2 state saved to NVS (%s, %u bytes)\n",
                      reason, (unsigned)written);
        lastSaveMs_ = millis();
    } else {
        Serial.printf("BSEC2 NVS putBytes short write: %u of %u\n",
                      (unsigned)written, (unsigned)BSEC_MAX_STATE_BLOB_SIZE);
    }
}
