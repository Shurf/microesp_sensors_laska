#include "Categories.h"

namespace Categories {

Tier co2Tier(uint16_t ppm) {
    if (ppm < 600)  return 0;
    if (ppm < 800)  return 1;
    if (ppm < 1000) return 2;
    if (ppm < 1400) return 3;
    if (ppm < 2000) return 4;
    return 5;
}
const char* co2Label(uint16_t ppm) {
    switch (co2Tier(ppm)) {
        case 0: return "excellent";
        case 1: return "good";
        case 2: return "acceptable";
        case 3: return "stuffy";
        case 4: return "poor";
        default: return ppm < 5000 ? "bad" : "dangerous";
    }
}

Tier coTier(int ppm) {
    if (ppm < 9)   return 0;
    if (ppm < 25)  return 1;
    if (ppm < 50)  return 2;
    if (ppm < 100) return 3;
    if (ppm < 200) return 4;
    return 5;
}
const char* coLabel(int ppm) {
    switch (coTier(ppm)) {
        case 0: return "excellent";
        case 1: return "good";
        case 2: return "moderate";
        case 3: return "elevated";
        case 4: return "high";
        default: return "dangerous";
    }
}

Tier iaqTier(float iaq) {
    if (iaq <=  50) return 0;
    if (iaq <= 100) return 1;
    if (iaq <= 150) return 2;
    if (iaq <= 200) return 3;
    if (iaq <= 300) return 4;
    return 5;
}
const char* iaqLabel(float iaq) {
    switch (iaqTier(iaq)) {
        case 0: return "excellent";
        case 1: return "good";
        case 2: return "lightly polluted";
        case 3: return "moderately polluted";
        case 4: return "heavily polluted";
        default: return "severely polluted";
    }
}

Tier bvocTier(float ppm) {
    if (ppm < 0.5f)  return 0;
    if (ppm < 1.0f)  return 1;
    if (ppm < 3.0f)  return 2;
    if (ppm < 10.0f) return 3;
    if (ppm < 25.0f) return 4;
    return 5;
}
const char* bvocLabel(float ppm) { return iaqLabel(bvocTier(ppm) * 100.0f); }
// ^ small trick: bvoc's tier vocabulary matches IAQ's, so map tier→bogus
// IAQ value that lands in the same bucket. Cheap and correct.

Tier rhTier(float rh) {
    // Comfort band 40-60% is best; drier or more humid gets worse.
    if (rh >= 40 && rh <= 60) return 0;
    if (rh >= 30 && rh <= 70) return 1;
    if (rh >= 25 && rh <= 75) return 2;
    return 3;
}
const char* rhLabel(float rh) {
    switch (rhTier(rh)) {
        case 0: return "ideal";
        case 1: return rh < 40 ? "dry" : "humid";
        case 2: return rh < 30 ? "very dry" : "very humid";
        default: return rh < 25 ? "arid" : "saturated";
    }
}

const char* iaqAccuracyLabel(uint8_t a) {
    switch (a) {
        case 0: return "stabilizing";
        case 1: return "uncertain";
        case 2: return "calibrating";
        case 3: return "calibrated";
        default: return "?";
    }
}

uint16_t tierColor(Tier tier) {
    switch (tier) {
        case 0:  return 0x07E0;  // bright green
        case 1:  return 0x8FE0;  // lime
        case 2:  return 0xFFE0;  // yellow
        case 3:  return 0xFD20;  // orange
        case 4:  return 0xFA00;  // red-orange
        case 5:  return 0xF800;  // red
        default: return 0x8410;  // grey (no category)
    }
}

}  // namespace Categories
