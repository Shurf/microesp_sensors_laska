#pragma once

#include <stdint.h>

// Air-quality category classification. Each metric has its own set of
// thresholds and label vocabulary. Both label (string) and tier (0=best,
// higher=worse; -1=no category) are provided; tier drives the display
// colour and the JSON category badge on the dashboard.
namespace Categories {

// 0=best, 5=worst; -1 = no category (e.g. raw temperature, pressure).
using Tier = int;

// --- Thresholds are calibrated against ---
//   CO2 : outdoor ambient ~420 ppm, occupied indoor 600-1000, drowsy >1400
//   CO  : WHO 8h guideline (~9 ppm), OSHA 8h TWA (50), symptoms (~100)
//   IAQ : Bosch's 0-500 scale, 50 = clean, 100 = neutral, 300+ = severe
//   VOC : BSEC bVOC ppm — clean indoor <0.5 ppm, spikes to tens with fumes
//   RH  : comfort band 40-60%, tolerable 30-70%

Tier co2Tier (uint16_t ppm);
Tier coTier  (int      ppm);
Tier iaqTier (float    iaq);
Tier bvocTier(float    ppm);
Tier rhTier  (float    rh);

const char* co2Label (uint16_t ppm);
const char* coLabel  (int      ppm);
const char* iaqLabel (float    iaq);
const char* bvocLabel(float    ppm);
const char* rhLabel  (float    rh);

// Text description of BSEC's IAQ accuracy field (0..3).
const char* iaqAccuracyLabel(uint8_t accuracy);

// RGB565 colour matched to a tier — bright green (0) → red (5), grey (-1).
uint16_t tierColor(Tier tier);

}  // namespace Categories
