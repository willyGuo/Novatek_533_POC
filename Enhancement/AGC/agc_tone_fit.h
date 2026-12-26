#ifndef ENHANCEMENT_AGC_AGC_TONE_FIT_H
#define ENHANCEMENT_AGC_AGC_TONE_FIT_H

#include "agc_weighted.h"

AGC_WEIGHTED_TONE weighted_build_tone(const AGC_WEIGHTED_WORKSPACE *ws, const uint16_t *lut,
    uint64_t pixels);

#endif
