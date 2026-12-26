#ifndef ENHANCEMENT_PREVIEW_PREVIEW_PACK_H
#define ENHANCEMENT_PREVIEW_PREVIEW_PACK_H

#include "../AGC/agc_weighted.h"
#include "../Noise/temporal_nr.h"

int preview_pack_with_stats(const uint16_t *input, size_t stride, uint16_t *output,
    uint32_t width, uint32_t height, const AGC_WEIGHTED_TONE *tone,
    uint16_t *statistics, TEMPORAL_NR *nr, int input_q3);

#endif
