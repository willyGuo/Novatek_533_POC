#ifndef ENHANCEMENT_AGC_AGC_FRAME_H
#define ENHANCEMENT_AGC_AGC_FRAME_H

#include "agc_weighted.h"

static inline int weighted_frame_layout_valid(const uint16_t *frame, size_t stride,
    uint32_t width, uint32_t height)
{
    return frame && width && height && stride >= (uint64_t)width * sizeof(*frame) &&
        !(stride & 1U) && height <= SIZE_MAX / stride;
}

#endif
