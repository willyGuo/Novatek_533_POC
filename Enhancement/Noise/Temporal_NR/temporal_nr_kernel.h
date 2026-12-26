#ifndef TEMPORAL_NR_KERNEL_H
#define TEMPORAL_NR_KERNEL_H

/* Inline both paths so preview packing and filtering share a single scan. */
#include "temporal_nr.h"
#include <stddef.h>
#include <stdlib.h>

/* Display-only Mode 4, with history in Q4 DN before tone offset/gain.
 * Between 1.5 and 5.5 DN, ramp the current weight up to 256/256. */
enum { NR_STILL = 24, NR_MOTION = 88 };

static inline uint16_t temporal_nr_q4(unsigned current, unsigned old, unsigned history_q8)
{
    int diff = (int)current - (int)old;
    unsigned delta = (unsigned)abs(diff);
    if (delta > NR_MOTION) delta = NR_MOTION;
    unsigned ramp = delta > NR_STILL ? delta - NR_STILL : 0;
    unsigned weight = (256U - history_q8) + ((history_q8 * ramp) >> 6);
    int residual = (int)(delta - ((delta * weight + 128U) >> 8));
    return (uint16_t)((int)current + (diff > 0 ? -residual : residual));
}

static inline uint16_t temporal_nr_apply_q4(const TEMPORAL_NR_FRAME *frame, size_t index,
    uint16_t pixel)
{
    if (!frame->history) return pixel;
    uint16_t *previous = frame->history + index;
    if (frame->valid) pixel = temporal_nr_q4(pixel, *previous, frame->history_q8);
    *previous = pixel;
    return pixel;
}

#if defined(__ARM_NEON) || defined(__ARM_NEON__) || defined(__aarch64__)
#include <arm_neon.h>
static inline __attribute__((always_inline)) uint16x8_t temporal_nr_q4x8(
    uint16x8_t current, uint16x8_t old, unsigned history_q8)
{
    /* Compute the residual from current. Clipping delta at 88 makes the
     * residual zero for motion and bounds the product to 88 * 256. */
    uint16x8_t delta = vminq_u16(vabdq_u16(current, old), vdupq_n_u16(NR_MOTION));
    uint16x8_t ramp = vqsubq_u16(delta, vdupq_n_u16(NR_STILL));
    uint16x8_t weight = vaddq_u16(vdupq_n_u16(256U - history_q8),
        vshrq_n_u16(vmulq_n_u16(ramp, (uint16_t)history_q8), 6));
    uint16x8_t residual = vsubq_u16(delta, vrshrq_n_u16(vmulq_u16(delta, weight), 8));
    return vbslq_u16(vcgtq_u16(current, old), vsubq_u16(current, residual),
        vaddq_u16(current, residual));
}

static inline __attribute__((always_inline)) uint16x8_t temporal_nr_apply_q4x8(
    const TEMPORAL_NR_FRAME *frame, size_t index, uint16x8_t pixels)
{
    if (!frame->history) return pixels;
    uint16_t *previous = frame->history + index;
    if (frame->valid) pixels = temporal_nr_q4x8(pixels, vld1q_u16(previous), frame->history_q8);
    vst1q_u16(previous, pixels);
    return pixels;
}
#endif

#endif
