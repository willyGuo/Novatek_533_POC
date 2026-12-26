#ifndef ENHANCEMENT_NOISE_SPATIAL_NR_KERNEL_H
#define ENHANCEMENT_NOISE_SPATIAL_NR_KERNEL_H

#include "spatial_nr.h"
#include <stdint.h>

/* int13 spatial noise reduction, in Q4 before the display gain. Apply [1,N,1]/(N+2) down
 * columns, then across rows. N = 6/4/2 for Low/Medium/High. The two
 * directions round in opposite orders, including the fixed-point 1/6
 * approximation. Keep the history and the statistics plane untouched. */
static inline uint16_t spatial_nr_column_q4(unsigned above, unsigned center, unsigned below,
    unsigned level)
{
    if (level == SPATIAL_NR_MEDIUM) {
        int d = ((int)((above + below + 1U) >> 1) - (int)center) >> 1;
        return (uint16_t)((int)center + ((d * 43690 + 32768) >> 16));
    }
    unsigned mean = (((above + below) >> 1) + center + 1U) >> 1;
    return (uint16_t)(level == SPATIAL_NR_LOW ? (mean + center) >> 1 : mean);
}

static inline uint16_t spatial_nr_row_q4(unsigned left, unsigned center, unsigned right,
    unsigned level)
{
    if (level == SPATIAL_NR_MEDIUM) {
        int d = ((int)center - (int)((left + right) >> 1)) >> 1;
        return (uint16_t)((int)center - ((d * 43690 + 32768) >> 16));
    }
    unsigned mean = (((left + right + 1U) >> 1) + center) >> 1;
    return (uint16_t)(level == SPATIAL_NR_LOW ? (mean + center + 1U) >> 1 : mean);
}

#if defined(__ARM_NEON) || defined(__ARM_NEON__) || defined(__aarch64__)
#include <arm_neon.h>
static inline uint16x8_t spatial_nr_column_q4x8(const uint16_t *up, const uint16_t *mid,
    const uint16_t *down, unsigned level)
{
    uint16x8_t above = vld1q_u16(up), center = vld1q_u16(mid), below = vld1q_u16(down);
    if (level == SPATIAL_NR_MEDIUM) {
        int16x8_t d = vreinterpretq_s16_u16(vhsubq_u16(vrhaddq_u16(above, below), center));
        return vaddq_u16(center, vreinterpretq_u16_s16(vqrdmulhq_n_s16(d, 21845)));
    }
    uint16x8_t mean = vrhaddq_u16(vhaddq_u16(above, below), center);
    return level == SPATIAL_NR_LOW ? vhaddq_u16(mean, center) : mean;
}

static inline uint16x8_t spatial_nr_row_q4x8(uint16x8_t prev, uint16x8_t center,
    uint16x8_t next, unsigned level)
{
    uint16x8_t left = vextq_u16(prev, center, 7), right = vextq_u16(center, next, 1);
    if (level == SPATIAL_NR_MEDIUM) {
        int16x8_t d = vreinterpretq_s16_u16(vhsubq_u16(center, vhaddq_u16(left, right)));
        return vsubq_u16(center, vreinterpretq_u16_s16(vqrdmulhq_n_s16(d, 21845)));
    }
    uint16x8_t mean = vhaddq_u16(vrhaddq_u16(left, right), center);
    return level == SPATIAL_NR_LOW ? vrhaddq_u16(mean, center) : mean;
}
#endif

#endif
