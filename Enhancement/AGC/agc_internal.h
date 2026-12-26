#ifndef ENHANCEMENT_AGC_AGC_INTERNAL_H
#define ENHANCEMENT_AGC_AGC_INTERNAL_H

#include "agc_weighted.h"

#define WEIGHTED_RAW12_MAX_Q8 ((AGC_WEIGHTED_BINS - 1U) * 256U)

static inline uint32_t clamp_dn(uint32_t dn, uint32_t first, uint32_t last)
{
    return dn < first ? first : dn > last ? last : dn;
}

static inline uint32_t weighted_step_cap(const AGC_WEIGHTED_WORKSPACE *ws,
    unsigned i, uint32_t base)
{
    if (i > ws->split.high || i <= ws->split.low) return base;
    return i <= ws->split.median ? ws->split.cold_q8 : ws->split.warm_q8;
}

int weighted_history_matches(const AGC_WEIGHTED_PARAMS *a, const AGC_WEIGHTED_PARAMS *b);
void histogram_rank_dns(const uint32_t *histogram, unsigned first, const uint64_t *ranks,
    unsigned count, unsigned *dns);
void weighted_histogram(AGC_WEIGHTED_WORKSPACE *ws, const uint16_t *input, size_t stride,
    uint32_t width, uint32_t height);

#endif
