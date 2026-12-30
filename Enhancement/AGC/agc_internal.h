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
    unsigned mid = ws->split.median_q8 >> 8;
    if (i <= mid) return ws->split.cold_q8;
    return i == mid + 1U ? ws->split.boundary_q8 : ws->split.warm_q8;
}

int weighted_history_matches(const AGC_WEIGHTED_PARAMS *a, const AGC_WEIGHTED_PARAMS *b);
void histogram_rank_dns(const uint32_t *histogram, unsigned first, const uint64_t *ranks,
    unsigned count, unsigned *dns);

/* Only the Q3 conversion in preview packing guarantees a bounded RAW12 copy.
 * Raw correction planes may contain any UINT16, including after FFC. */
typedef enum {
    AGC_INPUT_U16,
    AGC_INPUT_Q3,
    AGC_INPUT_BOUNDED_U12
} AGC_INPUT_FORMAT;

typedef struct {
    const uint16_t *data;
    size_t stride;
    uint32_t width, height;
    AGC_INPUT_FORMAT format;
} AGC_FRAME_VIEW;

/* Internal callers validate layout and parameters before submitting the frame. */
void weighted_histogram(AGC_WEIGHTED_WORKSPACE *ws, const AGC_FRAME_VIEW *frame);
void weighted_lut_from_histogram(AGC_WEIGHTED_WORKSPACE *ws, const AGC_FRAME_VIEW *frame,
    const AGC_WEIGHTED_PARAMS *params);

#endif
