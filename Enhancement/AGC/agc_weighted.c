/* Ported from Tiffany_thermal/agc_weighted.c; specialized for NT533 RAW12.
 * Fixed: 4096 native RAW12 bins, populated-bin redistribution, global mapping,
 * 90% LUT history.
 */
#include "agc_weighted.h"
#include "agc_mode.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <limits.h>
#include <pthread.h>
#if defined(__ARM_NEON) || defined(__ARM_NEON__) || defined(__aarch64__)
#include <arm_neon.h>
#define AGC_WEIGHTED_TONE_NEON 1
#endif
#ifdef __linux__
#include <unistd.h>
#endif
#define WEIGHTED_RAW12_MAX_Q8 ((AGC_WEIGHTED_BINS - 1U) * 256U)
static AGC_WEIGHTED_PARAMS g_params = AGC_WEIGHTED_DEFAULT_PARAMS;
static pthread_mutex_t g_params_lock = PTHREAD_MUTEX_INITIALIZER;
int agc_weighted_validate_params(const AGC_WEIGHTED_PARAMS *p) {
    return !p || p->hot_memory_enable > 1U || p->adaptive_gain_enable > 1U ||
        p->adaptive_min_tenths > p->adaptive_max_tenths || p->adaptive_max_tenths > 2550U ||
        p->clip_tenths > 1000 ||
        p->gain_limit_high_span_dn >= AGC_WEIGHTED_BINS ? -1 : 0;
}
void agc_weighted_get_params(AGC_WEIGHTED_PARAMS *p) {
    if (!p) return;
    pthread_mutex_lock(&g_params_lock); *p = g_params; pthread_mutex_unlock(&g_params_lock);
}
int agc_weighted_set_params(const AGC_WEIGHTED_PARAMS *p) {
    if (agc_weighted_validate_params(p)) return -1;
    pthread_mutex_lock(&g_params_lock); g_params = *p; pthread_mutex_unlock(&g_params_lock); return 0;
}
int agc_weighted_is_enabled(void) { return agc_mode_get() == AGC_MODE_WEIGHTED; }
static int weighted_history_matches(const AGC_WEIGHTED_PARAMS *a, const AGC_WEIGHTED_PARAMS *b) {
    if (a->hot_memory_enable != b->hot_memory_enable || a->clip_tenths != b->clip_tenths ||
        a->adaptive_gain_enable != b->adaptive_gain_enable)
        return 0;
    if (a->adaptive_gain_enable)
        return a->adaptive_min_tenths == b->adaptive_min_tenths &&
               a->adaptive_max_tenths == b->adaptive_max_tenths;
    if (a->gain_limit_tenths != b->gain_limit_tenths)
        return 0;
    /* High=0 disables limiting. A fixed High (span=0) ignores Low. */
    if (!a->gain_limit_tenths)
        return 1;
    return a->gain_limit_high_span_dn == b->gain_limit_high_span_dn &&
           (!a->gain_limit_high_span_dn || a->gain_limit_low_tenths == b->gain_limit_low_tenths);
}
void agc_weighted_state_reset(AGC_WEIGHTED_WORKSPACE *ws) {
    if (ws) {
        ws->temporal_valid = 0;
        ws->hot_count = 0;
        ws->hot_remaining_ms = 0;
    }
}
static uint64_t round_even_from_remainder(uint64_t q, uint64_t r, uint64_t d)
{
    return q + (r > d - r || (r == d - r && (q & 1U)));
}

static uint64_t round_even(uint64_t n, uint64_t d)
{
    return round_even_from_remainder(n / d, n % d, d);
}

enum { WEIGHTED_CDF_SHIFT = 52 };

static uint64_t weighted_cdf_scale(uint64_t total)
{
    return ((uint64_t)(AGC_WEIGHTED_BINS - 1U) << WEIGHTED_CDF_SHIFT) / total;
}

static uint16_t weighted_cdf_dn(uint64_t cumulative, uint64_t total, uint64_t scale)
{
    /* Each pixel contributes to at most two intervals. The fixed-point quotient is
     * at most one low, and cumulative * scale fits in 64 bits. */
    uint64_t q = (cumulative * scale) >> WEIGHTED_CDF_SHIFT;
    uint64_t r = cumulative * (AGC_WEIGHTED_BINS - 1U) - q * total;
    if (r >= total) {
        ++q;
        r -= total;
    }
    return (uint16_t)round_even_from_remainder(q, r, total);
}

/* Resolve sorted zero-based ranks with one cumulative histogram scan. */
static void histogram_rank_dns(const uint32_t *histogram, unsigned first, const uint64_t *ranks,
    unsigned count, unsigned *dns)
{
    uint64_t sum = 0;
    uint64_t rank = ranks[0];
    unsigned next = 0;
    for (unsigned dn = first; dn < AGC_WEIGHTED_BINS; ++dn) {
        sum += histogram[dn];
        while (sum > rank) {
            dns[next++] = dn;
            if (next == count) return;
            rank = ranks[next];
        }
    }
    for (; next < count; ++next)
        dns[next] = AGC_WEIGHTED_BINS - 1U;
}

enum { HOT_HOLD_MS = 3000, HOT_FADE_MS = 10000 };

/* Redistribute exactly target counts with cumulative rounding. Each
 * product is bounded by UINT32_MAX squared, even for a full histogram. */
static void weighted_rescale_bins(uint32_t *out, const uint32_t *in, unsigned n,
    uint64_t source, uint64_t target, int add)
{
    uint64_t carry = source / 2U;
    for (unsigned i = 0; i < n; ++i) {
        uint64_t value = in[i] * target + carry;
        out[i] = (add ? out[i] : 0U) + (uint32_t)(value / source);
        carry = value % source;
    }
}

/* Hold a real upper tail across brief occlusions. Replace missing mass
 * only: a returning source at a slightly different DN also cancels it. */
static const uint32_t *weighted_hot_memory(AGC_WEIGHTED_WORKSPACE *ws,
    unsigned first, unsigned last, uint64_t pixels, uint64_t now)
{
    const uint32_t *h = ws->histogram;
    const uint64_t ranks[] = {pixels / 4, pixels / 2, pixels * 3 / 4};
    unsigned q[3];
    histogram_rank_dns(h, first, ranks, 3, q);
    unsigned width = q[2] - q[0];
    ws->hot_remaining_ms = 0;
    if (first == last || pixels < 100) {
        ws->hot_count = 0;
        return h;
    }
    if (!ws->temporal_valid) ws->hot_count = 0;
    unsigned tolerance = ws->hot_count && ws->hot_width > 8 ? ws->hot_width : 8;
    if (ws->hot_count && (now < ws->hot_time_ms ||
        now - ws->hot_time_ms >= HOT_HOLD_MS + HOT_FADE_MS ||
        abs((int)q[1] - (int)ws->hot_median) > (int)tolerance ||
        abs((int)width - (int)ws->hot_width) > (int)tolerance)) {
        ws->hot_count = 0;
    }

    /* Estimate background width from the cool half, away from the hot tail.
     * Freeze this boundary while tracking so the source cannot move it. */
    unsigned gap = 3U * (q[1] - q[0]);
    unsigned start = ws->hot_count ? ws->hot_start : q[1] + (gap < 8 ? 8 : gap);
    if (start >= AGC_WEIGHTED_BINS || start <= first) {
        ws->hot_count = 0;
        return h;
    }
    uint64_t real = 0;
    for (unsigned i = start; i <= last; ++i) real += h[i];
    if (real * 100 > pixels * 15) {
        ws->hot_count = 0;
        return h;
    }
    uint64_t age = ws->hot_count ? now - ws->hot_time_ms : 0;
    uint64_t target = ws->hot_count;
    if (age > HOT_HOLD_MS)
        target = target * (HOT_HOLD_MS + HOT_FADE_MS - age) / HOT_FADE_MS;
    if (real >= target) {
        if (real * 100 >= pixels) {
            memcpy(ws->hot_reference, h, sizeof(ws->hot_reference));
            ws->hot_count = (uint32_t)real;
            ws->hot_start = start;
            ws->hot_time_ms = now;
            ws->hot_median = q[1];
            ws->hot_width = width;
        }
        return h;
    }

    ws->hot_remaining_ms = age <= HOT_HOLD_MS ? HOT_FADE_MS :
        (uint32_t)(HOT_HOLD_MS + HOT_FADE_MS - age);

    /* Scale only the real background. Distribute missing hot counts over
     * deficits of the stored shape, never on top of an already full bin. */
    uint64_t deficit = 0;
    for (unsigned i = start; i < AGC_WEIGHTED_BINS; ++i) {
        uint32_t ref = ws->hot_reference[i];
        ws->scratch[i] = ref > h[i] ? ref - h[i] : 0;
        deficit += ws->scratch[i];
        ws->effective[i] = h[i];
    }
    weighted_rescale_bins(ws->effective, h, start, pixels - real, pixels - target, 0);
    weighted_rescale_bins(ws->effective + start, ws->scratch + start,
        AGC_WEIGHTED_BINS - start, deficit, target - real, 1);
    return ws->effective;
}

/* Taking a percentile directly on the fading tail would abruptly drop
 * P99 when its mass crosses 1%. Fade the reference value itself instead. */
static uint32_t weighted_hot_fade(const AGC_WEIGHTED_WORKSPACE *ws,
    uint32_t reference, uint32_t live)
{
    return (uint32_t)round_even((uint64_t)reference * ws->hot_remaining_ms +
        (uint64_t)live * (HOT_FADE_MS - ws->hot_remaining_ms), HOT_FADE_MS);
}

static void weighted_build_lut(uint16_t *lut, uint32_t *scratch,
    const AGC_WEIGHTED_PARAMS *p, const uint32_t *histogram, uint64_t pixels,
    uint32_t first, uint32_t last, uint32_t unique)
{
    uint32_t i;
    uint64_t processed_pixels = pixels;
    const uint32_t *counts = histogram;

    /* Every native DN addresses one LUT entry, including gaps between peaks. */
    if (first == last) {
        memset(lut, 0, AGC_WEIGHTED_BINS * sizeof(*lut));
        return;
    }
    memset(lut, 0, (first + 1U) * sizeof(*lut));
    for (i = last + 1U; i < AGC_WEIGHTED_BINS; ++i)
        lut[i] = AGC_WEIGHTED_BINS - 1U;

    if (p->clip_tenths) {
        uint64_t cap64 = round_even(pixels * p->clip_tenths, (uint64_t)unique * 10U);
        uint32_t cap = cap64 > pixels ? (uint32_t)pixels : (uint32_t)cap64;
        uint32_t excess = 0, available = 0;
        counts = scratch;
        if (!cap) cap = 1;
        for (i = first; i <= last; i++) {
            uint32_t original = histogram[i];
            uint32_t retained = original < cap ? original : cap;
            scratch[i] = retained;
            excess += original - retained;
            available += original != 0 && retained < cap;
        }
        processed_pixels -= excess;
        uint64_t capacity = (uint64_t)unique * cap - processed_pixels;
        if (excess > capacity) excess = (uint32_t)capacity;
        processed_pixels += excess;
        /* Count bins with room during clipping and remove them as they
         * fill. Each pass assigns at least one count if excess remains.
         * Counts and redistributed pixels fit in the validated UINT32 total. */
        while (excess) {
            uint32_t at = 0, stride = 0, stride_rem = 0, next = 0, error = 0, added = 0;
            uint32_t batch = excess / available, remainder = excess % available;
            if (remainder) {
                stride = available / remainder;
                stride_rem = available % remainder;
            } else {
                next = available;
            }
            for (i = first; i <= last; i++) if (histogram[i] && scratch[i] < cap) {
                uint32_t room = cap - scratch[i];
                uint32_t inc = batch;
                if (at == next) {
                    ++inc;
                    /* Advance floor(k * available / remainder) without per-bin division. */
                    next += stride;
                    error += stride_rem;
                    if (error >= remainder) { next++; error -= remainder; }
                }
                if (inc > room) inc = room;
                scratch[i] += inc;
                added += inc;
                available -= inc == room;
                at++;
            }
            excess -= added;
        }
    }
    /* Endpoints occur once, interior counts twice. */
    uint64_t total = 2U * processed_pixels - counts[first] - counts[last], cumulative = 0;
    const uint64_t scale = weighted_cdf_scale(total);
    for (i = first; i < last; i++) {
        uint64_t weight = (uint64_t)counts[i] + counts[i + 1];
        cumulative += weight;
        lut[i + 1] = weight ? weighted_cdf_dn(cumulative, total, scale) : lut[i];
    }
}

static uint32_t clamp_dn(uint32_t dn, uint32_t first, uint32_t last)
{
    return dn < first ? first : dn > last ? last : dn;
}

static uint32_t weighted_gain_limit_q8(const uint32_t *histogram,
    uint32_t first, uint32_t last, uint64_t pixels, const AGC_WEIGHTED_PARAMS *p)
{
    const uint32_t gain_span = p->gain_limit_high_span_dn;
    uint64_t gain = p->gain_limit_tenths;
    uint64_t divisor = 2550U;
    if (gain_span) {
        uint32_t low = first, high = last;
        uint64_t tail = pixels / 100U, count = 0;
        if (tail == 0U) tail = 1U;
        while (low < last && (count += histogram[low]) < tail) ++low;
        count = 0;
        while (high > low && (count += histogram[high]) < tail) --high;
        uint32_t span = high - low;
        /* Convert the interpolated limit directly to Q8 to retain fractional gain steps. */
        if (span < gain_span) {
            gain = (uint64_t)p->gain_limit_low_tenths * (gain_span - span) + gain * span;
            divisor *= gain_span;
        }
    }
    /* A single LUT step can span at most the full output range. Clamp the
     * effective limit after interpolation and before multiplying into Q8. */
    if (gain >= divisor) return WEIGHTED_RAW12_MAX_Q8;
    return (uint32_t)round_even(gain * WEIGHTED_RAW12_MAX_Q8, divisor);
}

static void weighted_histogram(AGC_WEIGHTED_WORKSPACE *ws, const uint16_t *input, size_t stride,
    uint32_t width, uint32_t height)
{
    uint32_t *histogram = ws->histogram;
    uint32_t *alternate = ws->scratch;
    /* Neighboring pixels often hit the same bin. Independent counters let
     * their increments overlap, and the builder reuses this scratch plane. */
    memset(histogram, 0, sizeof(ws->histogram));
    memset(alternate, 0, sizeof(ws->scratch));
    const uint32_t paired_width = width & ~1U;
    for (uint32_t y = 0; y < height; ++y) {
        const uint16_t *row = (const uint16_t *)((const uint8_t *)input + y * stride);
        for (uint32_t x = 0; x < paired_width; x += 2U) {
            ++histogram[clamp_dn(row[x], 0, AGC_WEIGHTED_BINS - 1U)];
            ++alternate[clamp_dn(row[x + 1U], 0, AGC_WEIGHTED_BINS - 1U)];
        }
        if (paired_width != width)
            ++histogram[clamp_dn(row[paired_width], 0, AGC_WEIGHTED_BINS - 1U)];
    }
    for (unsigned bin = 0; bin < AGC_WEIGHTED_BINS; ++bin)
        histogram[bin] += alternate[bin];
}

static int weighted_frame_layout_valid(const uint16_t *frame, size_t stride,
    uint32_t width, uint32_t height)
{
    return frame && width && height && stride >= (uint64_t)width * sizeof(*frame) &&
        !(stride & 1U) && height <= SIZE_MAX / stride;
}


/* Step i covers (i-1,i]. Use only valid taps at the RAW12 boundaries.
 * 4095*256/2550 = 34944/85 converts tenths Gray to RAW12 Q8. Cancelling
 * the factor 30 keeps even 2550*5*UINT32_MAX*34944 inside uint64_t. */
static uint32_t adaptive_limit_q8(const uint32_t *hist, unsigned i, uint64_t pixels,
    uint32_t unique, const AGC_WEIGHTED_PARAMS *p)
{
    unsigned left = i >= 2U ? i - 2U : 0;
    unsigned right = i + 2U < AGC_WEIGHTED_BINS ? i + 2U : AGC_WEIGHTED_BINS - 1U;
    uint64_t sum = 0;
    for (unsigned j = left; j <= right; ++j) sum += hist[j];
    uint64_t denominator = pixels * (right - left + 1U);
    uint64_t density = sum * unique;
    if (density > denominator) density = denominator;
    uint64_t gain = p->adaptive_min_tenths * density +
        p->adaptive_max_tenths * (denominator - density);
    return (uint32_t)round_even(gain * 34944U, denominator * 85U);
}

/* The spare histogram plane is free after clipping. Keep its per-step caps
 * until tone fitting finishes. The native histogram and temporal history
 * remain unmodified. */
static void weighted_adaptive_lut(AGC_WEIGHTED_WORKSPACE *ws, uint64_t pixels,
    uint32_t first, uint32_t unique, const AGC_WEIGHTED_PARAMS *p)
{
    /* Adaptive caps and redistribution share (P1, P99.9]. Count from each
     * end as before, retaining at least one sample for small frames. */
    const uint64_t low_tail = pixels >= 100U ? pixels / 100U : 1U;
    const uint64_t high_tail = pixels >= 1000U ? pixels / 1000U : 1U;
    const uint64_t ranks[] = {low_tail - 1U, pixels - high_tail};
    unsigned bounds[2];
    histogram_rank_dns(ws->histogram, first, ranks, 2, bounds);
    if (p->hot_memory_enable && ws->hot_remaining_ms) {
        unsigned reference[2];
        histogram_rank_dns(ws->hot_reference, 0, ranks, 2, reference);
        for (unsigned i = 0; i < 2; ++i)
            bounds[i] = weighted_hot_fade(ws, reference[i], bounds[i]);
    }
    const unsigned low = bounds[0], high = bounds[1];
    const uint32_t minimum = (uint32_t)round_even(p->adaptive_min_tenths * 34944ULL, 85U);
    const uint32_t *curve = ws->previous_lut_q8;
    uint32_t *caps = ws->scratch;
    caps[0] = minimum;
    uint64_t capacity = 0, excess = 0;
    for (unsigned i = 1; i < AGC_WEIGHTED_BINS; ++i) {
        int inside = i > low && i <= high;
        uint32_t cap = inside ? adaptive_limit_q8(ws->histogram, i, pixels, unique, p) : minimum;
        caps[i] = cap;
        uint32_t step = curve[i] - curve[i - 1U];
        if (step > cap) excess += step - cap;
        else if (inside) capacity += cap - step;
    }

    uint64_t budget = excess < capacity ? excess : capacity;
    /* Carry the division remainder across bins. The final remainder is zero,
     * so all budget is spent and no step can exceed its integer Q8 capacity.
     * budget <= 4095*256 and each product is below 2^40. */
    uint64_t remainder = 0;
    uint32_t output = 0;
    ws->lut[0] = 0;
    for (unsigned i = 1; i < AGC_WEIGHTED_BINS; ++i) {
        uint32_t step = curve[i] - curve[i - 1U];
        if (step > caps[i]) step = caps[i];
        if (budget && i > low && i <= high && step < caps[i]) {
            uint64_t numerator = budget * (caps[i] - step) + remainder;
            step += (uint32_t)(numerator / capacity);
            remainder = numerator % capacity;
        }
        output += step;
        ws->lut[i] = (uint16_t)((output + 128U) >> 8);
    }
}

int agc_weighted_build_lut_u12(const uint16_t *input, size_t input_stride,
    uint32_t width, uint32_t height, AGC_WEIGHTED_WORKSPACE *ws, const AGC_WEIGHTED_PARAMS *p)
{
    uint32_t i, first = 0, last = AGC_WEIGHTED_BINS - 1U;
    uint64_t pixels = (uint64_t)width * height;
    if (!ws || !weighted_frame_layout_valid(input, input_stride, width, height) ||
        pixels > UINT32_MAX || agc_weighted_validate_params(p))
        return -1;
    if (ws->last_width != width || ws->last_height != height ||
        !weighted_history_matches(&ws->last_params, p))
        agc_weighted_state_reset(ws);
    weighted_histogram(ws, input, input_stride, width, height);

    /* The validated, nonempty frame always contributes to at least one bin. */
    while (!ws->histogram[first]) ++first;
    while (!ws->histogram[last]) --last;
    uint32_t unique = 0;
    if (p->clip_tenths || p->adaptive_gain_enable)
        for (i = first; i <= last; ++i) unique += ws->histogram[i] != 0;
    const unsigned native_first = first;
    uint32_t limit_q8 = !p->adaptive_gain_enable && p->gain_limit_tenths
        ? weighted_gain_limit_q8(ws->histogram, first, last, pixels, p) : WEIGHTED_RAW12_MAX_Q8;
    const uint32_t *mapping = ws->histogram;
    uint32_t map_unique = unique;
    if (p->hot_memory_enable) {
        struct timespec ts;
        if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0)
            mapping = weighted_hot_memory(ws, first, last, pixels,
                (uint64_t)ts.tv_sec * 1000U + ts.tv_nsec / 1000000U);
        else
            agc_weighted_state_reset(ws);
        if (mapping != ws->histogram) {
            while (!mapping[first]) ++first;
            last = AGC_WEIGHTED_BINS - 1U;
            while (!mapping[last]) --last;
            map_unique = 0;
            for (i = first; i <= last; ++i) map_unique += mapping[i] != 0;
        }
    }
    if (mapping != ws->histogram && !p->adaptive_gain_enable &&
        p->gain_limit_tenths && p->gain_limit_high_span_dn) {
        uint32_t held = weighted_gain_limit_q8(ws->hot_reference, 0,
            AGC_WEIGHTED_BINS - 1U, pixels, p);
        limit_q8 = weighted_hot_fade(ws, held, limit_q8);
    }
    weighted_build_lut(ws->lut, ws->scratch, p, mapping, pixels, first, last, map_unique);

    /* Keep the smoothed Q8 curve in history before limiting its slope.
     * Accumulate the capped steps from black without shifting the output. */
    uint32_t previous = 0, limited = 0;
    for (i = 0; i < AGC_WEIGHTED_BINS; ++i) {
        uint32_t value = ws->lut[i] * 256U;
        if (ws->temporal_valid)
            value = (value * 10U + ws->previous_lut_q8[i] * 90U + 50U) / 100U;
        ws->previous_lut_q8[i] = value;
        if (p->adaptive_gain_enable) continue;
        uint32_t step = value - previous;
        previous = value;
        limited += step < limit_q8 ? step : limit_q8;
        ws->lut[i] = (uint16_t)((limited + 128U) >> 8);
    }
    ws->adaptive_caps_valid = p->adaptive_gain_enable;
    if (ws->adaptive_caps_valid) weighted_adaptive_lut(ws, pixels, native_first, unique, p);
    ws->tone_slope_limit_q8 = limit_q8;
    ws->last_params = *p;
    ws->last_width = width;
    ws->last_height = height;
    ws->temporal_valid = 1;
    return 0;
}

int agc_weighted_apply_lut_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS])
{
    if (!lut ||
        !weighted_frame_layout_valid(input, input_stride, width, height) ||
        !weighted_frame_layout_valid(output, output_stride, width, height) ||
        (input == output && input_stride != output_stride))
        return -1;
    for (uint32_t y = 0; y < height; y++) {
        const uint16_t *in = (const uint16_t *)((const uint8_t *)input + y * input_stride);
        uint16_t *out = (uint16_t *)((uint8_t *)output + y * output_stride);
        for (uint32_t x = 0; x < width; x++) {
            uint16_t pixel = in[x];
            out[x] = lut[pixel > 4095U ? 4095U : pixel];
        }
    }
    return 0;
}

/* Specialize the pixel loop for its two callers. The ordinary path has
 * no job-copy pointer arithmetic or branch inside the loop. */
static inline __attribute__((always_inline)) int weighted_prepare_tone_u12(const uint16_t *input,
    size_t input_stride, uint16_t *output, uint32_t width, uint32_t height,
    const AGC_WEIGHTED_TONE *tone, uint16_t *job_input, int copy_job)
{
    if (!output || !tone || tone->input_offset_dn > 4095U || tone->input_gain_shift > 11U ||
        !weighted_frame_layout_valid(input, input_stride, width, height) ||
        (input == output && input_stride != width * sizeof(*output)))
        return -1;

    const unsigned shift = 4U + tone->input_gain_shift;
    const uint16_t offset = tone->input_offset_dn;
    const uint16_t limit = AGC_WEIGHTED_BINS - 1U;
    /* The mapping is monotone, so combine the RAW12 input cap with the
     * packed output cap by evaluating the mapping at the largest RAW12 DN. */
    const uint32_t at_raw12_max = (uint32_t)(limit - offset) << shift;
    const uint16_t packed_limit = at_raw12_max > (4095U << 4) ? 4095U << 4 : at_raw12_max;
#ifdef AGC_WEIGHTED_TONE_NEON
    const uint16x8_t offsets = vdupq_n_u16(offset);
    const uint16x8_t packed_limits = vdupq_n_u16(packed_limit);
    const int16x8_t shifts = vdupq_n_s16((int16_t)shift);
#endif
    for (uint32_t y = 0; y < height; ++y) {
        const uint16_t *row = (const uint16_t *)((const uint8_t *)input + y * input_stride);
        size_t row_index = (size_t)y * width;
        uint16_t *dst = output + row_index;
        uint16_t *job_row = copy_job ? job_input + row_index : NULL;
        uint32_t x = 0;
#ifdef AGC_WEIGHTED_TONE_NEON
        for (; width - x >= 8U; x += 8U) {
            uint16x8_t pixels = vld1q_u16(row + x);
            if (copy_job) vst1q_u16(job_row + x, pixels);
            pixels = vqsubq_u16(pixels, offsets);
            vst1q_u16(dst + x, vminq_u16(vqshlq_u16(pixels, shifts), packed_limits));
        }
#endif
        for (; x < width; ++x) {
            uint16_t pixel = row[x];
            if (copy_job) job_row[x] = pixel;
            uint32_t dn = pixel > offset ? pixel - offset : 0;
            uint32_t packed = dn << shift;
            dst[x] = (uint16_t)(packed > packed_limit ? packed_limit : packed);
        }
    }
    return 0;
}

int agc_weighted_prepare_tone_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, uint32_t width, uint32_t height, const AGC_WEIGHTED_TONE *tone)
{
    return weighted_prepare_tone_u12(input, input_stride, output, width, height, tone, NULL, 0);
}

/* At DN 2048 both SDK tables share a knot. Treat 4096 as the endpoint
 * coordinate, with the final valid RAW12 DN supplying its value. */
static unsigned weighted_tone_knot(unsigned index)
{
    const unsigned split = AGC_WEIGHTED_TONE_LEFT_NUM - 1U;
    return index < split ? index * 32U : 2048U + (index - split) * 128U;
}

static unsigned weighted_tone_segment(unsigned dn, double *fraction)
{
    if (dn < 2048U) {
        *fraction = (dn & 31U) * (1.0 / 32.0);
        return dn / 32U;
    }
    *fraction = (dn & 127U) * (1.0 / 128.0);
    return AGC_WEIGHTED_TONE_LEFT_NUM - 1U + (dn - 2048U) / 128U;
}

/* Leave headroom while a background result is reused. The offset/gain and
 * fitted ISP nodes are published together and require per-frame IQ apply. */
static void weighted_tone_normalization(AGC_WEIGHTED_TONE *tone, unsigned first, unsigned last)
{
    if (first == last) return;
    unsigned margin = (last - first) / 16U;
    if (margin < 4U) margin = 4U;
    unsigned offset = (first > margin ? first - margin : 0U) & ~3U;
    unsigned upper = last + margin;
    if (upper > 4095U) upper = 4095U;
    unsigned shift = 0;
    while (shift < 11U && ((upper - offset) << (shift + 1U)) <= 4095U)
        ++shift;
    if (shift) {
        tone->input_offset_dn = (uint16_t)offset;
        tone->input_gain_shift = (uint16_t)shift;
    }
}

static unsigned weighted_tone_input(unsigned dn, const AGC_WEIGHTED_TONE *tone)
{
    unsigned normalized = dn > tone->input_offset_dn ?
        (dn - tone->input_offset_dn) << tone->input_gain_shift : 0U;
    return normalized > 4095U ? 4095U : normalized;
}

static double weighted_tone_sample(const uint16_t *lut,
    unsigned x, unsigned offset, double raw_per_input_dn)
{
    double raw = offset + x * raw_per_input_dn;
    if (raw >= 4095.0) return lut[4095];
    unsigned low = (unsigned)raw;
    return lut[low] + (lut[low + 1U] - (double)lut[low]) * (raw - low);
}

static void weighted_tone_sample_nodes(const uint16_t *lut, AGC_WEIGHTED_TONE *tone)
{
    const double raw_per_input_dn = 1.0 / (1U << tone->input_gain_shift);
    for (unsigned i = 0; i < AGC_WEIGHTED_TONE_NODES; ++i)
        tone->nodes[i] = (uint16_t)lround(weighted_tone_sample(lut, weighted_tone_knot(i),
            tone->input_offset_dn, raw_per_input_dn));
}


/* Integrate each raw step over the normalized knot interval. Positions
 * are in units of 1/scale DN, so fractional boundaries need no rounding.
 * The ISP interpolates with a single slope, so also cap the segment
 * by its tightest local slope. This protects partially dense transitions. */
static unsigned adaptive_node_budget(const AGC_WEIGHTED_WORKSPACE *ws,
    const AGC_WEIGHTED_TONE *tone, unsigned index)
{
    unsigned scale = 1U << tone->input_gain_shift;
    unsigned begin = weighted_tone_knot(index - 1U), end = weighted_tone_knot(index);
    uint64_t total = 0;
    uint32_t tightest = WEIGHTED_RAW12_MAX_Q8;
    for (unsigned x = begin; x < end;) {
        unsigned dn = tone->input_offset_dn + x / scale + 1U;
        if (dn >= AGC_WEIGHTED_BINS) break;
        unsigned next = (x / scale + 1U) * scale;
        if (next > end) next = end;
        total += (uint64_t)(next - x) * ws->scratch[dn];
        if (ws->scratch[dn] < tightest) tightest = ws->scratch[dn];
        x = next;
    }
    uint64_t local_limit = (uint64_t)(end - begin) * tightest;
    if (total > local_limit) total = local_limit;
    return (unsigned)(total / (scale * 256U));
}

/* Apply the same integer bounds before scoring either sampling grid and
 * after rounding the fitted curve, including the zero-cost fast path. */
static void weighted_bound_nodes(const AGC_WEIGHTED_WORKSPACE *ws, AGC_WEIGHTED_TONE *tone)
{
    if (!ws->adaptive_caps_valid) return;
    for (unsigned i = 1; i < AGC_WEIGHTED_TONE_NODES; ++i) {
        unsigned low = tone->nodes[i - 1U];
        unsigned high = low + adaptive_node_budget(ws, tone, i);
        tone->nodes[i] = (uint16_t)clamp_dn(tone->nodes[i], low, high);
    }
}

static double weighted_tone_cost(const AGC_WEIGHTED_WORKSPACE *ws, const uint16_t *lut,
    const AGC_WEIGHTED_TONE *tone, unsigned first, unsigned last,
    const unsigned anchors[2], uint64_t pixels)
{
    double cost = 0;
    for (unsigned dn = first; dn <= last; ++dn) {
        double weight = ws->histogram[dn];
        if (dn == anchors[0] || dn == anchors[1])
            weight += pixels * 0.25;
        if (!weight) continue;
        unsigned input = weighted_tone_input(dn, tone);
        double fraction;
        unsigned segment = weighted_tone_segment(input, &fraction);
        double mapped = tone->nodes[segment] + (tone->nodes[segment + 1U] - tone->nodes[segment]) *
            fraction;
        double error = lut[dn] - mapped;
        cost += weight * error * error;
    }
    return cost;
}

static void weighted_fit_tone(const AGC_WEIGHTED_WORKSPACE *ws, const uint16_t *lut,
    AGC_WEIGHTED_TONE *tone, unsigned first, unsigned last,
    const unsigned anchors[2], uint64_t pixels)
{
    /* Each sample touches two neighboring knots. P1/P99 receive extra weight
     * so sparse black/white regions also influence the constrained fit. */
    double diagonal[AGC_WEIGHTED_TONE_NODES], rhs[AGC_WEIGHTED_TONE_NODES];
    double adjacent[AGC_WEIGHTED_TONE_NODES - 1U] = {0};
    double maximum_step[AGC_WEIGHTED_TONE_NODES - 1U];
    double values[AGC_WEIGHTED_TONE_NODES];
    const double prior = fmax(1.0, pixels / 65536.0);
    const double raw_per_input_dn = 1.0 / (1U << tone->input_gain_shift);
    const double q8_to_input_slope = raw_per_input_dn / 256.0;
    const unsigned max_dn = AGC_WEIGHTED_BINS - 1U;
    for (unsigned i = 0; i < AGC_WEIGHTED_TONE_NODES; ++i) {
        double sampled = weighted_tone_sample(lut, weighted_tone_knot(i),
            tone->input_offset_dn, raw_per_input_dn);
        diagonal[i] = prior;
        rhs[i] = prior * sampled;
        values[i] = sampled;
        if (i) {
            unsigned span = weighted_tone_knot(i) - weighted_tone_knot(i - 1U);
            maximum_step[i - 1U] = ws->adaptive_caps_valid
                ? adaptive_node_budget(ws, tone, i)
                : fmin(max_dn, span * (double)ws->tone_slope_limit_q8 * q8_to_input_slope);
            values[i] = fmin(values[i - 1U] + maximum_step[i - 1U],
                fmax(values[i - 1U], values[i]));
        }
    }
    for (unsigned dn = first; dn <= last; ++dn) {
        double weight = ws->histogram[dn];
        if (dn == anchors[0] || dn == anchors[1])
            weight += pixels * 0.25;
        if (!weight) continue;
        unsigned input = weighted_tone_input(dn, tone);
        double b;
        unsigned i = weighted_tone_segment(input, &b);
        double a = 1.0 - b;
        diagonal[i] += weight * a * a;
        diagonal[i + 1U] += weight * b * b;
        adjacent[i] += weight * a * b;
        rhs[i] += weight * a * lut[dn];
        rhs[i + 1U] += weight * b * lut[dn];
    }

    /* Diagonal and adjacent entries are exact multiples of 1/65536.
     * Even with UINT32_MAX pixels their scaled sum fits in 53 bits.
     * Exclude the edges that cross a block boundary before the search. */
    double curvature_starts[AGC_WEIGHTED_TONE_NODES];
    double curvature_ends[AGC_WEIGHTED_TONE_NODES];
    double curvature_prefix = 0;
    for (unsigned i = 0; i < AGC_WEIGHTED_TONE_NODES; ++i) {
        curvature_starts[i] = curvature_prefix;
        curvature_prefix += diagonal[i];
        curvature_ends[i] = curvature_prefix;
        if (i + 1U < AGC_WEIGHTED_TONE_NODES) curvature_prefix += 2.0 * adjacent[i];
    }

    /* Move a contiguous knot block together. This can release flat or
     * gain-limited blocks that individual knot updates would leave stuck.
     * Every move preserves monotonicity, Gain Limit, and the 12-bit bounds.
     * A best move at or below stop_gain ends the search, so blocks only
     * need to beat it; every bound below can skip them from the first pair. */
    const double stop_gain = pixels * 0.01;
    for (unsigned iteration = 0; iteration < 128U; ++iteration) {
        double gradient_sum[AGC_WEIGHTED_TONE_NODES + 1U] = {0};
        /* A block's bounds come from its first knot (0 and the left
         * neighbor) and its last knot (4095 and the right neighbor). Build
         * both halves once per iteration; infinite sentinels mark no neighbor. */
        double first_lower[AGC_WEIGHTED_TONE_NODES], first_upper[AGC_WEIGHTED_TONE_NODES];
        double last_lower[AGC_WEIGHTED_TONE_NODES], last_upper[AGC_WEIGHTED_TONE_NODES];
        for (unsigned i = 0; i < AGC_WEIGHTED_TONE_NODES; ++i) {
            double gradient = rhs[i] - diagonal[i] * values[i];
            if (i) gradient -= adjacent[i - 1U] * values[i - 1U];
            if (i + 1U < AGC_WEIGHTED_TONE_NODES)
                gradient -= adjacent[i] * values[i + 1U];
            gradient_sum[i + 1U] = gradient_sum[i] + gradient;

            double lower = -values[i], upper = INFINITY;
            if (i) {
                double bound = values[i - 1U] - values[i];
                if (bound > lower) lower = bound;
                upper = values[i - 1U] + maximum_step[i - 1U] - values[i];
            }
            first_lower[i] = lower;
            first_upper[i] = upper;
            lower = -INFINITY;
            upper = max_dn - values[i];
            if (i + 1U < AGC_WEIGHTED_TONE_NODES) {
                lower = values[i + 1U] - maximum_step[i] - values[i];
                double bound = values[i + 1U] - values[i];
                if (bound < upper) upper = bound;
            }
            last_lower[i] = lower;
            last_upper[i] = upper;
        }

        /* For each first knot, bound the gradients of all possible blocks
         * starting there using the remaining prefix sums. */
        double min_gradient[AGC_WEIGHTED_TONE_NODES], max_gradient[AGC_WEIGHTED_TONE_NODES];
        double least = gradient_sum[AGC_WEIGHTED_TONE_NODES], greatest = least;
        for (unsigned j = AGC_WEIGHTED_TONE_NODES; j > 0; --j) {
            double gradient = gradient_sum[j];
            if (gradient < least) least = gradient;
            if (gradient > greatest) greatest = gradient;
            min_gradient[j - 1U] = least;
            max_gradient[j - 1U] = greatest;
        }

        double best_gain = stop_gain, best_delta = 0;
        /* No step gains more than gradient^2 / (2 * curvature). The 1e-9
         * margin exceeds the rounding error of both sides, so a block skipped
         * before its division could never have been selected. */
        double quadratic_limit = 2.0 * (1.0 - 1e-9) * best_gain;
        unsigned best_first = 0, best_last = 0;
        for (unsigned i = 0; i < AGC_WEIGHTED_TONE_NODES; ++i) {
            const double block_lower = first_lower[i], block_upper = first_upper[i];
            const double curvature_start = curvature_starts[i];
            const double gradient_start = gradient_sum[i];
            /* A block can only gain by moving with its gradient. Use the
             * first knot's bounds and the RAW12 limit to bound either move. */
            const double upward = block_upper < max_dn ? block_upper : max_dn;
            const double positive_gradient = max_gradient[i] - gradient_start;
            const double negative_gradient = min_gradient[i] - gradient_start;
            if ((positive_gradient <= 0.0 || upward <= 0.0 ||
                    positive_gradient * upward <= best_gain) &&
                (negative_gradient >= 0.0 || block_lower >= 0.0 ||
                    negative_gradient * block_lower <= best_gain))
                continue;

            for (unsigned j = i; j < AGC_WEIGHTED_TONE_NODES; ++j) {
                /* Bounds and steps are never NaN (positive prior, finite RAW12
                 * input), so comparisons match fmin/fmax for every move that
                 * can win; a zero step has zero gain and is never selected. */
                double lower = last_lower[j] > block_lower ? last_lower[j] : block_lower;
                double upper = last_upper[j] < block_upper ? last_upper[j] : block_upper;
                if (upper <= lower) continue;
                double gradient = gradient_sum[j + 1U] - gradient_start;
                /* Positive curvature makes the linear gain at the
                 * admissible endpoint an upper bound on any winning step. */
                double endpoint = gradient > 0.0 ? upper : lower;
                if (gradient * endpoint <= best_gain) continue;
                double curvature = curvature_ends[j] - curvature_start;
                if (gradient * gradient <= curvature * quadratic_limit) continue;
                double delta = gradient / curvature;
                if (delta < lower) delta = lower;
                if (delta > upper) delta = upper;
                double gain = delta * (gradient - 0.5 * curvature * delta);
                if (gain > best_gain) {
                    best_gain = gain;
                    quadratic_limit = 2.0 * (1.0 - 1e-9) * gain;
                    best_delta = delta;
                    best_first = i;
                    best_last = j;
                }
            }
        }
        if (best_gain <= stop_gain) break;
        for (unsigned i = best_first; i <= best_last; ++i)
            values[i] += best_delta;
    }
    for (unsigned i = 0; i < AGC_WEIGHTED_TONE_NODES; ++i)
        tone->nodes[i] = (uint16_t)lround(fmin(max_dn, fmax(0.0, values[i])));
}

static AGC_WEIGHTED_TONE weighted_fit_grid(const AGC_WEIGHTED_WORKSPACE *ws, const uint16_t *lut,
    AGC_WEIGHTED_TONE sampled, unsigned first, unsigned last, const unsigned anchors[2],
    uint64_t pixels, double *cost)
{
    weighted_tone_sample_nodes(lut, &sampled);
    weighted_bound_nodes(ws, &sampled);

    double sampled_cost = weighted_tone_cost(ws, lut, &sampled, first, last, anchors, pixels);
    /* Compare the full-range grid with half its gain, which places more of
     * the observed data in the denser left-hand ISP grid. */
    if (sampled.input_gain_shift && sampled_cost > 0.0) {
        AGC_WEIGHTED_TONE dense = sampled;
        --dense.input_gain_shift;
        weighted_tone_sample_nodes(lut, &dense);
        weighted_bound_nodes(ws, &dense);
        double dense_cost = weighted_tone_cost(ws, lut, &dense, first, last, anchors, pixels);
        if (dense_cost < sampled_cost) {
            sampled = dense;
            sampled_cost = dense_cost;
        }
    }
    *cost = sampled_cost;
    if (sampled_cost == 0.0) return sampled;
    AGC_WEIGHTED_TONE fitted = sampled;
    weighted_fit_tone(ws, lut, &fitted, first, last, anchors, pixels);
    weighted_bound_nodes(ws, &fitted);
    double fitted_cost = weighted_tone_cost(ws, lut, &fitted, first, last, anchors, pixels);
    if (fitted_cost >= sampled_cost) return sampled;
    *cost = fitted_cost;
    return fitted;
}

static AGC_WEIGHTED_TONE weighted_build_tone(const AGC_WEIGHTED_WORKSPACE *ws, const uint16_t *lut,
    uint64_t pixels)
{
    AGC_WEIGHTED_TONE sampled = {0};
    uint64_t tail = pixels / 100U;
    if (!tail) tail = 1U;
    const uint64_t ranks[] = {0, tail - 1U, pixels - tail, pixels - 1U};
    unsigned dns[4];
    histogram_rank_dns(ws->histogram, 0, ranks, 4, dns);
    unsigned first = dns[0], last = dns[3];
    const unsigned *anchors = &dns[1];
    weighted_tone_normalization(&sampled, first, last);
    double cost;
    AGC_WEIGHTED_TONE best = weighted_fit_grid(ws, lut, sampled, first, last, anchors, pixels, &cost);
    /* A remote outlier may force both dense peaks into one ISP segment.
     * Try the anchor range as well, scoring even the clipped tails against
     * the native histogram. Keep the original grid on ties. */
    if (ws->adaptive_caps_valid && cost > 0.0 && anchors[0] < anchors[1]) {
        AGC_WEIGHTED_TONE central = {0};
        weighted_tone_normalization(&central, anchors[0], anchors[1]);
        if (central.input_gain_shift > sampled.input_gain_shift) {
            double central_cost;
            central = weighted_fit_grid(ws, lut, central, first, last, anchors, pixels, &central_cost);
            if (central_cost < cost) best = central;
        }
    }
    return best;
}

typedef enum {
    AGC_LUT_IDLE,
    AGC_LUT_CALCULATING,
    /* Completed jobs start here. */
    AGC_LUT_ERROR,
    AGC_LUT_TONE_READY
} AGC_LUT_STATE;

typedef union {
    AGC_WEIGHTED_PARAMS weighted;
    AGC_HISTOGRAM_P1_P99_PARAMS histogram;
} AGC_LUT_PARAMS;

struct AGC_WEIGHTED_WORKER {
    pthread_t thread;
    pthread_mutex_t lock;
    pthread_cond_t ready;
    uint32_t width, height;

    /* RAW thread only. */
    int active_valid;
    AGC_MODE previous_mode;
    AGC_LUT_PARAMS previous_params;
    unsigned generation;

    /* Shared under lock. One job may be pending or running at a time. */
    int stop;
    AGC_LUT_STATE job_state;
    unsigned job_generation;
    AGC_MODE job_mode;
    AGC_LUT_PARAMS job_params;
    const uint16_t *job_input;
    /* The RAW thread swaps slots under the lock. The worker writes only
     * the inactive slot and cannot change the LUT the current frame uses. */
    unsigned active_slot;
    AGC_WEIGHTED_LUT results[2];

    /* Private copy for temporary VCAP maps and capture requests. */
    AGC_WEIGHTED_WORKSPACE workspace;
    AGC_HISTOGRAM_P1_P99_STATE histogram_state;
    uint16_t input[];
};

static void *weighted_worker_run(void *arg)
{
    AGC_WEIGHTED_WORKER *worker = arg;
#ifdef __linux__
    (void)nice(5);
#endif
    unsigned history_generation = 0;
    const size_t row_bytes = worker->width * sizeof(uint16_t);

    pthread_mutex_lock(&worker->lock);
    while (!worker->stop) {
        if (worker->job_state != AGC_LUT_CALCULATING) {
            pthread_cond_wait(&worker->ready, &worker->lock);
            continue;
        }
        unsigned generation = worker->job_generation;
        AGC_MODE mode = worker->job_mode;
        /* RAW cannot overwrite these settings while the job is calculating. */
        const AGC_WEIGHTED_PARAMS *params = &worker->job_params.weighted;
        const AGC_HISTOGRAM_P1_P99_PARAMS *histogram_params = &worker->job_params.histogram;
        const int histogram_job = mode == AGC_MODE_HISTOGRAM_P1_P99;
        AGC_WEIGHTED_LUT *published = &worker->results[worker->active_slot ^ 1U];
        pthread_mutex_unlock(&worker->lock);

        if (generation != history_generation) {
            agc_weighted_state_reset(&worker->workspace);
            agc_histogram_p1_p99_state_reset(&worker->histogram_state);
            history_generation = generation;
        }
        uint64_t pixels = (uint64_t)worker->width * worker->height;
        AGC_WEIGHTED_WORKSPACE *ws = &worker->workspace;
        int result;
        if (histogram_job) {
            uint16_t low, high;
            weighted_histogram(ws, worker->job_input, row_bytes, worker->width, worker->height);
            result = agc_histogram_p1_p99_build_lut(ws->histogram, ws->scratch, pixels,
                histogram_params, &worker->histogram_state, &low, &high);
            if (result >= 0) {
                unsigned span = AGC_WEIGHTED_BINS - 1U;
                if (result == AGC_HISTOGRAM_P1_P99_STATUS_MIN_SPAN)
                    span = histogram_params->minimum_span_dn;
                else if (result == AGC_HISTOGRAM_P1_P99_STATUS_OK)
                    span = (unsigned)high - low;
                ws->adaptive_caps_valid = 0;
                ws->tone_slope_limit_q8 = WEIGHTED_RAW12_MAX_Q8 / span;
            }
        } else {
            result = agc_weighted_build_lut_u12(worker->job_input, row_bytes,
                worker->width, worker->height, ws, params);
        }
        if (result >= 0) {
            if (histogram_job) {
                const int flat = result == AGC_HISTOGRAM_P1_P99_STATUS_FLAT_RANGE;
                for (unsigned i = 0; i < AGC_WEIGHTED_BINS; ++i)
                    published->points[i] = flat ? (uint16_t)i : (uint16_t)ws->scratch[i];
            } else {
                memcpy(published->points, ws->lut, sizeof(published->points));
            }
            published->tone = weighted_build_tone(ws, published->points, pixels);
        }
        pthread_mutex_lock(&worker->lock);
        worker->job_state = result < 0 ? AGC_LUT_ERROR : AGC_LUT_TONE_READY;
    }
    pthread_mutex_unlock(&worker->lock);
    return NULL;
}

AGC_WEIGHTED_WORKER *agc_weighted_worker_start(uint32_t width, uint32_t height)
{
    const uint64_t pixels = (uint64_t)width * height;
    if (!pixels || pixels > UINT32_MAX ||
        pixels > (SIZE_MAX - sizeof(AGC_WEIGHTED_WORKER)) / sizeof(uint16_t))
        return NULL;
    AGC_WEIGHTED_WORKER *worker = calloc(1, sizeof(*worker) + (size_t)pixels * sizeof(uint16_t));
    if (!worker) return NULL;
    worker->width = width;
    worker->height = height;
    if (pthread_mutex_init(&worker->lock, NULL) != 0)
        goto free_worker;
    if (pthread_cond_init(&worker->ready, NULL) != 0)
        goto destroy_lock;
    if (pthread_create(&worker->thread, NULL, weighted_worker_run, worker) == 0)
        return worker;
    pthread_cond_destroy(&worker->ready);
destroy_lock:
    pthread_mutex_destroy(&worker->lock);
free_worker:
    free(worker);
    return NULL;
}

void agc_weighted_worker_stop(AGC_WEIGHTED_WORKER *worker)
{
    if (!worker) return;
    pthread_mutex_lock(&worker->lock);
    worker->stop = 1;
    pthread_cond_signal(&worker->ready);
    pthread_mutex_unlock(&worker->lock);
    pthread_join(worker->thread, NULL);
    pthread_cond_destroy(&worker->ready);
    pthread_mutex_destroy(&worker->lock);
    free(worker);
}

void agc_weighted_worker_reset(AGC_WEIGHTED_WORKER *worker)
{
    if (!worker) return;
    ++worker->generation;
}

void agc_lut_worker_clear(AGC_WEIGHTED_WORKER *worker)
{
    if (!worker) return;
    worker->active_valid = 0;
    agc_weighted_worker_reset(worker);
}

int agc_lut_worker_update_frame(AGC_WEIGHTED_WORKER *worker, const uint16_t *input,
    size_t stride, const AGC_WEIGHTED_PARAMS *params, const AGC_HISTOGRAM_P1_P99_PARAMS *histogram_params,
    const AGC_WEIGHTED_LUT **lut, AGC_ISP_PREVIEW *preview)
{
    if (preview) {
        preview->ready = 0;
        preview->borrowed = 0;
    }
    if (!worker || !lut || !weighted_frame_layout_valid(input, stride, worker->width, worker->height) ||
        (params ? agc_weighted_validate_params(params) : agc_histogram_p1_p99_validate_params(histogram_params)))
        return -1;

    AGC_MODE mode = params ? AGC_MODE_WEIGHTED : AGC_MODE_HISTOGRAM_P1_P99;
    int mode_changed = worker->previous_mode != mode;
    if (mode_changed)
        worker->active_valid = 0;
    int history_matches = !mode_changed &&
        (params ? weighted_history_matches(&worker->previous_params.weighted, params) :
        agc_histogram_p1_p99_history_matches(&worker->previous_params.histogram, histogram_params));
    if (!history_matches) {
        agc_weighted_worker_reset(worker);
        worker->previous_mode = mode;
        if (params)
            worker->previous_params.weighted = *params;
        else
            worker->previous_params.histogram = *histogram_params;
    }
    int status = 0;
    int locked = pthread_mutex_trylock(&worker->lock) == 0;
    if (locked && worker->job_state >= AGC_LUT_ERROR) {
        AGC_LUT_STATE completed = worker->job_state;
        worker->job_state = AGC_LUT_IDLE;
        if (worker->job_generation == worker->generation) {
            if (completed == AGC_LUT_ERROR) {
                status = -1;
            } else {
                uint64_t revision = worker->results[worker->active_slot].revision + 1U;
                worker->active_slot ^= 1U;
                worker->results[worker->active_slot].revision = revision;
                worker->active_valid = 1;
            }
        }
    }
    *lut = worker->active_valid ? &worker->results[worker->active_slot] : NULL;
    if (locked) {
        /* Keep one job in flight. Busy frames reuse the last usable LUT. */
        if (status == 0 && worker->job_state == AGC_LUT_IDLE) {
            worker->job_input = worker->input;
            if (preview && preview->lend_input && stride == worker->width * sizeof(*input)) {
                /* The caller applies the current LUT after we release this lock.
                 * Both threads only read the completed DMA plane. */
                worker->job_input = input;
                preview->borrowed = 1;
            } else if (preview && preview->pixels && *lut) {
                /* Write this frame's RAWALL input in the job-copy pass. */
                status = weighted_prepare_tone_u12(input, stride, preview->pixels,
                    worker->width, worker->height, &(*lut)->tone, worker->input, 1);
                preview->ready = status == 0;
            } else {
                size_t row_bytes = worker->width * sizeof(*input);
                if (stride == row_bytes) {
                    memcpy(worker->input, input, row_bytes * worker->height);
                } else {
                    for (uint32_t y = 0; y < worker->height; ++y)
                        memcpy(worker->input + (size_t)y * worker->width,
                            (const uint8_t *)input + y * stride, row_bytes);
                }
            }
            if (status == 0) {
                worker->job_mode = mode;
                if (params)
                    worker->job_params.weighted = *params;
                else
                    worker->job_params.histogram = *histogram_params;
                worker->job_generation = worker->generation;
                worker->job_state = AGC_LUT_CALCULATING;
                pthread_cond_signal(&worker->ready);
            }
        }
        pthread_mutex_unlock(&worker->lock);
    }
    return status;
}
