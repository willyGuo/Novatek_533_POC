/* Ported from Tiffany_thermal/agc_weighted.c; specialized for NT533 RAW12.
 * Fixed: 1024 grouped bins, populated-bin redistribution, global mapping,
 * neutral Bright Weight, 90% LUT/gain history, 64-DN minimum span protection.
 * Local contrast supports Fast Optimize only. Gamma remains separate.
 */
#include "agc_weighted.h"
#include "agc_mode.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <limits.h>
#include <pthread.h>
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#define WEIGHTED_FAST_NEON 1
#else
#define WEIGHTED_FAST_NEON 0
#endif
#define WEIGHTED_RAW12_MAX_Q8 ((AGC_WEIGHTED_BINS - 1U) * 256U)
#define WEIGHTED_MID_GRAY_Q8 ((AGC_WEIGHTED_BINS / 2U) * 256U)
static AGC_WEIGHTED_PARAMS g_params = AGC_WEIGHTED_DEFAULT_PARAMS;
static pthread_mutex_t g_params_lock = PTHREAD_MUTEX_INITIALIZER;
void agc_weighted_default_params(AGC_WEIGHTED_PARAMS *p) {
    static const AGC_WEIGHTED_PARAMS defaults = AGC_WEIGHTED_DEFAULT_PARAMS;
    if (p) *p = defaults;
}
int agc_weighted_validate_params(const AGC_WEIGHTED_PARAMS *p) {
    return !p || p->clip_tenths > 1000 || p->gain_limit_tenths > 40 ||
        p->gain_limit_low_tenths > 40 || p->gain_limit_high_span_dn >= AGC_WEIGHTED_BINS ||
        p->fast_optimize_enable > 1 || p->fast_optimize_strength_percent > 200 ||
        p->band_weight_tenths < 10 || p->band_weight_tenths > 40 ||
        p->band_high_percentile > 100 || p->band_low_percentile >= p->band_high_percentile ? -1 : 0;
}
void agc_weighted_get_params(AGC_WEIGHTED_PARAMS *p) {
    if (!p) return;
    pthread_mutex_lock(&g_params_lock); *p = g_params; pthread_mutex_unlock(&g_params_lock);
}
int agc_weighted_set_params(const AGC_WEIGHTED_PARAMS *p) {
    if (agc_weighted_validate_params(p)) return -1;
    pthread_mutex_lock(&g_params_lock); g_params = *p; pthread_mutex_unlock(&g_params_lock); return 0;
}
int agc_weighted_is_enabled(void) { return agc_mode_get() == AGC_MODE_WEIGHTED_CPU; }
static int weighted_history_matches(const AGC_WEIGHTED_PARAMS *a, const AGC_WEIGHTED_PARAMS *b) {
    return a->clip_tenths == b->clip_tenths && a->gain_limit_tenths == b->gain_limit_tenths &&
        a->gain_limit_low_tenths == b->gain_limit_low_tenths &&
        a->gain_limit_high_span_dn == b->gain_limit_high_span_dn &&
        a->fast_optimize_enable == b->fast_optimize_enable &&
        a->fast_optimize_strength_percent == b->fast_optimize_strength_percent &&
        a->band_weight_tenths == b->band_weight_tenths &&
        a->band_low_percentile == b->band_low_percentile &&
        a->band_high_percentile == b->band_high_percentile;
}
void agc_weighted_state_reset(AGC_WEIGHTED_WORKSPACE *ws) {
    if (ws) { ws->temporal_valid = 0; ws->gain_offset_valid = 0; }
}
void agc_weighted_workspace_release(AGC_WEIGHTED_WORKSPACE *ws) {
    if (!ws) return;
    free(ws->local_buffer); ws->local_buffer = NULL; ws->local_capacity_pixels = 0;
    agc_weighted_state_reset(ws);
}
static int output_weighted(const uint16_t *, size_t, uint16_t *, size_t,
    uint32_t, uint32_t, AGC_WEIGHTED_WORKSPACE *);


static uint64_t round_even(uint64_t n, uint64_t d)
{
    uint64_t q = n / d, r = n % d;
    return q + (r > d - r || (r == d - r && (q & 1U)));
}

static uint32_t order_dn(const uint32_t *h, uint64_t index)
{
    uint32_t i; uint64_t sum = 0;
    for (i = 0; i < AGC_WEIGHTED_BINS; i++) {
        sum += h[i];
        if (sum > index) return i;
    }
    return AGC_WEIGHTED_BINS - 1;
}

static double histogram_percentile(const uint32_t *h, uint64_t pixels,
    uint32_t numerator, uint32_t denominator)
{
    uint64_t rank = (pixels - 1U) * numerator, index = rank / denominator;
    uint32_t rem = (uint32_t)(rank % denominator), low = order_dn(h, index);
    uint32_t high = order_dn(h, index + (rem != 0));
    return low + (high - low) * (rem / (double)denominator);
}

typedef struct { double center, span; } FAST_LOCAL_STATS;

static FAST_LOCAL_STATS fast_optimize_stats(const uint32_t *native, const uint32_t *grouped,
    uint64_t pixels, uint32_t first, uint32_t last)
{
    uint64_t rank1 = pixels - 1U, rank99 = 99U * rank1;
    uint64_t ranks[] = {rank1 / 100U, (rank1 + 99U) / 100U,
                        rank99 / 100U, (rank99 + 99U) / 100U};
    uint32_t levels[4], position = 0, bin, step = grouped ? 4U : 1U;
    const uint32_t *counts = grouped ? grouped : native;
    uint64_t total = 0;
    double p1, p99;

    if (first == last) return (FAST_LOCAL_STATS){first, 8.0};
    if (pixels <= 2U) {
        /* With two samples the rank pairs overlap and are not sorted. */
        p1 = histogram_percentile(native, pixels, 1, 100);
        p99 = histogram_percentile(native, pixels, 99, 100);
    } else {
        for (bin = first / step; bin <= last / step && position < 4U; bin++) {
            uint64_t next = total + counts[bin];
            uint32_t dn;
            /* Resolve only the grouped bins that contain percentile ranks. */
            for (dn = bin * step; dn < (bin + 1U) * step &&
                    position < 4U && ranks[position] < next; dn++) {
                total += native[dn];
                while (position < 4U && ranks[position] < total)
                    levels[position++] = dn;
            }
            total = next;
        }
        p1 = levels[0] + (levels[1] - levels[0]) * ((rank1 % 100U) / 100.0);
        p99 = levels[2] + (levels[3] - levels[2]) * ((rank99 % 100U) / 100.0);
    }
    return (FAST_LOCAL_STATS){0.5 * (p1 + p99), fmax(8.0, p99 - p1)};
}

/* Fixed-width histogram centers are 4 DN apart. Use doubled coordinates to
 * preserve the half-DN midpoint and taper in over 8 RAW12 DN at each edge. */
static uint32_t weighted_band_factor_q8(uint32_t bin, uint32_t low, uint32_t high, uint32_t boost_q8)
{
    uint32_t midpoint = 8U * bin + 7U, distance;
    low *= 2U;
    high *= 2U;
    if (midpoint < low || midpoint > high) return 256U;
    distance = midpoint - low;
    if (high - midpoint < distance) distance = high - midpoint;
    if (distance > 16U) distance = 16U;
    return 256U + (boost_q8 * distance + 8U) / 16U;
}

static int weighted_build_lut(uint16_t *lut, uint32_t *scratch,
    const AGC_WEIGHTED_PARAMS *p, const uint32_t *histogram, uint64_t pixels,
    uint32_t first, uint32_t last, uint32_t unique, uint32_t bins, uint32_t max_output,
    uint32_t band_low_dn, uint32_t band_high_dn)
{
    uint32_t i;
    uint64_t processed_pixels = pixels;
    const uint32_t *counts = histogram;

    memset(lut, 0, bins * sizeof(lut[0]));
    if (unique <= 1) return 0; /* Unsmoothed constant mapping is zero. */
    if (p->clip_tenths) {
        uint64_t cap64 = round_even(pixels * p->clip_tenths, (uint64_t)unique * 10U);
        uint32_t cap = cap64 > pixels ? (uint32_t)pixels : (uint32_t)cap64;
        uint64_t excess = 0, capacity = 0;
        counts = scratch;
        if (!cap) cap = 1;
        for (i = first; i <= last; i++) {
            uint32_t original = histogram[i];
            uint32_t retained = original < cap ? original : cap;
            scratch[i] = retained;
            excess += original - retained;
            if (1 && original) capacity += cap - retained;
        }
        processed_pixels -= excess;
        if (1) {
            if (excess > capacity) excess = capacity;
            while (excess) {
                uint32_t available = 0, at = 0;
                uint32_t remainder, stride = 0, stride_rem = 0, next = 0, error = 0;
                uint64_t batch, added = 0;
                for (i = first; i <= last; i++) available += histogram[i] != 0 && scratch[i] < cap;
                if (!available) break;
                batch = excess / available; remainder = (uint32_t)(excess % available);
                if (remainder) {
                    stride = available / remainder;
                    stride_rem = available % remainder;
                } else {
                    next = available;
                }
                for (i = first; i <= last; i++) if (histogram[i] && scratch[i] < cap) {
                    uint64_t inc = batch, room = cap - scratch[i];
                    if (inc > room) inc = room;
                    if (at == next) {
                        if (inc < room) inc++;
                        /* Advance floor(k * available / remainder) without per-bin division. */
                        next += stride;
                        error += stride_rem;
                        if (error >= remainder) { next++; error -= remainder; }
                    }
                    scratch[i] += (uint32_t)inc; added += inc; at++;
                }
                if (!added) return -1;
                excess -= added;
                processed_pixels += added;
            }
        }
    }
    if (!processed_pixels) return 0;

    if (band_high_dn > band_low_dn && p->band_weight_tenths > 10U) {
        uint64_t total = 0, cumulative = 0;
        uint32_t boost_q8 = (uint32_t)round_even((p->band_weight_tenths - 10U) * 256U, 10U);
        /* Sum the actual, tapered interval weights before normalizing the CDF. */
        for (i = first; i < last; i++) {
            uint64_t weight = (uint64_t)counts[i] + counts[i + 1];
            total += weight * weighted_band_factor_q8(i, band_low_dn, band_high_dn, boost_q8);
        }
        for (i = first; i < last; i++) {
            uint64_t weight = (uint64_t)counts[i] + counts[i + 1];
            cumulative += weight * weighted_band_factor_q8(i, band_low_dn, band_high_dn, boost_q8);
            lut[i + 1] = weight ? (uint16_t)round_even(cumulative * max_output, total) : lut[i];
        }
    } else {
        /* Endpoints occur once, interior counts twice. */
        uint64_t total = 2U * processed_pixels - counts[first] - counts[last], cumulative = 0;
        for (i = first; i < last; i++) {
            uint64_t weight = (uint64_t)counts[i] + counts[i + 1];
            cumulative += weight;
            /* Preserve half-up rounding in the initial Y8 mode and ties-to-even in RAW12. */
            lut[i + 1] = !weight ? lut[i] : (uint16_t)(max_output == UINT8_MAX ?
                (cumulative * max_output + total / 2U) / total :
                round_even(cumulative * max_output, total));
        }

    }
    for (i = last + 1; i < bins; i++) lut[i] = (uint16_t)max_output;
    return 0;
}

uint32_t agc_weighted_limit_q8(uint32_t *lut, const uint32_t *histogram,
    uint32_t bins, uint32_t limit_q8, uint64_t pixels)
{
    uint32_t i, previous = lut[0], limited = 0;
    uint64_t difference_sum = (uint64_t)histogram[0] * previous;
    lut[0] = 0;
    for (i = 1; i < bins; ++i) {
        uint32_t current = lut[i];
        uint32_t step = current - previous;
        previous = current;
        if (step > limit_q8) step = limit_q8;
        limited += step;
        lut[i] = limited;
        difference_sum += (uint64_t)histogram[i] * (current - limited);
    }
    return (uint32_t)((difference_sum + pixels / 2U) / pixels);
}

static void weighted_interpolate(uint16_t *lut, uint32_t left_pos, uint32_t right_pos,
    uint32_t left, uint32_t right)
{
    uint32_t dn = (left_pos + 1U) / 2U, last = right_pos / 2U;
    uint32_t span = right_pos - left_pos, delta = right - left;
    uint32_t start = delta * (2U * dn - left_pos);
    uint32_t step = 2U * delta;
    uint32_t q = left + start / span, remainder = start % span;
    uint32_t step_q = step / span, step_remainder = step % span;
    for (; dn <= last; dn++) {
        lut[dn] = (uint16_t)(q + (2U * remainder > span ||
            (2U * remainder == span && (q & 1U))));
        q += step_q;
        remainder += step_remainder;
        if (remainder >= span) {
            ++q;
            remainder -= span;
        }
    }
}

static int weighted_build_grouped_lut(AGC_WEIGHTED_WORKSPACE *ws,
    const AGC_WEIGHTED_PARAMS *p, uint64_t pixels, uint32_t min_dn, uint32_t max_dn,
    int fill_tails, FAST_LOCAL_STATS *fast_stats)
{
    enum { shift = 2, width = 1 << shift };
    uint32_t first = min_dn >> shift, last = max_dn >> shift, unique = 0, i;

    if (fast_stats && first == last)
        *fast_stats = fast_optimize_stats(ws->histogram, NULL, pixels, min_dn, max_dn);
    if (min_dn == max_dn) {
        if (fill_tails) memset(ws->lut, 0, sizeof(ws->lut));
        else ws->lut[min_dn] = 0;
        return 0;
    }
    if (first == last) {
        weighted_interpolate(ws->lut, 2U * min_dn, 2U * max_dn, 0, 4095U);
    } else {
        /* The builder clips into scratch[0..1023]. Reuse the following
         * entries for the grouped histogram; Smooth will replace both. */
        uint32_t *histogram = ws->scratch + AGC_WEIGHTED_GROUPED_BINS;
        memset(histogram, 0, AGC_WEIGHTED_GROUPED_BINS * sizeof(histogram[0]));
        for (i = min_dn; i <= max_dn; i++) histogram[i >> shift] += ws->histogram[i];
        for (i = first; i <= last; i++) unique += histogram[i] != 0;
        if (fast_stats)
            *fast_stats = fast_optimize_stats(ws->histogram, histogram, pixels, min_dn, max_dn);
        uint32_t band_low_dn = 0, band_high_dn = 0;
        if (p->band_weight_tenths > 10U) {
            band_low_dn = (uint32_t)nearbyint(histogram_percentile(ws->histogram, pixels, p->band_low_percentile, 100));
            band_high_dn = (uint32_t)nearbyint(histogram_percentile(ws->histogram, pixels, p->band_high_percentile, 100));
        }
        if (weighted_build_lut(ws->lut, ws->scratch, p, histogram, pixels, first, last,
                unique, AGC_WEIGHTED_GROUPED_BINS, AGC_WEIGHTED_BINS - 1U,
                band_low_dn, band_high_dn)) return -1;

        /* Expand in descending bin order, before native-DN writes can
         * overwrite the coarse knots still needed at smaller indices. */
        for (i = last; i > first; i--) {
            uint32_t left = i - 1U;
            uint32_t left_pos = left == first ? 2U * min_dn : 2U * width * left + width - 1U;
            uint32_t right_pos = i == last ? 2U * max_dn : 2U * width * i + width - 1U;
            weighted_interpolate(ws->lut, left_pos, right_pos, ws->lut[left], ws->lut[i]);
        }
    }
    if (fill_tails) {
        memset(ws->lut, 0, min_dn * sizeof(ws->lut[0]));
        for (i = max_dn + 1U; i < AGC_WEIGHTED_BINS; i++) ws->lut[i] = 4095U;
    }
    return 0;
}

static uint32_t local_reflect(int64_t position, uint32_t length)
{
    int64_t period;
    if (length <= 1U) return 0;
    /* Our caller offsets fit in int64_t and never reach INT64_MIN. */
    if (position < 0) position = -position;
    if (position < length) return (uint32_t)position;
    period = 2 * (int64_t)length - 2;
    if (position >= period) position %= period;
    return (uint32_t)(position < length ? position : period - position);
}

static inline __attribute__((always_inline)) void local_box_sweep(
    const float *src, float *dst, float *temporary,
    const float *second_src, float *second_dst, float *second_temporary,
    uint32_t width, uint32_t height, int radius, int paired)
{
    enum { columns = 64, max_window = 49 };
    const uint32_t r = (uint32_t)radius;
    const double inverse = 1.0 / (2 * radius + 1);
    const uint32_t interior_end = width > r + 1U ? width - r - 1U : 0U;
    uint32_t first_cols[max_window];
    size_t first_rows[max_window];
    uint32_t x, y, start;
    int k;
    for (k = -radius; k <= radius; k++) {
        first_cols[k + radius] = local_reflect(k, width);
        first_rows[k + radius] = (size_t)local_reflect(k, height) * width;
    }
    for (y = 0; y < height; y++) {
        const float *row = src + (size_t)y * width;
        float *out = temporary + (size_t)y * width;
        const float *second_row = paired ? second_src + (size_t)y * width : NULL;
        float *second_out = paired ? second_temporary + (size_t)y * width : NULL;
        double sum = 0, second_sum = 0;
        for (k = 0; k <= 2 * radius; k++) {
            sum += row[first_cols[k]];
            if (paired) second_sum += second_row[first_cols[k]];
        }
        for (x = 0; x < r && x < width - 1U; x++) {
            uint32_t add = local_reflect((int64_t)x + radius + 1, width);
            uint32_t remove = local_reflect((int64_t)x - radius, width);
            out[x] = (float)(sum * inverse);
            sum += (double)row[add] - row[remove];
            if (paired) {
                second_out[x] = (float)(second_sum * inverse);
                second_sum += (double)second_row[add] - second_row[remove];
            }
        }
        for (; x < interior_end; x++) {
            out[x] = (float)(sum * inverse);
            sum += (double)row[x + radius + 1] - row[x - radius];
            if (paired) {
                second_out[x] = (float)(second_sum * inverse);
                second_sum += (double)second_row[x + radius + 1] - second_row[x - radius];
            }
        }
        for (; x < width - 1U; x++) {
            uint32_t add = local_reflect((int64_t)x + radius + 1, width);
            out[x] = (float)(sum * inverse);
            sum += (double)row[add] - row[x - radius];
            if (paired) {
                second_out[x] = (float)(second_sum * inverse);
                second_sum += (double)second_row[add] - second_row[x - radius];
            }
        }
        out[x] = (float)(sum * inverse);
        if (paired) second_out[x] = (float)(second_sum * inverse);
    }
    /* Walk contiguous row segments with one running sum per column. The
     * strip bounds only scratch usage; windows still span the whole image. */
    for (start = 0; start < width; ) {
        double sums[columns] = {0}, second_sums[columns];
        uint32_t n = width - start < columns ? width - start : columns;
        if (paired) memset(second_sums, 0, n * sizeof(second_sums[0]));
        for (k = 0; k <= 2 * radius; k++) {
            size_t offset = first_rows[k] + start;
            const float *row = temporary + offset;
            const float *second_row = paired ? second_temporary + offset : NULL;
            for (x = 0; x < n; x++) {
                sums[x] += row[x];
                if (paired) second_sums[x] += second_row[x];
            }
        }
        for (x = 0; x < n; x++) {
            dst[start + x] = (float)(sums[x] * inverse);
            if (paired) second_dst[start + x] = (float)(second_sums[x] * inverse);
        }
        for (y = 1; y < height; y++) {
            size_t add_offset = (size_t)local_reflect((int64_t)y + radius, height) * width + start;
            size_t sub_offset = (size_t)local_reflect((int64_t)y - radius - 1, height) * width + start;
            size_t out_offset = (size_t)y * width + start;
            const float *add = temporary + add_offset, *sub = temporary + sub_offset;
            float *out = dst + out_offset;
            const float *second_add = paired ? second_temporary + add_offset : NULL;
            const float *second_sub = paired ? second_temporary + sub_offset : NULL;
            float *second_out = paired ? second_dst + out_offset : NULL;
            for (x = 0; x < n; x++) {
                sums[x] += (double)add[x] - sub[x];
                out[x] = (float)(sums[x] * inverse);
                if (paired) {
                    second_sums[x] += (double)second_add[x] - second_sub[x];
                    second_out[x] = (float)(second_sums[x] * inverse);
                }
            }
        }
        start += n;
    }
}

static void local_fast_box_pair(float *a, float *b, float *tmp_a, float *tmp_b,
    uint32_t width, uint32_t height, int radius)
{
    local_box_sweep(a, a, tmp_a, b, b, tmp_b, width, height, radius, 1);
}

static int local_prepare(AGC_WEIGHTED_WORKSPACE *ws, size_t count)
{
    float *next;
    if (ws->local_buffer && ws->local_capacity_pixels >= count) return 0;
    if (count > SIZE_MAX / (4U * sizeof(float))) return -1;
    next = (float *)realloc(ws->local_buffer, count * 4U * sizeof(float));
    if (!next) return -1;
    ws->local_buffer = next;
    ws->local_capacity_pixels = count;
    return 0;
}

static double brightness_curve(double gray)
{
    static const double x[] = {0,12,28,60,90,130,170,200,255};
    static const double y[] = {0,22,48,89,115,143,170,200,255};
    unsigned int i;
    gray = 5.0 + 206.0 * gray / 255.0;
    for (i = 1; i < sizeof(x) / sizeof(x[0]); i++)
        if (gray <= x[i]) return y[i-1] + (y[i]-y[i-1]) * (gray-x[i-1]) / (x[i]-x[i-1]);
    return y[sizeof(y) / sizeof(y[0]) - 1];
}

static uint16_t brightness_lut[AGC_WEIGHTED_BINS];
static pthread_once_t brightness_once = PTHREAD_ONCE_INIT;

static void init_brightness_lut(void)
{
    uint32_t i;
    for (i = 0; i < AGC_WEIGHTED_BINS; i++)
        brightness_lut[i] = (uint16_t)floor(brightness_curve(i * (255.0 / 4095.0)) *
            (4095.0 / 255.0) + 0.5);
}

static uint32_t local_grid_size(uint32_t length) { return length / 4U + (length % 4U != 0); }

static float local_grid_position(uint32_t pixel, uint32_t length, uint32_t *lo, uint32_t *hi)
{
    uint32_t right = pixel / 4U + (pixel % 4U >= 2U);
    *lo = right ? right - 1U : 0;
    *hi = right < length ? right : length - 1U;
    return 0.125f + 0.25f * ((pixel + 2U) % 4U);
}

static inline uint16_t local_fast_pixel(uint16_t input, const uint16_t *lut, const uint16_t *base,
    float slope, float offset, float center, float gain, int optimized)
{
    const float limit = 32.0f * (4095.0f / 255.0f);
    const float min = 3.0f * (4095.0f / 255.0f), max = 246.0f * (4095.0f / 255.0f);
    uint32_t dn = input > 4095U ? 4095U : input;
    float correction = optimized ? slope * dn + offset :
        gain * ((1.0f - slope) * (dn - center) - offset);
    float mapped;
    if (correction < -limit) correction = -limit;
    if (correction > limit) correction = limit;
    mapped = (base ? *base : lut[dn]) + correction;
    if (mapped < min) mapped = min;
    if (mapped > max) mapped = max;
    return (uint16_t)(mapped + 0.5f);
}

static inline void local_fast_four(const uint16_t *in, uint16_t *out, const uint16_t *lut, const uint16_t *mapped_row,
    float al, float ah, float bl, float bh, float center, float gain, int optimized)
{
#if WEIGHTED_FAST_NEON
    const float32x4_t fx = {0.125f, 0.375f, 0.625f, 0.875f};
    const float limit = 32.0f * (4095.0f / 255.0f);
    uint16x4_t dn = vmin_u16(vld1_u16(in), vdup_n_u16(4095U));
    /* NEON has no gather for the RAW12 LUT. */
    uint16x4_t base;
    if (mapped_row) {
        base = vld1_u16(mapped_row);
    } else {
        base = vdup_n_u16(lut[vget_lane_u16(dn, 0)]);
        base = vset_lane_u16(lut[vget_lane_u16(dn, 1)], base, 1);
        base = vset_lane_u16(lut[vget_lane_u16(dn, 2)], base, 2);
        base = vset_lane_u16(lut[vget_lane_u16(dn, 3)], base, 3);
    }
    float32x4_t slope = vaddq_f32(vdupq_n_f32(al), vmulq_n_f32(fx, ah - al));
    float32x4_t offset = vaddq_f32(vdupq_n_f32(bl), vmulq_n_f32(fx, bh - bl));
    float32x4_t raw = vcvtq_f32_u32(vmovl_u16(dn));
    float32x4_t correction;
    if (optimized) {
        correction = vmlaq_f32(offset, slope, raw);
    } else {
        float32x4_t centered = vsubq_f32(raw, vdupq_n_f32(center));
        float32x4_t scale = vsubq_f32(vdupq_n_f32(1.0f), slope);
        correction = vmulq_n_f32(vsubq_f32(vmulq_f32(scale, centered), offset), gain);
    }
    correction = vmaxq_f32(vdupq_n_f32(-limit), vminq_f32(vdupq_n_f32(limit), correction));
    float32x4_t mapped = vaddq_f32(vcvtq_f32_u32(vmovl_u16(base)), correction);
    mapped = vmaxq_f32(vdupq_n_f32(3.0f * (4095.0f / 255.0f)),
        vminq_f32(vdupq_n_f32(246.0f * (4095.0f / 255.0f)), mapped));
    vst1_u16(out, vmovn_u32(vcvtq_u32_f32(vaddq_f32(mapped, vdupq_n_f32(0.5f)))));
#else
    unsigned int j;
    for (j = 0; j < 4; j++) {
        float fx = 0.125f + 0.25f * j;
        out[j] = local_fast_pixel(in[j], lut, mapped_row ? mapped_row + j : NULL, al + fx * (ah - al),
            bl + fx * (bh - bl), center, gain, optimized);
    }
#endif
}

#if WEIGHTED_FAST_NEON
static inline void local_store_moments(float *a, float *b, uint32_t sum, uint32_t squares,
    double inverse, double center)
{
    double raw_mean = sum * inverse;
    *a = (float)(raw_mean - center);
    *b = (float)(squares * inverse - center * (2.0 * raw_mean - center));
}
#endif

static void local_pool_moments(const uint16_t *input, size_t stride, uint32_t width,
    uint32_t height, float *a, float *b, double center)
{
    uint32_t w = local_grid_size(width), h = local_grid_size(height), y;
    for (y = 0; y < h; y++, a += w, b += w) {
        const uint8_t *base = (const uint8_t *)input + (size_t)y * 4U * stride;
        uint32_t ny = height - y * 4U, x = 0;
        if (ny > 4U) ny = 4U;
#if WEIGHTED_FAST_NEON
        if (ny >= 4U) {
            const uint16_t *r0 = (const uint16_t *)base;
            const uint16_t *r1 = (const uint16_t *)(base + stride);
            const uint16_t *r2 = (const uint16_t *)(base + 2U * stride);
            const uint16_t *r3 = (const uint16_t *)(base + 3U * stride);
            const uint16x8_t limit = vdupq_n_u16(4095U);
            for (; x < width / 8U * 2U; x += 2U) {
                uint32_t col = x * 4U;
                uint16x8_t d0 = vminq_u16(vld1q_u16(r0 + col), limit);
                uint16x8_t d1 = vminq_u16(vld1q_u16(r1 + col), limit);
                uint16x8_t d2 = vminq_u16(vld1q_u16(r2 + col), limit);
                uint16x8_t d3 = vminq_u16(vld1q_u16(r3 + col), limit);
                uint32x4_t sum_pairs = vpaddlq_u16(vaddq_u16(vaddq_u16(d0, d1), vaddq_u16(d2, d3)));
                uint32x2_t sums = vpadd_u32(vget_low_u32(sum_pairs), vget_high_u32(sum_pairs));
                uint32x4_t sq0 = vmull_u16(vget_low_u16(d0), vget_low_u16(d0));
                uint32x4_t sq1 = vmull_u16(vget_high_u16(d0), vget_high_u16(d0));
                sq0 = vmlal_u16(sq0, vget_low_u16(d1), vget_low_u16(d1));
                sq1 = vmlal_u16(sq1, vget_high_u16(d1), vget_high_u16(d1));
                sq0 = vmlal_u16(sq0, vget_low_u16(d2), vget_low_u16(d2));
                sq1 = vmlal_u16(sq1, vget_high_u16(d2), vget_high_u16(d2));
                sq0 = vmlal_u16(sq0, vget_low_u16(d3), vget_low_u16(d3));
                sq1 = vmlal_u16(sq1, vget_high_u16(d3), vget_high_u16(d3));
                uint32x2_t squares = vpadd_u32(
                    vpadd_u32(vget_low_u32(sq0), vget_high_u32(sq0)),
                    vpadd_u32(vget_low_u32(sq1), vget_high_u32(sq1)));
                local_store_moments(a + x, b + x, vget_lane_u32(sums, 0), vget_lane_u32(squares, 0), 1.0 / 16.0, center);
                local_store_moments(a + x + 1U, b + x + 1U, vget_lane_u32(sums, 1), vget_lane_u32(squares, 1), 1.0 / 16.0, center);
            }
        }
#endif
        for (; x < w; x++) {
            uint32_t xs = x * 4U, nx = width - xs < 4U ? width - xs : 4U;
            uint32_t j, k, sum = 0, squares = 0;
            double raw_mean, raw_square_mean;
            for (j = 0; j < ny; j++) {
                const uint16_t *row = (const uint16_t *)(base + j * stride) + xs;
                for (k = 0; k < nx; k++) {
                    uint32_t dn = row[k] > 4095U ? 4095U : row[k];
                    sum += dn;
                    squares += dn * dn; /* 16 * 4095^2 fits uint32_t. */
                }
            }
            if (nx == 4U && ny == 4U) {
                raw_mean = sum * (1.0 / 16.0);
                raw_square_mean = squares * (1.0 / 16.0);
            } else {
                raw_mean = sum / (double)(nx * ny);
                raw_square_mean = squares / (double)(nx * ny);
            }
            a[x] = (float)(raw_mean - center);
            b[x] = (float)(raw_square_mean - center * (2.0 * raw_mean - center));
        }
    }
}

static inline __attribute__((always_inline)) void local_fast_apply(
    const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t *lut, const uint16_t *base, size_t base_stride,
    const float *slope, const float *offset, float center, float gain, int optimized)
{
    uint32_t w = local_grid_size(width), h = local_grid_size(height), x, y;
    for (y = 0; y < height; y++) {
        const uint16_t *in = (const uint16_t *)((const uint8_t *)input + y * input_stride);
        const uint16_t *mapped_row = base ? (const uint16_t *)((const uint8_t *)base + y * base_stride) : NULL;
        uint16_t *out = (uint16_t *)((uint8_t *)output + y * output_stride);
        uint32_t lo, hi;
        float fy = local_grid_position(y, h, &lo, &hi);
        const float *a0 = slope + (size_t)lo * w, *a1 = slope + (size_t)hi * w;
        const float *b0 = offset + (size_t)lo * w, *b1 = offset + (size_t)hi * w;
        float al = a0[0] + fy * (a1[0] - a0[0]);
        float bl = b0[0] + fy * (b1[0] - b0[0]);
        for (x = 0; x < 2U && x < width; x++)
            out[x] = local_fast_pixel(in[x], lut, mapped_row ? mapped_row + x : NULL,
                al, bl, center, gain, optimized);
        /* Reuse each vertically interpolated endpoint in the next interval. */
        for (hi = 1; hi < w && width - x >= 4U; hi++, x += 4U) {
            float ah = a0[hi] + fy * (a1[hi] - a0[hi]);
            float bh = b0[hi] + fy * (b1[hi] - b0[hi]);
            local_fast_four(in + x, out + x, lut, mapped_row ? mapped_row + x : NULL,
                al, ah, bl, bh, center, gain, optimized);
            al = ah; bl = bh;
        }
        if (x < width) {
            float ah = hi < w ? a0[hi] + fy * (a1[hi] - a0[hi]) : al;
            float bh = hi < w ? b0[hi] + fy * (b1[hi] - b0[hi]) : bl;
            float fx = 0.125f;
            for (; x < width; x++, fx += 0.25f)
                out[x] = local_fast_pixel(in[x], lut, mapped_row ? mapped_row + x : NULL,
                    al + fx * (ah - al), bl + fx * (bh - bl), center, gain, optimized);
        }
    }
}

static int output_local_fast(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    AGC_WEIGHTED_WORKSPACE *ws, const uint16_t *base, size_t base_stride,
    const FAST_LOCAL_STATS *fast_stats, uint32_t strength_percent)
{
    uint32_t w = local_grid_size(width), h = local_grid_size(height);
    size_t grid_count = (size_t)w * h;
    float *mean = ws->local_buffer, *a = mean + grid_count, *b = a + grid_count;
    double center = fast_stats->center;
    double span = fast_stats->span;
    float gain_dn = (float)(fmin(0.8, 127.5 / span) * (4095.0 / 255.0));

    double epsilon = fmax(0.5, 0.12 * span), epsilon2 = epsilon * epsilon;
    double numerator = gain_dn * epsilon2 * (strength_percent / 100.0);
    size_t i = 0;
    float *tmp = b + grid_count;

    local_pool_moments(input, input_stride, width, height, a, b, center);
    local_fast_box_pair(a, b, mean, tmp, w, h, 6);
    /* Keep variance subtraction in double for low-contrast regions.
     * Compute four positive reciprocals at once on Cortex-A32 NEON. */
#if WEIGHTED_FAST_NEON
    for (; grid_count - i >= 4U; i += 4U) {
        float divisor[4], raw_mean[4];
        for (size_t lane = 0; lane < 4U; ++lane) {
            double centered_mean = a[i + lane];
            double variance = b[i + lane] - centered_mean * centered_mean;
            divisor[lane] = (float)((variance > 0.0 ? variance : 0.0) + epsilon2);
            raw_mean[lane] = (float)(center + centered_mean);
        }
        float32x4_t d = vld1q_f32(divisor);
        float32x4_t reciprocal = vrecpeq_f32(d);
        reciprocal = vmulq_f32(reciprocal, vrecpsq_f32(d, reciprocal));
        reciprocal = vmulq_f32(reciprocal, vrecpsq_f32(d, reciprocal));
        float32x4_t scale = vmulq_n_f32(reciprocal, (float)numerator);
        vst1q_f32(a + i, scale);
        vst1q_f32(b + i, vnegq_f32(vmulq_f32(scale, vld1q_f32(raw_mean))));
    }
#endif
    for (; i < grid_count; ++i) {
        double centered_mean = a[i];
        double variance = b[i] - centered_mean * centered_mean;
        if (variance < 0.0) variance = 0.0;
        double scale = numerator / (variance + epsilon2);
        a[i] = (float)scale;
        b[i] = (float)(-scale * (center + centered_mean));
    }
    local_fast_box_pair(a, b, mean, tmp, w, h, 6);
    local_fast_apply(input, input_stride, output, output_stride, width, height,
        ws->lut, base, base_stride, a, b, 0.0f, 0.0f, 1);

    return 0;
}

static uint32_t clamp_dn(uint32_t dn, uint32_t first, uint32_t last)
{
    return dn < first ? first : dn > last ? last : dn;
}

static uint32_t weighted_q8_blend(uint32_t current, uint32_t previous, uint32_t percent)
{
    return (current * (100U - percent) + previous * percent + 50U) / 100U;
}

typedef struct { uint32_t limit_q8, mix, center_dn, linear_gain_q8, reach_dn; } WEIGHTED_SPAN;

static WEIGHTED_SPAN weighted_span_settings(const uint32_t *histogram,
    uint32_t first, uint32_t last, uint64_t pixels, const AGC_WEIGHTED_PARAMS *p,
    uint32_t high_limit_q8)
{
    WEIGHTED_SPAN protection = {.limit_q8 = high_limit_q8, .mix = 256U};
    uint32_t low = first, high = last, span = 0;
    uint32_t minimum_span = 64U;
    uint32_t gain_span = p->gain_limit_high_span_dn;

    if (minimum_span || (p->gain_limit_tenths && gain_span)) {
        uint64_t tail = pixels / 100U, count = 0;
        if (tail == 0U) tail = 1U;
        while (low < last && (count += histogram[low]) < tail) ++low;
        count = 0;
        while (high > low && (count += histogram[high]) < tail) --high;
        span = high - low;
    }
    if (p->gain_limit_tenths && span < gain_span) {
        /* Convert the interpolated limit directly to Q8 to retain fractional gain steps. */
        uint64_t gain = (uint64_t)p->gain_limit_low_tenths * (gain_span - span) +
            (uint64_t)p->gain_limit_tenths * span;
        protection.limit_q8 = (uint32_t)round_even(gain * WEIGHTED_RAW12_MAX_Q8,
            2550ULL * gain_span);
    }
    if (span >= minimum_span) return protection;
    protection.mix = span ? clamp_dn((span * 256U + minimum_span / 2U) / minimum_span, 1U, 255U) : 0U;
    protection.center_dn = low + span / 2U;
    protection.linear_gain_q8 = WEIGHTED_RAW12_MAX_Q8 / minimum_span;
    if (p->gain_limit_tenths && protection.limit_q8 < protection.linear_gain_q8)
        protection.linear_gain_q8 = protection.limit_q8;
    if (!protection.linear_gain_q8) return protection;
    /* Beyond this distance the linear LUT has already saturated. */
    protection.reach_dn = (WEIGHTED_RAW12_MAX_Q8 + protection.linear_gain_q8 - 1U) /
        protection.linear_gain_q8;
    return protection;
}

static uint32_t weighted_brightness_reference(const uint32_t *histogram,
    const uint32_t *curve_q8, uint32_t first, uint32_t last, uint64_t pixels,
    uint32_t gain_offset_q8, uint32_t previous_q8, int history_valid)
{
    uint64_t sum = 0;
    uint32_t i, current_q8;

    for (i = first; i <= last; ++i)
        sum += (uint64_t)histogram[i] * clamp_dn(curve_q8[i] + gain_offset_q8, 0, WEIGHTED_RAW12_MAX_Q8);
    current_q8 = (uint32_t)((sum + pixels / 2U) / pixels);
    return history_valid ? weighted_q8_blend(current_q8, previous_q8, 95U) : current_q8;
}

static uint32_t weighted_protected_dn(uint32_t dn, uint32_t mapped_q8,
    uint32_t brightness_q8, const WEIGHTED_SPAN *protection)
{
    uint32_t mix = protection->mix;
    int32_t distance, base_q8;
    int32_t reach_dn = (int32_t)protection->reach_dn;

    mapped_q8 = clamp_dn(mapped_q8, 0, WEIGHTED_RAW12_MAX_Q8);
    if (mix == 256U) return (mapped_q8 + 128U) >> 8;
    distance = (int32_t)dn - (int32_t)protection->center_dn;
    if (distance > reach_dn) distance = reach_dn;
    if (distance < -reach_dn) distance = -reach_dn;
    base_q8 = (int32_t)brightness_q8 + distance * (int32_t)protection->linear_gain_q8;
    return (mapped_q8 * mix + clamp_dn(base_q8 < 0 ? 0U : (uint32_t)base_q8,
        0, WEIGHTED_RAW12_MAX_Q8) * (256U - mix) + 32768U) >> 16;
}

static void weighted_histogram(uint32_t *histogram, const uint16_t *input, size_t stride,
    uint32_t width, uint32_t height)
{
    uint32_t x, y;
    memset(histogram, 0, AGC_WEIGHTED_BINS * sizeof(histogram[0]));
    for (y = 0; y < height; ++y) {
        const uint16_t *row = (const uint16_t *)((const uint8_t *)input + y * stride);
        for (x = 0; x < width; ++x) ++histogram[clamp_dn(row[x], 0, 4095U)];
    }
}

static int weighted_apply_frame(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    AGC_WEIGHTED_WORKSPACE *ws, const AGC_WEIGHTED_PARAMS *p)
{
    uint32_t i, first = 0, last = 0, unique = 0, offset_q8 = 0;
    WEIGHTED_SPAN protection;
    uint32_t high_limit_q8, brightness_q8;
    int history_valid, use_local_detail;
    FAST_LOCAL_STATS stats;
    FAST_LOCAL_STATS *fast_stats;
    uint64_t pixels = (uint64_t)width * height;
    if (!input || !output || !ws || !width || !height || pixels > UINT32_MAX ||
        agc_weighted_validate_params(p) || input_stride < (size_t)width * 2 ||
        output_stride < (size_t)width * 2 || (input_stride | output_stride) & 1U ||
        height > SIZE_MAX / input_stride || height > SIZE_MAX / output_stride) return -1;
    if (input == output && input_stride != output_stride) return -1;
    use_local_detail = p->fast_optimize_enable && p->fast_optimize_strength_percent != 0;
    if (use_local_detail) {
        size_t local_pixels = (size_t)local_grid_size(width) * local_grid_size(height);
        if (local_prepare(ws, local_pixels)) return -1;
    }

    if (ws->last_width != width || ws->last_height != height ||
        !weighted_history_matches(&ws->last_params, p))
        agc_weighted_state_reset(ws);
    weighted_histogram(ws->histogram, input, input_stride, width, height);

    for (i = 0; i < AGC_WEIGHTED_BINS; i++) if (ws->histogram[i]) {
        if (!unique) first = i;
        last = i; unique++;
    }
    fast_stats = use_local_detail ? &stats : NULL;
    if (weighted_build_grouped_lut(ws, p, pixels, first, last, 1, fast_stats)) return -1;
    high_limit_q8 = (uint32_t)round_even((uint64_t)p->gain_limit_tenths * WEIGHTED_RAW12_MAX_Q8, 2550U);
    protection = weighted_span_settings(ws->histogram, first, last, pixels, p, high_limit_q8);
    history_valid = ws->temporal_valid;
    brightness_q8 = history_valid ? ws->brightness_q8 : WEIGHTED_MID_GRAY_Q8;

    /* Keep native RAW12 DN in Q8 during LUT blending and slope limiting. Apply Gain Limit
     * afterward so rounding cannot violate its fractional cap.
     */
    for (i = 0; i < AGC_WEIGHTED_BINS; i++) {
        uint32_t value = protection.mix ? ws->lut[i] * 256U : brightness_q8;
        if (history_valid && 90U)
            value = (value * (100U - 90U) +
                ws->previous_lut_q8[i] * 90U + 50U) / 100U;
        ws->previous_lut_q8[i] = value;
        ws->scratch[i] = value;
    }
    ws->last_params = *p;
    ws->last_width = width;
    ws->last_height = height;
    ws->temporal_valid = 1;
    if (p->gain_limit_tenths) {
        offset_q8 = agc_weighted_limit_q8(ws->scratch, ws->histogram,
            AGC_WEIGHTED_BINS, protection.limit_q8, pixels);
        if (ws->gain_offset_valid && 90U)
            offset_q8 = (offset_q8 * (100U - 90U) +
                ws->gain_offset_q8 * 90U + 50U) / 100U;
        ws->gain_offset_q8 = offset_q8;
        ws->gain_offset_valid = 1;
    } else {
        ws->gain_offset_valid = 0;
    }
    if (64U && protection.mix == 256U)
        brightness_q8 = weighted_brightness_reference(ws->histogram, ws->scratch,
            first, last, pixels, offset_q8, brightness_q8, history_valid);
    ws->brightness_q8 = brightness_q8;
    if (p->fast_optimize_enable) pthread_once(&brightness_once, init_brightness_lut);
    for (i = 0; i < AGC_WEIGHTED_BINS; i++) {
        uint32_t dn = weighted_protected_dn(i, ws->scratch[i] + offset_q8, brightness_q8, &protection);
        if (p->fast_optimize_enable) {
            dn = brightness_lut[dn];
            /* Zero strength still applies the Fast brightness curve and output limits. */
            if (!use_local_detail)
                dn = clamp_dn(dn, (3U * 4095U + 127U) / 255U, (246U * 4095U + 127U) / 255U);
        }
        ws->lut[i] = (uint16_t)dn;
    }
    if (use_local_detail) {
        return output_local_fast(input, input_stride, output, output_stride, width, height,
            ws, NULL, 0, fast_stats, p->fast_optimize_strength_percent);
    }
    return output_weighted(input, input_stride, output, output_stride, width, height, ws);
}

int agc_weighted_apply_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    AGC_WEIGHTED_WORKSPACE *ws, const AGC_WEIGHTED_PARAMS *p) {
    return weighted_apply_frame(input,input_stride,output,output_stride,width,height,ws,p);
}

static int output_weighted(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    AGC_WEIGHTED_WORKSPACE *ws)
{
    uint32_t x, y;
    for (y = 0; y < height; y++) {
        const uint16_t *in = (const uint16_t *)((const uint8_t *)input + y * input_stride);
        uint16_t *out = (uint16_t *)((uint8_t *)output + y * output_stride);
        for (x = 0; x < width; x++) {
            uint32_t dn = in[x] > 4095U ? 4095U : in[x];
            out[x] = ws->lut[dn];
        }
    }
    return 0;
}
