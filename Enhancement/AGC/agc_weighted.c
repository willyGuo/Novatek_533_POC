/* Ported from Tiffany_thermal/agc_weighted.c; specialized for NT533 RAW12.
 * Fixed: 1024 grouped bins, populated-bin redistribution, global mapping,
 * 90% LUT/gain history.
 */
#include "agc_weighted.h"
#include "agc_mode.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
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
#define WEIGHTED_GRAY_Q8 (16U * 256U)
static AGC_WEIGHTED_PARAMS g_params = AGC_WEIGHTED_DEFAULT_PARAMS;
static pthread_mutex_t g_params_lock = PTHREAD_MUTEX_INITIALIZER;
int agc_weighted_validate_params(const AGC_WEIGHTED_PARAMS *p) {
    return !p || p->cdf_mode > AGC_WEIGHTED_CDF_HE || p->clip_tenths > 1000 || p->gain_limit_high_span_dn >= AGC_WEIGHTED_BINS ||
        p->lut_apply_mode > AGC_WEIGHTED_APPLY_ISP_TONE ? -1 : 0;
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
    return a->cdf_mode == b->cdf_mode && a->clip_tenths == b->clip_tenths && a->gain_limit_tenths == b->gain_limit_tenths &&
        a->gain_limit_low_tenths == b->gain_limit_low_tenths &&
        a->gain_limit_high_span_dn == b->gain_limit_high_span_dn;
}
void agc_weighted_state_reset(AGC_WEIGHTED_WORKSPACE *ws) {
    if (ws) {
        ws->temporal_valid = 0;
        ws->gain_offset_valid = 0;
        ws->shadow_lift_q8 = 0;
        ws->scene_lift_q8 = 0;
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

static void weighted_build_lut(uint16_t *lut, uint32_t *scratch,
    const AGC_WEIGHTED_PARAMS *p, const uint32_t *histogram, uint64_t pixels,
    uint32_t first, uint32_t last, uint32_t unique)
{
    uint32_t i;
    uint64_t processed_pixels = pixels;
    const uint32_t *counts = histogram;

    /* The caller interpolates these RAW12 knots between the first and last occupied bins. */
    lut[first] = 0;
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
    if (p->cdf_mode == AGC_WEIGHTED_CDF_HE) {
        /* CDF_min is the first occupied bin. The caller guarantees two
         * distinct occupied endpoints, both retained even when clipping. */
        uint64_t total = processed_pixels - counts[first], cumulative = 0;
        const uint64_t scale = weighted_cdf_scale(total);
        for (i = first + 1U; i <= last; ++i) {
            cumulative += counts[i];
            lut[i] = weighted_cdf_dn(cumulative, total, scale);
        }
        return;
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

static uint32_t agc_weighted_limit_q8(const uint32_t *lut, uint32_t *limited_lut,
    const uint32_t *histogram, uint32_t limit_q8, uint64_t pixels)
{
    uint32_t i, previous = lut[0], limited = 0;
    uint64_t difference_sum = (uint64_t)histogram[0] * previous;
    limited_lut[0] = 0;
    for (i = 1; i < AGC_WEIGHTED_BINS; ++i) {
        uint32_t current = lut[i];
        uint32_t step = current - previous;
        previous = current;
        if (step > limit_q8) step = limit_q8;
        limited += step;
        limited_lut[i] = limited;
        difference_sum += (uint64_t)histogram[i] * (current - limited);
    }
    return (uint32_t)((difference_sum + pixels / 2U) / pixels);
}

static inline __attribute__((always_inline)) void weighted_interpolate(
    uint16_t *lut, uint32_t left_pos, uint32_t right_pos,
    uint32_t left, uint32_t right, int lift)
{
    /* The lift segments share their end points. Apply each knot only once. */
    uint32_t dn = (left_pos + (lift ? 2U : 1U)) / 2U, last = right_pos / 2U;
    uint32_t span = right_pos - left_pos, delta = right - left;
    uint32_t start = delta * (2U * dn - left_pos);
    uint32_t step = 2U * delta;
    uint32_t q = left + start / span, remainder = start % span;
    uint32_t step_q = step / span, step_remainder = step % span;
    for (; dn <= last; dn++) {
        uint32_t value = q + (2U * remainder > span ||
            (2U * remainder == span && (q & 1U)));
        if (lift) {
            uint32_t weighted = lut[dn];
            if (value > weighted)
                lut[dn] = (uint16_t)((value + weighted + 1U) / 2U);
        } else {
            lut[dn] = (uint16_t)value;
        }
        q += step_q;
        remainder += step_remainder;
        if (remainder >= span) {
            ++q;
            remainder -= span;
        }
    }
}

static void weighted_build_grouped_lut(AGC_WEIGHTED_WORKSPACE *ws,
    const AGC_WEIGHTED_PARAMS *p, uint64_t pixels, uint32_t min_dn, uint32_t max_dn)
{
    enum { shift = 2, width = 1 << shift };
    uint32_t first = min_dn >> shift, last = max_dn >> shift, unique = 0, i;

    if (min_dn == max_dn) {
        memset(ws->lut, 0, sizeof(ws->lut));
        return;
    }
    if (first == last) {
        weighted_interpolate(ws->lut, 2U * min_dn, 2U * max_dn, 0, 4095U, 0);
    } else {
        /* The builder clips into scratch[0..1023]. Reuse the following
         * entries for the grouped histogram; Smooth will replace both. */
        uint32_t *histogram = ws->scratch + AGC_WEIGHTED_GROUPED_BINS;
        /* Bins outside min_dn..max_dn are already zero in the full histogram. */
        for (i = first; i <= last; i++) {
            const uint32_t *bin = &ws->histogram[i * width];
            uint32_t count = bin[0] + bin[1] + bin[2] + bin[3];
            histogram[i] = count;
            unique += count != 0;
        }
        weighted_build_lut(ws->lut, ws->scratch, p, histogram, pixels, first, last, unique);

        /* Expand from high to low so output DNs cannot overwrite unread
         * knots. Only the intervals at the two ends have variable width. */
        uint32_t first_right = 2U * max_dn;
        if (last - first > 1U) {
            i = last - 1U;
            uint32_t pos = 2U * width * i + width - 1U;
            weighted_interpolate(ws->lut, pos, 2U * max_dn, ws->lut[i], ws->lut[last], 0);
            for (; i > first + 1U; --i) {
                weighted_interpolate(ws->lut, pos - 2U * width, pos,
                    ws->lut[i - 1U], ws->lut[i], 0);
                pos -= 2U * width;
            }
            first_right = pos;
        }
        weighted_interpolate(ws->lut, 2U * min_dn, first_right, ws->lut[first],
            ws->lut[first + 1U], 0);
    }
    memset(ws->lut, 0, min_dn * sizeof(ws->lut[0]));
    for (i = max_dn + 1U; i < AGC_WEIGHTED_BINS; i++) ws->lut[i] = 4095U;
}

/* Return the hot-tail brightness anchor, or set the ordinary-scene anchor. */
static int weighted_scene_anchors(AGC_WEIGHTED_WORKSPACE *ws,
    uint64_t pixels, uint32_t first, uint32_t last, int *scene_background_dn)
{
    const uint32_t minimum_scene_span = 24U;
    uint32_t span = last - first;
    if (span < (scene_background_dn ? minimum_scene_span : 48U)) return -1;

    /* Rank the main scene and the bright tail in one histogram scan.
     * Closely spaced ranks let small hot regions qualify without making
     * a single hot pixel the reference for the whole image. */
    enum { main_low, scene_low, scene_background, main_median, main_high,
        tail_99 = main_high + 9, tail_995, tail_999, tail_top };
    uint64_t ranks[tail_top + 1U];
    unsigned dn[tail_top + 1U];
    ranks[main_low] = (pixels - 1U) * 2U / 100U;
    ranks[scene_low] = (pixels - 1U) / 10U;
    ranks[scene_background] = (pixels - 1U) * 3U / 10U;
    ranks[main_median] = (pixels - 1U) / 2U;
    for (unsigned i = main_high; i <= tail_99; ++i)
        ranks[i] = (pixels - 1U) * (90U + i - main_high) / 100U;
    ranks[tail_995] = (pixels - 1U) * 995U / 1000U;
    ranks[tail_999] = (pixels - 1U) * 999U / 1000U;
    ranks[tail_top] = (pixels - 1U) * 99999U / 100000U;
    histogram_rank_dns(ws->histogram, first, ranks, tail_top + 1U, dn);

    uint32_t low = dn[main_low];
    if (span >= 48U && dn[main_high] - low >= 12U) {
        for (unsigned i = main_high; i < tail_top; ++i) {
            uint32_t high = dn[i];
            uint32_t main_span = high - low;
            uint32_t rise = dn[i + 1U] - high;
            if (rise < 12U || 2U * rise < main_span || dn[tail_top] - high < 3U * main_span)
                continue;

            /* Reserve the main output range while keeping a shoulder for
             * isolated heat, before history and slope limiting. */
            uint32_t low_target = first < low ? 24U * 16U : 0U;
            if (first < low)
                weighted_interpolate(ws->lut, 2U * first, 2U * low, 0, low_target, 1);
            weighted_interpolate(ws->lut, 2U * low, 2U * high, low_target, 224U * 16U, 1);
            weighted_interpolate(ws->lut, 2U * high, 2U * last, 224U * 16U, 4095U, 1);
            return (int)dn[main_median];
        }
    }
    if (scene_background_dn && dn[main_high] - dn[scene_low] >= minimum_scene_span)
        *scene_background_dn = (int)dn[scene_background];
    return -1;
}

static uint32_t clamp_dn(uint32_t dn, uint32_t first, uint32_t last)
{
    return dn < first ? first : dn > last ? last : dn;
}

static uint32_t weighted_lift_amount_q8(uint32_t background_q8, uint32_t target_q8,
    uint32_t previous_q8, int history_valid)
{
    const uint32_t max_lift_q8 = 16U * WEIGHTED_GRAY_Q8;
    uint32_t lift_q8 = background_q8 < target_q8 ? target_q8 - background_q8 : 0;
    if (lift_q8 > max_lift_q8) lift_q8 = max_lift_q8;
    /* The first LUT has no displayed lift to ramp from. */
    if (!history_valid) return lift_q8;
    /* Ramp the lift in either direction when the scene changes. */
    uint32_t min_lift_q8 = previous_q8 > WEIGHTED_GRAY_Q8 ? previous_q8 - WEIGHTED_GRAY_Q8 : 0;
    return clamp_dn(lift_q8, min_lift_q8, previous_q8 + WEIGHTED_GRAY_Q8);
}

static uint32_t weighted_apply_lift_q8(uint32_t value, uint32_t lift_q8,
    uint32_t fade_start, uint32_t fade_end)
{
    /* A constant lift preserves contrast. The fade retains the Gain Limit
     * and leaves the white endpoint unchanged. */
    if (!lift_q8 || value >= fade_end) return value;
    const uint32_t fade_width = fade_end - fade_start;
    if (value < fade_start) return value + lift_q8;
    return value + (uint32_t)(((uint64_t)lift_q8 * (fade_end - value) + fade_width / 2U) /
        fade_width);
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

int agc_weighted_build_lut_u12(const uint16_t *input, size_t input_stride,
    uint32_t width, uint32_t height, AGC_WEIGHTED_WORKSPACE *ws, const AGC_WEIGHTED_PARAMS *p)
{
    uint32_t i, first = 0, last = AGC_WEIGHTED_BINS - 1U, offset_q8 = 0;
    int history_valid;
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
    uint32_t limit_q8 = p->gain_limit_tenths
        ? weighted_gain_limit_q8(ws->histogram, first, last, pixels, p) : WEIGHTED_RAW12_MAX_Q8;
    /* Reference the same scene at 2.0 Gray/RAW12 DN. The configured
     * effective limit still sets the greatest permitted slope. */
    const uint32_t scene_reference_limit_q8 = (uint32_t)round_even(2U * WEIGHTED_RAW12_MAX_Q8, 255U);
    int scene_background_dn = -1;
    int allow_scene_lift = p->gain_limit_tenths && limit_q8 > scene_reference_limit_q8;
    weighted_build_grouped_lut(ws, p, pixels, first, last);
    int shadow_median_dn = weighted_scene_anchors(ws, pixels, first, last,
        allow_scene_lift ? &scene_background_dn : NULL);
    history_valid = ws->temporal_valid;

    /* Keep native RAW12 DN in Q8 during LUT blending and slope limiting. Apply Gain Limit
     * afterward so rounding cannot violate its fractional cap.
     */
    for (i = 0; i < AGC_WEIGHTED_BINS; i++) {
        uint32_t value = ws->lut[i] * 256U;
        if (history_valid)
            value = (value * (100U - 90U) +
                ws->previous_lut_q8[i] * 90U + 50U) / 100U;
        ws->previous_lut_q8[i] = value;
    }
    ws->last_params = *p;
    ws->last_width = width;
    ws->last_height = height;
    ws->temporal_valid = 1;
    const uint32_t *mapped_q8 = ws->previous_lut_q8;
    uint32_t scene_target_q8 = 0;
    ws->tone_slope_limit_q8 = limit_q8;
    if (p->gain_limit_tenths) {
        if (scene_background_dn >= 0) {
            /* Only the reference ordinate is needed. Reuse the limiter's
             * scratch LUT for the configured gain immediately afterward. */
            uint32_t scene_offset_q8 = agc_weighted_limit_q8(mapped_q8, ws->scratch,
                ws->histogram, scene_reference_limit_q8, pixels);
            scene_target_q8 = ws->scratch[scene_background_dn] + scene_offset_q8;
        }
        offset_q8 = agc_weighted_limit_q8(mapped_q8, ws->scratch, ws->histogram, limit_q8, pixels);
        mapped_q8 = ws->scratch;
        if (ws->gain_offset_valid)
            offset_q8 = (offset_q8 * (100U - 90U) +
                ws->gain_offset_q8 * 90U + 50U) / 100U;
        ws->gain_offset_q8 = offset_q8;
        ws->gain_offset_valid = 1;
    } else {
        ws->gain_offset_valid = 0;
    }
    uint32_t shadow_lift_q8 = 0;
    if (shadow_median_dn >= 0 || ws->shadow_lift_q8) {
        uint32_t background_q8 = shadow_median_dn >= 0 ?
            mapped_q8[shadow_median_dn] + offset_q8 : WEIGHTED_RAW12_MAX_Q8;
        shadow_lift_q8 = weighted_lift_amount_q8(background_q8, 56U * WEIGHTED_GRAY_Q8,
            ws->shadow_lift_q8, history_valid);
        ws->shadow_lift_q8 = shadow_lift_q8;
    }
    uint32_t scene_lift_q8 = 0;
    if (scene_background_dn >= 0 || ws->scene_lift_q8) {
        uint32_t background_q8 = scene_background_dn >= 0
            ? mapped_q8[scene_background_dn] + offset_q8 : 0;
        scene_lift_q8 = weighted_lift_amount_q8(background_q8, scene_target_q8,
            ws->scene_lift_q8, history_valid);
        ws->scene_lift_q8 = scene_lift_q8;
    }
    if (shadow_lift_q8 || scene_lift_q8) {
        for (i = 0; i < AGC_WEIGHTED_BINS; i++) {
            uint32_t value = clamp_dn(mapped_q8[i] + offset_q8, 0, WEIGHTED_RAW12_MAX_Q8);
            uint32_t shadow = weighted_apply_lift_q8(value, shadow_lift_q8,
                64U * WEIGHTED_GRAY_Q8, 192U * WEIGHTED_GRAY_Q8);
            uint32_t scene = weighted_apply_lift_q8(value, scene_lift_q8,
                192U * WEIGHTED_GRAY_Q8, WEIGHTED_RAW12_MAX_Q8);
            /* Apply the larger of the two independently ramped lifts. */
            uint32_t lifted = scene > shadow ? scene : shadow;
            ws->lut[i] = (uint16_t)((lifted + 128U) >> 8);
        }
        return 0;
    }
    for (i = 0; i < AGC_WEIGHTED_BINS; i++)
        ws->lut[i] = (uint16_t)((clamp_dn(mapped_q8[i] + offset_q8,
            0, WEIGHTED_RAW12_MAX_Q8) + 128U) >> 8);
    return 0;
}

/* Specialize the lookup loop like the tone preview: the public path has no
 * job-copy pointer arithmetic or branch inside the loop. */
static inline __attribute__((always_inline)) int weighted_apply_lut_u12(const uint16_t *input,
    size_t input_stride, uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS], uint16_t *job_input, int copy_job)
{
    if (!lut ||
        !weighted_frame_layout_valid(input, input_stride, width, height) ||
        !weighted_frame_layout_valid(output, output_stride, width, height) ||
        (input == output && input_stride != output_stride))
        return -1;
    for (uint32_t y = 0; y < height; y++) {
        const uint16_t *in = (const uint16_t *)((const uint8_t *)input + y * input_stride);
        uint16_t *out = (uint16_t *)((uint8_t *)output + y * output_stride);
        /* Copy the row first; the lookup then reads it from cache, so the
         * frame leaves DRAM once and both loops keep their fast forms. */
        if (copy_job)
            memcpy(job_input + (size_t)y * width, in, (size_t)width * sizeof(*in));
        for (uint32_t x = 0; x < width; x++) {
            uint16_t pixel = in[x];
            out[x] = lut[pixel > 4095U ? 4095U : pixel];
        }
    }
    return 0;
}

int agc_weighted_apply_lut_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS])
{
    return weighted_apply_lut_u12(input, input_stride, output, output_stride, width, height,
        lut, NULL, 0);
}

int agc_weighted_apply_lut_capture_u12(const uint16_t *input, size_t input_stride,
    uint16_t *capture, size_t capture_stride, uint16_t *rawall, size_t rawall_stride,
    uint32_t width, uint32_t height, const uint16_t lut[AGC_WEIGHTED_BINS])
{
    if (!lut || capture == rawall ||
        !weighted_frame_layout_valid(input, input_stride, width, height) ||
        !weighted_frame_layout_valid(capture, capture_stride, width, height) ||
        !weighted_frame_layout_valid(rawall, rawall_stride, width, height) ||
        (input == capture && input_stride != capture_stride) ||
        (input == rawall && input_stride != rawall_stride))
        return -1;
    for (uint32_t y = 0; y < height; y++) {
        const uint16_t *in = (const uint16_t *)((const uint8_t *)input + y * input_stride);
        uint16_t *raw12 = (uint16_t *)((uint8_t *)capture + y * capture_stride);
        uint16_t *packed = (uint16_t *)((uint8_t *)rawall + y * rawall_stride);
        for (uint32_t x = 0; x < width; x++) {
            uint16_t value = lut[in[x] > 4095U ? 4095U : in[x]];
            raw12[x] = value;
            packed[x] = (uint16_t)(value << 4);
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
            maximum_step[i - 1U] = fmin(max_dn, span * (double)ws->tone_slope_limit_q8 * q8_to_input_slope);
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

static AGC_WEIGHTED_TONE weighted_build_tone(const AGC_WEIGHTED_WORKSPACE *ws, const uint16_t *lut,
    uint64_t pixels)
{
    AGC_WEIGHTED_TONE sampled = {0}, fitted = {0};
    uint64_t tail = pixels / 100U;
    if (!tail) tail = 1U;
    const uint64_t ranks[] = {0, tail - 1U, pixels - tail, pixels - 1U};
    unsigned dns[4];
    histogram_rank_dns(ws->histogram, 0, ranks, 4, dns);
    unsigned first = dns[0], last = dns[3];
    const unsigned *anchors = &dns[1];
    weighted_tone_normalization(&sampled, first, last);
    weighted_tone_sample_nodes(lut, &sampled);

    double sampled_cost = weighted_tone_cost(ws, lut, &sampled, first, last, anchors, pixels);
    /* Compare the full-range grid with half its gain, which places more of
     * the observed data in the denser left-hand ISP grid. */
    if (sampled.input_gain_shift && sampled_cost > 0.0) {
        AGC_WEIGHTED_TONE dense = sampled;
        --dense.input_gain_shift;
        weighted_tone_sample_nodes(lut, &dense);
        double dense_cost = weighted_tone_cost(ws, lut, &dense, first, last, anchors, pixels);
        if (dense_cost < sampled_cost) {
            sampled = dense;
            sampled_cost = dense_cost;
        }
    }
    if (sampled_cost == 0.0) return sampled; /* Zero weighted error is already optimal. */
    fitted = sampled;
    weighted_fit_tone(ws, lut, &fitted, first, last, anchors, pixels);
    double fitted_cost = weighted_tone_cost(ws, lut, &fitted, first, last, anchors, pixels);
    return fitted_cost < sampled_cost ? fitted : sampled;
}

typedef enum {
    AGC_LUT_IDLE,
    AGC_LUT_CALCULATING,
    /* Completed jobs start here. */
    AGC_LUT_ERROR,
    AGC_LUT_CPU_READY,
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
    AGC_LUT_STATE active_state;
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
        const int histogram_job = mode == AGC_MODE_HISTOGRAM_P1_P99_CPU;
        const int build_tone = (histogram_job ? histogram_params->lut_apply_mode :
            params->lut_apply_mode) == AGC_WEIGHTED_APPLY_ISP_TONE;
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
                histogram_params, &worker->histogram_state,
                build_tone ? &low : NULL, build_tone ? &high : NULL);
            if (result >= 0 && build_tone) {
                unsigned span = AGC_WEIGHTED_BINS - 1U;
                if (result == AGC_HISTOGRAM_P1_P99_STATUS_MIN_SPAN)
                    span = histogram_params->minimum_span_dn;
                else if (result == AGC_HISTOGRAM_P1_P99_STATUS_OK)
                    span = (unsigned)high - low;
                ws->tone_slope_limit_q8 = WEIGHTED_RAW12_MAX_Q8 / span;
            }
        } else {
            result = agc_weighted_build_lut_u12(worker->job_input, row_bytes,
                worker->width, worker->height, ws, params);
        }
        if (result >= 0) {
            if (histogram_job) {
                const int flat = result == AGC_HISTOGRAM_P1_P99_STATUS_FLAT_RANGE;
                for (unsigned i = 0; i < AGC_WEIGHTED_BINS; ++i) {
                    uint16_t value = flat ? (uint16_t)i : (uint16_t)ws->scratch[i];
                    published->points[i] = value;
                    published->rawall_points[i] = (uint16_t)(value << 4);
                }
            } else {
                for (unsigned i = 0; i < AGC_WEIGHTED_BINS; ++i) {
                    uint16_t value = ws->lut[i];
                    published->points[i] = value;
                    published->rawall_points[i] = (uint16_t)(value << 4);
                }
            }
            if (build_tone)
                published->tone = weighted_build_tone(ws, published->points, pixels);
        }
        pthread_mutex_lock(&worker->lock);
        worker->job_state = result < 0 ? AGC_LUT_ERROR :
            (build_tone ? AGC_LUT_TONE_READY : AGC_LUT_CPU_READY);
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
    worker->active_state = AGC_LUT_IDLE;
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

    AGC_MODE mode = params ? AGC_MODE_WEIGHTED : AGC_MODE_HISTOGRAM_P1_P99_CPU;
    unsigned apply_mode = params ? params->lut_apply_mode : histogram_params->lut_apply_mode;
    int mode_changed = worker->previous_mode != mode;
    if (mode_changed)
        worker->active_state = AGC_LUT_IDLE;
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
                worker->active_state = completed;
            }
        }
    }
    *lut = worker->active_state == AGC_LUT_TONE_READY ||
        (worker->active_state == AGC_LUT_CPU_READY && apply_mode == AGC_WEIGHTED_APPLY_CPU_LUT) ?
        &worker->results[worker->active_slot] : NULL;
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
                status = apply_mode == AGC_WEIGHTED_APPLY_ISP_TONE ?
                    weighted_prepare_tone_u12(input, stride, preview->pixels,
                        worker->width, worker->height, &(*lut)->tone, worker->input, 1) :
                    weighted_apply_lut_u12(input, stride, preview->pixels,
                        worker->width * sizeof(*input), worker->width, worker->height,
                        (*lut)->rawall_points, worker->input, 1);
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
