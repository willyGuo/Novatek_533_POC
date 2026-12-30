/* Ported from Tiffany_thermal/agc_weighted.c; specialized for NT533 RAW12.
 * Fixed: 4096 native RAW12 bins, populated-bin redistribution, global mapping,
 * output brightness stabilization.
 */
#include "agc_internal.h"
#include "agc_frame.h"
#include "agc_mode.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <limits.h>
#include <pthread.h>

static AGC_WEIGHTED_PARAMS g_params = AGC_WEIGHTED_DEFAULT_PARAMS;
static pthread_mutex_t g_params_lock = PTHREAD_MUTEX_INITIALIZER;
int agc_weighted_validate_params(const AGC_WEIGHTED_PARAMS *p) {
    return !p || p->hot_memory_enable > 1U || p->adaptive_gain_enable > 1U ||
        p->adaptive_min_tenths > p->adaptive_max_tenths || p->adaptive_max_tenths > 2550U ||
        !p->adaptive_target_span || p->adaptive_target_span > 255U ||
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
int weighted_history_matches(const AGC_WEIGHTED_PARAMS *a, const AGC_WEIGHTED_PARAMS *b) {
    if (a->hot_memory_enable != b->hot_memory_enable || a->clip_tenths != b->clip_tenths ||
        a->adaptive_gain_enable != b->adaptive_gain_enable)
        return 0;
    if (a->adaptive_gain_enable)
        return a->adaptive_min_tenths == b->adaptive_min_tenths &&
               a->adaptive_max_tenths == b->adaptive_max_tenths &&
               a->adaptive_target_span == b->adaptive_target_span;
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
        ws->stats_valid = 0;
        ws->grid.valid = 0;
        ws->pending_iqr_delta = 0;
        ws->detail_age = 0;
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

enum {
    WEIGHTED_CDF_SHIFT = 52,
    WEIGHTED_NOISE_DN = 6,
    WEIGHTED_FULL_DN = 2 * WEIGHTED_NOISE_DN,
    DN_Q14 = 1U << 14
};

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
void histogram_rank_dns(const uint32_t *histogram, unsigned first, const uint64_t *ranks,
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

/* Zero-based inclusive rank windows. Intersect each populated bin with
 * the window so a tied DN contributes only its actual in-window count. */
static uint64_t band_sum(unsigned dn, uint64_t left, uint64_t right,
    uint64_t rank, uint64_t radius)
{
    if (left < rank - radius) left = rank - radius;
    if (right > rank + radius + 1U) right = rank + radius + 1U;
    return left < right ? (right - left) * dn : 0;
}

/* A single quartile can move across an empty histogram gap. Confirm a
 * width-only change against the original width on the following update.
 * Two moving quartiles still identify a scene cut immediately. */
static int weighted_scene_cut(AGC_WEIGHTED_WORKSPACE *ws, const unsigned q[3])
{
    if (!ws->stats_valid) {
        ws->pending_iqr_delta = 0;
        return 1;
    }
    const unsigned *prev = ws->stats.quartiles;
    unsigned moved = 0;
    for (unsigned i = 0; i < 3; ++i)
        moved += abs((int)q[i] - (int)prev[i]) > 6;
    int pending = ws->pending_iqr_delta;
    int delta = (int)(q[2] - q[0]) - (int)(prev[2] - prev[0]) + pending;
    int cut = moved >= 2 || (delta > 12 && pending > 0) || (delta < -12 && pending < 0);
    ws->pending_iqr_delta = !cut && abs(delta) > 12 ? delta : 0;
    return cut;
}

static void weighted_measure(AGC_WEIGHTED_WORKSPACE *ws, unsigned first,
    unsigned last, uint64_t pixels)
{
    const uint64_t tail = pixels >= 100 ? pixels / 100 : 1;
    const uint64_t hot = pixels >= 1000 ? pixels / 1000 : 1;
    const uint64_t t85 = pixels * 15 / 100, t90 = pixels / 10, t97 = pixels * 3 / 100;
    const uint64_t ranks[] = {tail-1, pixels-(t85 ? t85 : 1), pixels-(t90 ? t90 : 1),
                             pixels-(t97 ? t97 : 1), pixels-tail};
    const uint64_t centres[] = {pixels/4, (pixels-1)/2, pixels*3/4};
    const uint64_t radius = pixels / 200U; /* +/- 0.5% around each quartile */
    uint64_t sums[3] = {0};
    unsigned dn[5] = {0}, next = 0, band = 0;
    uint64_t seen = 0, sum1 = 0, sum2 = 0, sum99 = 0, sum999 = 0;
    for (unsigned i = first; i <= last; ++i) {
        if (!ws->histogram[i]) continue;
        uint64_t begin = seen;
        seen += ws->histogram[i];
        while (next < 5 && seen > ranks[next]) dn[next++] = i;
        while (band < 3 && seen > centres[band] - radius) {
            sums[band] += band_sum(i, begin, seen, centres[band], radius);
            if (seen <= centres[band] + radius) break;
            ++band;
        }
        if (begin < 2 * tail + tail/5) {
            sum1 += band_sum(i, begin, seen, tail-1, tail/10);
            sum2 += band_sum(i, begin, seen, 2*tail-1, tail/5);
        }
        if (seen > pixels - tail - tail/10) {
            sum99 += band_sum(i, begin, seen, pixels-tail, tail/10);
            sum999 += band_sum(i, begin, seen, pixels-hot, hot/10);
        }
    }
    const uint64_t count = 2*(tail/10)+1;
    unsigned low = (unsigned)round_even(sum1, count);
    AGC_WEIGHTED_STATS current = {
        .first = first, .last = last, .anchors = {dn[0], dn[4]},
        .warm = {dn[1], dn[2], dn[3]}
    };
    for (unsigned i = 0; i < 3; ++i)
        current.quartiles[i] = (unsigned)round_even(sums[i], 2*radius + 1);
    ws->scene_changed = weighted_scene_cut(ws, current.quartiles);
    if (ws->scene_changed) ws->grid.valid = 0;
    unsigned median = current.quartiles[1];
    /* A detached cold patch near 1% must not consume the slope budget
     * across an empty gap. Allow one more P2..median width (at least
     * the noise floor) below P2. Keep exact ranks on tiny inputs. */
    if (pixels >= 100) {
        unsigned p2 = (unsigned)round_even(sum2, 2*(tail/5)+1);
        unsigned room = median - p2;
        if (room < WEIGHTED_NOISE_DN) room = WEIGHTED_NOISE_DN;
        if (p2 > low + room) {
            low = p2 - room;
            sum1 = low * count;
        }
    }
    /* Only the cold/warm split needs a filtered pivot. Leave the endpoints
     * and scene detection on the live quartiles. Keep half a DN of slack
     * and follow one quarter of the remaining motion in either direction. */
    unsigned pivot = (unsigned)round_even(sums[1] * 256U, 2*radius + 1);
    if (!ws->scene_changed && ws->split.high) {
        unsigned prev = ws->split.median_q8;
        if (pivot > prev + 128U) pivot = prev + (pivot - prev - 128U + 3U) / 4U;
        else if (prev > pivot + 128U) pivot = prev - (prev - pivot - 128U + 3U) / 4U;
        else pivot = prev;
    }
    ws->split.median_q8 = pivot;
    current.adaptive[0] = low;
    current.adaptive[1] = median;
    current.adaptive[2] = (unsigned)round_even(sum99, count);
    current.adaptive[3] = (unsigned)round_even(sum999, 2*(hot/10)+1);
    current.span_q14 = (uint32_t)round_even((sum99 - sum1) * DN_Q14, count);
    ws->stats = current;
    ws->stats_valid = 1;
}

enum { HOT_HOLD_MS = 3000, HOT_FADE_MS = 10000 };

/* Redistribute exactly target counts with cumulative rounding. Each
 * product is bounded by UINT32_MAX squared, even for a full histogram. */
static void weighted_rescale_bins(uint32_t *out, const uint32_t *in, unsigned n,
    uint64_t source, uint64_t target, int add)
{
    uint64_t carry = source / 2U;
    for (unsigned i = 0; i < n; ++i) {
        /* carry < source, so a zero bin never changes it. The destination
         * starts as a copy of the live histogram. */
        if (!in[i]) continue;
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
    const unsigned *q = ws->stats.quartiles;
    unsigned width = q[2] - q[0];
    ws->hot_remaining_ms = 0;
    if (first == last || pixels < 100) {
        ws->hot_count = 0;
        return h;
    }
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
            /* Only this inclusive interval belongs to the new reference. */
            memcpy(ws->hot_reference + start, h + start, (last-start+1U)*sizeof(*h));
            ws->hot_stats = ws->stats;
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
    const unsigned end = ws->hot_stats.last;
    memcpy(ws->effective, h, sizeof(ws->effective));
    uint64_t deficit = 0;
    for (unsigned i = start; i <= end; ++i) {
        uint32_t ref = ws->hot_reference[i];
        ws->scratch[i] = ref > h[i] ? ref - h[i] : 0;
        deficit += ws->scratch[i];
    }
    unsigned stop = last < start ? last+1U : start;
    weighted_rescale_bins(ws->effective + first, h + first, stop-first,
        pixels - real, pixels - target, 0);
    weighted_rescale_bins(ws->effective + start, ws->scratch + start,
        end-start+1U, deficit, target - real, 1);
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

    /* Build through last only. Extend the tail after the final slope is known. */
    memset(lut, 0, (first + 1U) * sizeof(*lut));
    if (first == last) return;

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

static uint32_t weighted_gain_limit_q8(const AGC_WEIGHTED_STATS *stats,
    const AGC_WEIGHTED_PARAMS *p)
{
    const uint32_t gain_span = p->gain_limit_high_span_dn;
    uint64_t gain = p->gain_limit_tenths;
    uint64_t divisor = 2550U;
    if (gain_span) {
        uint32_t span = stats->anchors[1] - stats->anchors[0];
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

static inline const uint16_t *weighted_row(const AGC_FRAME_VIEW *frame, unsigned y)
{
    return (const uint16_t *)((const uint8_t *)frame->data + y * frame->stride);
}

static inline unsigned weighted_dn(unsigned sample, AGC_INPUT_FORMAT format)
{
    if (format == AGC_INPUT_BOUNDED_U12) return sample;
    if (format == AGC_INPUT_Q3) sample = (sample + 4U) >> 3;
    return clamp_dn(sample, 0, AGC_WEIGHTED_BINS - 1U);
}

/* Neighboring pixels often hit the same bin. Independent counters let
 * their increments overlap, and the builder reuses this scratch plane. */
static inline __attribute__((always_inline)) void count_bins(AGC_WEIGHTED_WORKSPACE *ws,
    const AGC_FRAME_VIEW *frame, AGC_INPUT_FORMAT format)
{
    const uint32_t paired_width = frame->width & ~1U;
    for (uint32_t y = 0; y < frame->height; ++y) {
        const uint16_t *row = weighted_row(frame, y);
        for (uint32_t x = 0; x < paired_width; x += 2U) {
            ++ws->histogram[weighted_dn(row[x], format)];
            ++ws->scratch[weighted_dn(row[x + 1U], format)];
        }
        if (paired_width != frame->width)
            ++ws->histogram[weighted_dn(row[paired_width], format)];
    }
}

void weighted_histogram(AGC_WEIGHTED_WORKSPACE *ws, const AGC_FRAME_VIEW *frame)
{
    memset(ws->histogram, 0, sizeof(ws->histogram));
    memset(ws->scratch, 0, sizeof(ws->scratch));
    switch (frame->format) {
    case AGC_INPUT_BOUNDED_U12: count_bins(ws, frame, AGC_INPUT_BOUNDED_U12); break;
    case AGC_INPUT_Q3:          count_bins(ws, frame, AGC_INPUT_Q3); break;
    default:                    count_bins(ws, frame, AGC_INPUT_U16); break;
    }
    for (unsigned bin = 0; bin < AGC_WEIGHTED_BINS; ++bin)
        ws->histogram[bin] += ws->scratch[bin];
}

/* Two parallel edges in adjacent 4x4 means must agree in direction.
 * Subtract opposite votes so uncorrelated noise has zero expected score.
 * Block sums are in sixteenths of a RAW12 DN. */
static int weighted_edge_vote(int a, int b)
{
    /* A hard threshold makes faint contours blink as an edge moves
     * between blocks. Ramp the weaker gradient over 0.75..1.75 DN. */
    int weak = abs(a) < abs(b) ? abs(a) : abs(b);
    if (weak <= 12) return 0;
    int weight = weak < 28 ? weak - 12 : 16;
    return (a < 0) == (b < 0) ? weight : -weight;
}

static inline int weighted_row_sum4(const uint16_t *p, AGC_INPUT_FORMAT format)
{
    int sum = 0;
    for (unsigned i = 0; i < 4; ++i)
        sum += weighted_dn(p[i], format);
    return sum;
}

static unsigned weighted_detail_q8(const AGC_FRAME_VIEW *frame)
{
    const unsigned width = frame->width, height = frame->height;
    const AGC_INPUT_FORMAT format = frame->format;
    /* Stagger 8x8 patches in 12x12 cells to cover different edge phases.
     * Only read the central 80% in each dimension, never row padding. */
    unsigned x0 = width / 10U, y0 = height / 10U;
    unsigned nx = (width - 2*x0) / 12U, ny = (height - 2*y0) / 12U;
    unsigned count = 2U * nx * ny;
    if (count < 192U) return 256U;
    int votes = 0;
    uint64_t opposite_energy = 0;
    for (unsigned r = 0; r < ny; ++r) {
        for (unsigned c = 0; c < nx; ++c) {
            unsigned y = y0 + 12*r + 2*(c%3);
            unsigned x = x0 + 12*c + 2*(r%3);
            int sums[4] = {0};
            for (unsigned k = 0; k < 8; ++k) {
                const uint16_t *row = weighted_row(frame, y + k) + x;
                sums[(k/4)*2] += weighted_row_sum4(row, format);
                sums[(k/4)*2+1] += weighted_row_sum4(row + 4, format);
            }
            int horizontal = weighted_edge_vote(sums[0]-sums[1], sums[2]-sums[3]);
            int vertical = weighted_edge_vote(sums[0]-sums[2], sums[1]-sums[3]);
            votes += horizontal + vertical;
            if (horizontal < 0) opposite_energy += horizontal * horizontal;
            if (vertical < 0) opposite_energy += vertical * vertical;
        }
    }
    /* Approximate the random vote spread from the opposite pairs.
     * One square root per sampled job, independent of image size. */
    votes -= (int)sqrt(32.0 * opposite_energy);
    count *= 16U;
    unsigned score = votes > 0 ? (unsigned)(((uint64_t)votes*1000 + count/2)/count) : 0;
    if (score <= 4) return 0;
    return score >= 12 ? 256 : (score-4)*32;
}

/* Use fractional band means for the target and its denominator together.
 * If either endpoint is still slewing, respect the bounded interval. */
static uint32_t adaptive_limit_q8(AGC_WEIGHTED_WORKSPACE *ws, const AGC_WEIGHTED_PARAMS *p,
    unsigned span, const AGC_FRAME_VIEW *frame)
{
    const uint32_t noise_q14 = WEIGHTED_NOISE_DN * DN_Q14;
    uint64_t min = p->adaptive_min_tenths, max = p->adaptive_max_tenths;
    if (span <= WEIGHTED_NOISE_DN) {
        ws->guard_span_q14 = noise_q14;
        ws->detail_age = 0;
        return (uint32_t)round_even(min * 34944U, 85U);
    }

    const uint32_t width = ws->lower_dn == ws->stats.adaptive[0] &&
        ws->upper_dn[0] == ws->stats.adaptive[2] ? ws->stats.span_q14 : span * DN_Q14;
    uint32_t target = p->adaptive_target_span * DN_Q14;
    uint32_t flat = width < 20U * DN_Q14 ? 3U * width : 60U * DN_Q14;
    if (width < 48U * DN_Q14 && target > flat && flat*10U < width*max &&
        min != max && target*10U > width*min) {
        if (ws->scene_changed) ws->detail_age = 0;
        if (ws->detail_age == 1) {
            ws->detail_age = 2;
        } else {
            unsigned goal = weighted_detail_q8(frame);
            ws->detail_q8 = ws->detail_age ? (3*ws->detail_q8 + goal + 2)/4 : goal;
            ws->detail_age = 1;
        }
        uint32_t weight = width <= 24U * DN_Q14 ? 24U * DN_Q14 : 48U * DN_Q14 - width;
        uint64_t reduction = (uint64_t)(target-flat)*(256U-ws->detail_q8)*weight;
        target -= (uint32_t)((reduction + 3072U * DN_Q14) / (6144U * DN_Q14));
    } else {
        ws->detail_age = 0;
    }
    uint64_t numerator = target * 10U;
    if (numerator < min * width) numerator = min * width;
    if (numerator > max * width) numerator = max * width;
    uint64_t denominator = width;
    /* Use the live span for the noise guard so endpoint slew does not
     * delay recovery twice. Ignore the first DN on a rise. */
    const uint32_t upper = (WEIGHTED_FULL_DN + 1U) * DN_Q14;
    uint32_t live = span > WEIGHTED_FULL_DN + 1U ? upper :
        clamp_dn(ws->stats.span_q14, noise_q14, upper);
    ws->guard_span_q14 = ws->scene_changed ? live :
        clamp_dn(ws->guard_span_q14, live - DN_Q14, live);
    if (ws->guard_span_q14 < WEIGHTED_FULL_DN * DN_Q14) {
        /* Here width <= 13 DN. Even 2550 tenths times both Q14 factors
         * and the final 34944 conversion fits in a uint64_t. */
        numerator = min * width * noise_q14 +
            (numerator - min * width) * (ws->guard_span_q14 - noise_q14);
        denominator *= noise_q14;
    }
    uint32_t base = (uint32_t)round_even(numerator * 34944U, denominator * 85U);
    /* In a narrow scene a drop of at least 20% protects against noise.
     * Slew smaller changes and all increases within the same scene. */
    uint32_t previous = ws->tone_slope_limit_q8;
    if (ws->scene_changed || (width < WEIGHTED_FULL_DN * DN_Q14 && base * 5U <= previous * 4U))
        return base;
    uint32_t step = (previous + 31U) / 32U;
    if (step < 128U) step = 128U;
    if (base > previous + step) return previous + step;
    if (previous > base + step) return previous - step;
    return base;
}

/* Follow one quarter of the residual, up to one DN per update. */
static unsigned weighted_follow_q8(unsigned prev, unsigned next)
{
    unsigned diff = next > prev ? next - prev : prev - next;
    unsigned step = diff >= 1024U ? 256U : (diff + 3U) / 4U;
    return next > prev ? prev + step : prev - step;
}

/* A long cold tail (e.g. sky) can take most of the slope budget even
 * when half of the pixels occupy only a few warm DNs. Transfer at most
 * enough to equalize the two halves, without changing the P1..P99 budget. */
static void weighted_split_gain(AGC_WEIGHTED_WORKSPACE *ws, const AGC_WEIGHTED_PARAMS *p,
    uint32_t base, unsigned low, unsigned median, unsigned high)
{
    unsigned pivot = ws->split.median_q8;
    uint32_t previous = ws->split.transfer_q8;
    ws->split.transfer_q8 = 0;
    ws->split.high = 0;
    if (high - median <= WEIGHTED_NOISE_DN || pivot <= (low << 8) || pivot >= (high << 8))
        return;
    unsigned cold = pivot - (low << 8), warm = (high << 8) - pivot;
    const unsigned noise = WEIGHTED_NOISE_DN << 8;
    if (warm <= noise || cold <= 2 * warm) return;

    /* Widths are Q8. Keep the transferred output budget in RAW12 Q8. */
    uint64_t transfer = (uint64_t)base * (cold - warm) / 512U;
    uint64_t ramp = (uint64_t)base * (cold - 2 * warm) / 256U;
    if (transfer > ramp) transfer = ramp;
    if (warm < 2 * noise) transfer = transfer * (warm - noise) / noise;
    uint32_t min = (uint32_t)round_even(p->adaptive_min_tenths * 34944ULL, 85U);
    uint32_t max = (uint32_t)round_even(p->adaptive_max_tenths * 34944ULL, 85U);
    uint64_t give = (uint64_t)(base - min) * cold / 256U;
    uint64_t room = (uint64_t)(max - base) * warm / 256U;
    if (transfer > give) transfer = give;
    if (transfer > room) transfer = room;
    if (!transfer) return;
    /* Ease in a larger transfer but never delay a tighter noise limit. */
    if (!ws->scene_changed && transfer > previous)
        transfer = previous + (transfer - previous + 3U) / 4U;
    ws->split.transfer_q8 = (uint32_t)transfer;
    ws->split.low = low;
    ws->split.high = high;
    ws->split.cold_q8 = base - (uint32_t)round_even(transfer * 256U, cold);
    ws->split.warm_q8 = base + (uint32_t)round_even(transfer * 256U, warm);
    /* The one step crossing the pivot contains a fraction of each slope. */
    unsigned fraction = pivot & 255U;
    ws->split.boundary_q8 = (ws->split.cold_q8 * fraction +
        ws->split.warm_q8 * (256U - fraction) + 128U) >> 8;
}

/* Both passes use the same Q8 room. Only redistribution above the
 * smoothed P99 is halved, never the original step or highlight cap. */
static inline uint32_t weighted_room_q8(unsigned dn, unsigned p99, uint32_t room)
{
    return dn > p99 ? room / 2U : room;
}

/* Extra gain at the centre of a DN step, in Q8. Strict tests skip
 * collapsed percentile intervals, including a flat hot plateau. */
static inline unsigned weighted_boost_gain(const AGC_WEIGHTED_WORKSPACE *ws, unsigned i)
{
    const unsigned x = (i << 8) - 128U;
    const unsigned *q = ws->warm_q8;
    unsigned p99 = ws->upper_dn[0] << 8, top = ws->upper_dn[1] << 8;
    if (x <= q[0]) return 0;
    if (x < q[1]) return 64U * (x - q[0]) / (q[1] - q[0]);
    if (x < q[2]) return 64U + 128U * (x - q[1]) / (q[2] - q[1]);
    if (x < p99) return 192U;
    if (x < top) return 90U + 102U * (top - x) / (top - p99);
    /* Fade out over 8 DN, independent of isolated maximum pixels. */
    return x < top + 2048U ? 90U * (top + 2048U - x) / 2048U : 0;
}

static inline void weighted_limit_steps(AGC_WEIGHTED_WORKSPACE *ws, uint32_t base,
    unsigned start, unsigned end, unsigned low, unsigned high, uint64_t budget, uint64_t capacity, unsigned guard, uint32_t maximum)
{
    /* Carry the division remainder across bins. The final remainder is zero,
     * so all budget is spent and no step can exceed its integer Q8 capacity.
     * budget <= 4095*256 and each product is below 2^40. */
    uint16_t *lut = ws->lut;
    uint64_t remainder = 0;
    /* Keep only the preceding unmodified sample while writing in place. */
    uint32_t output = 0, previous = lut[start];
    /* CDF construction is over. Reuse its temporary planes, preserving
     * the native histogram and the separate Hot Memory reference. */
    uint32_t *curve = ws->effective, *extra = ws->scratch;
    const uint32_t full = WEIGHTED_RAW12_MAX_Q8;
    const uint32_t target = full * 220U / 255U;
    uint64_t available = 0;
    unsigned first = 0;
    for (unsigned i = start + 1U; i <= end; ++i) {
        uint32_t cap = weighted_step_cap(ws, i, base);
        uint32_t step = (lut[i] - previous) * 256U;
        previous = lut[i];
        if (step > cap) step = cap;
        if (budget && i > low && i <= high && step < cap) {
            uint32_t room = weighted_room_q8(i, ws->upper_dn[0], cap - step);
            if (budget == capacity) {
                step += room;
            } else {
                uint64_t numerator = budget * room + remainder;
                step += (uint32_t)(numerator / capacity);
                remainder = numerator % capacity;
            }
        }
        if (guard && i > (ws->warm_q8[0] >> 8) && i <= high + 8U) {
            if (!first) first = i;
            unsigned gain = weighted_boost_gain(ws, i);
            uint32_t room = maximum > cap ? maximum - cap : 0;
            uint32_t requested = (step * gain) >> 8;
            if (room > requested) room = requested;
            extra[i] = (room * guard) >> 8;
            available += extra[i];
        }
        output += step;
        if (first) curve[i] = output;
        lut[i] = (uint16_t)((output + 128U) >> 8);
    }
    uint32_t prior = ws->boost_q8;
    ws->boost_q8 = 0;
    if (available && curve[high] < target && output < full) {
        /* Reserve the unmodified tail. Include the taper in the same budget. */
        uint32_t add = target - curve[high];
        if (add > full - output) add = full - output;
        if (add > available) add = (uint32_t)available;
        /* Ease in extra contrast, but honor shrinking headroom immediately. */
        if (!ws->scene_changed && add > prior)
            add = prior + (add - prior + 3U) / 4U;
        ws->boost_q8 = add;
        ws->boost_first = first;
        ws->boost_last = end < high + 8U ? end : high + 8U;
        uint32_t shift = 0;
        remainder = 0;
        for (unsigned i = first; i <= ws->boost_last; ++i) {
            uint64_t numerator = (uint64_t)add * extra[i] + remainder;
            uint32_t inc = (uint32_t)(numerator / available);
            remainder = numerator % available;
            shift += inc;
            extra[i] = weighted_step_cap(ws, i, base) + inc;
            lut[i] = (uint16_t)((curve[i] + shift + 128U) >> 8);
        }
        for (unsigned i = ws->boost_last + 1U; i <= end; ++i)
            lut[i] = (uint16_t)((curve[i] + shift + 128U) >> 8);
    }
    for (unsigned i = end + 1U; i < AGC_WEIGHTED_BINS; ++i) lut[i] = lut[end];
}

static uint32_t weighted_adaptive_lut(AGC_WEIGHTED_WORKSPACE *ws,
    const AGC_WEIGHTED_PARAMS *p, unsigned first, unsigned last,
    const AGC_FRAME_VIEW *frame)
{
    /* Hot Memory supplies CDF counts only for Adaptive Gain. Follow live
     * percentiles so a brief hot object cannot keep moving the endpoints
     * after it leaves the frame. Preserve the normal endpoint slew. */
    unsigned bounds[4];
    memcpy(bounds, ws->stats.adaptive, sizeof(bounds));
    unsigned low = bounds[0];
    if (!ws->scene_changed && bounds[2] - low >= 12U) {
        unsigned prev = ws->lower_dn;
        unsigned step = (bounds[2] - low) / 64U + 1U;
        if (low > prev + step) low = prev + step;
        else if (prev > low + step) low = prev - step;
        low = clamp_dn(low, ws->stats.first, bounds[1]);
    }
    ws->lower_dn = low;
    /* Slew both upper endpoints together, keeping P99 <= P99.9. */
    for (unsigned i = 2; i < 4; ++i) {
        unsigned prev = ws->upper_dn[i-2];
        if (!ws->scene_changed && prev > low && bounds[2] - low >= 12U) {
            unsigned step = (prev - low) / 64U + 1U;
            if (bounds[i] > prev + step) bounds[i] = prev + step;
            else if (prev > bounds[i] + step) bounds[i] = prev - step;
            if (bounds[i] < bounds[i-1]) bounds[i] = bounds[i-1];
        }
        ws->upper_dn[i-2] = bounds[i];
    }
    /* Project onto ordered knots after slewing the upper endpoints. */
    unsigned lower = bounds[1] << 8;
    for (unsigned k = 0; k < 3; ++k) {
        unsigned next = ws->stats.warm[k] << 8;
        if (!ws->scene_changed && bounds[2] - low >= 12U)
            next = weighted_follow_q8(ws->warm_q8[k], next);
        lower = ws->warm_q8[k] = clamp_dn(next, lower, bounds[2] << 8);
    }
    const unsigned high = bounds[3];
    unsigned span = bounds[2] - low;
    uint32_t base = adaptive_limit_q8(ws, p, span, frame);
    weighted_split_gain(ws, p, base, low, bounds[1], bounds[2]);
    /* CDF is constant outside the populated range. Include the full
     * redistribution interval even while the previous tail is fading. */
    unsigned start = first < low ? first : low;
    unsigned end = last > high ? last : high;
    /* A fading or slew-limited hot endpoint can exceed the current CDF.
     * Extend only those bins read by the two redistribution passes. */
    for (unsigned i = last + 1U; i <= end; ++i) ws->lut[i] = ws->lut[last];
    uint64_t capacity = 0, excess = 0;
    for (unsigned i = start + 1U; i <= end; ++i) {
        uint32_t cap = weighted_step_cap(ws, i, base);
        int inside = i > low && i <= high;
        uint32_t step = (ws->lut[i] - ws->lut[i - 1U]) * 256U;
        if (step > cap) excess += step - cap;
        else if (inside) capacity += weighted_room_q8(i, ws->upper_dn[0], cap - step);
    }

    uint64_t budget = excess < capacity ? excess : capacity;
    /* Ramp across 24..34 DN. Fade the existing flat-scene protection
     * out across 36..48 DN so leaving the detail sampler is continuous. */
    unsigned guard = span <= 24U ? 0U : span >= 34U ? 256U : (span - 24U) * 256U / 10U;
    if (high - bounds[1] <= 6U || ws->warm_q8[0] >= (high << 8)) guard = 0;
    if (guard && ws->detail_age) {
        unsigned fade = span <= 36U ? 12U : 48U - span;
        guard = guard * (256U - (256U - ws->detail_q8) * fade / 12U) >> 8;
    }
    uint32_t maximum = (uint32_t)round_even(p->adaptive_max_tenths * 34944ULL, 85U);
    weighted_limit_steps(ws, base, start, end, low, high, budget, capacity, guard, maximum);
    return base;
}

int agc_weighted_build_lut_u12(const uint16_t *input, size_t input_stride,
    uint32_t width, uint32_t height, AGC_WEIGHTED_WORKSPACE *ws, const AGC_WEIGHTED_PARAMS *p)
{
    if (!ws || !weighted_frame_layout_valid(input, input_stride, width, height) ||
        (uint64_t)width * height > UINT32_MAX || agc_weighted_validate_params(p))
        return -1;
    const AGC_FRAME_VIEW frame = {input, input_stride, width, height, AGC_INPUT_U16};
    weighted_histogram(ws, &frame);
    weighted_lut_from_histogram(ws, &frame, p);
    return 0;
}

void weighted_lut_from_histogram(AGC_WEIGHTED_WORKSPACE *ws, const AGC_FRAME_VIEW *frame,
    const AGC_WEIGHTED_PARAMS *p)
{
    const unsigned width = frame->width, height = frame->height;
    uint32_t i, first = 0, last = AGC_WEIGHTED_BINS - 1U;
    uint64_t pixels = (uint64_t)width * height;
    if (ws->last_width != width || ws->last_height != height ||
        !weighted_history_matches(&ws->last_params, p))
        agc_weighted_state_reset(ws);

    /* The validated, nonempty frame always contributes to at least one bin. */
    while (!ws->histogram[first]) ++first;
    while (!ws->histogram[last]) --last;
    weighted_measure(ws, first, last, pixels);
    uint32_t limit_q8 = !p->adaptive_gain_enable && p->gain_limit_tenths
        ? weighted_gain_limit_q8(&ws->stats, p) : WEIGHTED_RAW12_MAX_Q8;
    const uint32_t *mapping = ws->histogram;
    if (p->hot_memory_enable) {
        struct timespec ts;
        if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0)
            mapping = weighted_hot_memory(ws, first, last, pixels,
                (uint64_t)ts.tv_sec * 1000U + ts.tv_nsec / 1000000U);
        else
            agc_weighted_state_reset(ws);
        if (mapping != ws->histogram) {
            while (!mapping[first]) ++first;
            if (ws->hot_stats.last > last) last = ws->hot_stats.last;
            while (!mapping[last]) --last;
        }
    }
    if (mapping != ws->histogram && !p->adaptive_gain_enable &&
        p->gain_limit_tenths && p->gain_limit_high_span_dn) {
        uint32_t held = weighted_gain_limit_q8(&ws->hot_stats, p);
        limit_q8 = weighted_hot_fade(ws, held, limit_q8);
    }
    uint32_t unique = 0;
    if (p->clip_tenths)
        for (i = first; i <= last; ++i) unique += mapping[i] != 0;
    weighted_build_lut(ws->lut, ws->scratch, p, mapping, pixels, first, last, unique);

    ws->boost_first = ws->boost_last = 0;
    ws->adaptive_caps_valid = p->adaptive_gain_enable;
    if (ws->adaptive_caps_valid) {
        limit_q8 = weighted_adaptive_lut(ws, p, first, last, frame);
    } else if (limit_q8 < WEIGHTED_RAW12_MAX_Q8) {
        ws->split.high = 0;
        weighted_limit_steps(ws, limit_q8, first, last, 0, 0, 0, 0, 0, 0);
    } else {
        for (i = last + 1U; i < AGC_WEIGHTED_BINS; ++i) ws->lut[i] = ws->lut[last];
    }
    ws->tone_slope_limit_q8 = limit_q8;
    ws->last_params = *p;
    ws->last_width = width;
    ws->last_height = height;
}
