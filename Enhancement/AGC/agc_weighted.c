/* Ported from Tiffany_thermal/agc_weighted.c; specialized for NT533 RAW12.
 * Fixed: 4096 native RAW12 bins, populated-bin redistribution, global mapping,
 * output brightness stabilization.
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
static int weighted_history_matches(const AGC_WEIGHTED_PARAMS *a, const AGC_WEIGHTED_PARAMS *b) {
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

/* Zero-based inclusive rank windows. Intersect each populated bin with
 * the window so a tied DN contributes only its actual in-window count. */
static uint64_t band_sum(unsigned dn, uint64_t left, uint64_t right,
    uint64_t rank, uint64_t radius)
{
    if (left < rank - radius) left = rank - radius;
    if (right > rank + radius + 1U) right = rank + radius + 1U;
    return left < right ? (right - left) * dn : 0;
}

static void weighted_measure(AGC_WEIGHTED_WORKSPACE *ws, unsigned first,
    unsigned last, uint64_t pixels)
{
    const uint64_t tail = pixels >= 100 ? pixels / 100 : 1;
    const uint64_t hot = pixels >= 1000 ? pixels / 1000 : 1;
    const uint64_t t85 = pixels * 15 / 100, t90 = pixels / 10, t97 = pixels * 3 / 100;
    const uint64_t ranks[] = {tail-1, pixels/4, (pixels-1)/2, pixels/2,
                             pixels*3/4, pixels-(t85 ? t85 : 1), pixels-(t90 ? t90 : 1),
                             pixels-(t97 ? t97 : 1), pixels-tail};
    unsigned dn[9] = {0}, next = 0;
    uint64_t seen = 0, sum1 = 0, sum2 = 0, sum99 = 0, sum999 = 0;
    for (unsigned i = first; i <= last; ++i) {
        if (!ws->histogram[i]) continue;
        uint64_t begin = seen;
        seen += ws->histogram[i];
        while (next < 9 && seen > ranks[next]) dn[next++] = i;
        if (begin < 2 * tail + tail/5) {
            sum1 += band_sum(i, begin, seen, tail-1, tail/10);
            sum2 += band_sum(i, begin, seen, 2*tail-1, tail/5);
        }
        if (seen > pixels - tail - tail/10) {
            sum99 += band_sum(i, begin, seen, pixels-tail, tail/10);
            sum999 += band_sum(i, begin, seen, pixels-hot, hot/10);
        }
    }
    unsigned low = (unsigned)round_even(sum1, 2*(tail/10)+1);
    /* A detached cold patch near 1% must not consume the slope budget
     * across an empty gap. Allow one more P2..median width (at least
     * the noise floor) below P2. Keep exact ranks on tiny inputs. */
    if (pixels >= 100) {
        unsigned p2 = (unsigned)round_even(sum2, 2*(tail/5)+1);
        unsigned room = dn[2] - p2;
        if (room < 6U) room = 6U;
        if (p2 > low + room) low = p2 - room;
    }
    AGC_WEIGHTED_STATS current = {
        .first = first, .last = last,
        .quartiles = {dn[1], dn[3], dn[4]}, .anchors = {dn[0], dn[8]},
        .warm = {dn[5], dn[6], dn[7]},
        .adaptive = {low, dn[2], (unsigned)round_even(sum99, 2*(tail/10)+1),
                     (unsigned)round_even(sum999, 2*(hot/10)+1)}
    };
    /* A moving upper tail alone does not establish a scene cut. */
    unsigned moved = 0;
    if (ws->stats_valid)
        for (unsigned i = 0; i < 3; ++i)
            moved += abs((int)current.quartiles[i] - (int)ws->stats.quartiles[i]) > 6;
    ws->scene_changed = !ws->stats_valid || moved >= 2 ||
        abs((int)current.quartiles[2] - (int)current.quartiles[0] -
            (int)ws->stats.quartiles[2] + (int)ws->stats.quartiles[0]) > 12;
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

static uint32_t clamp_dn(uint32_t dn, uint32_t first, uint32_t last)
{
    return dn < first ? first : dn > last ? last : dn;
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

static inline int weighted_row_sum4(const uint16_t *p)
{
    int sum = 0;
    for (unsigned i = 0; i < 4; ++i)
        sum += p[i] > 4095U ? 4095U : p[i];
    return sum;
}

static unsigned weighted_detail_q8(const uint16_t *input, size_t stride,
    unsigned width, unsigned height)
{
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
                const uint16_t *row = (const uint16_t *)((const uint8_t *)input +
                    (size_t)(y+k)*stride) + x;
                sums[(k/4)*2] += weighted_row_sum4(row);
                sums[(k/4)*2+1] += weighted_row_sum4(row+4);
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

/* Compute the detail-adjusted target and noise guard in one place.
 * Keep integer target rounding before the gain clamp and Q8 conversion. */
static uint32_t adaptive_limit_q8(AGC_WEIGHTED_WORKSPACE *ws, const AGC_WEIGHTED_PARAMS *p,
    unsigned span, const uint16_t *input, size_t stride, unsigned width, unsigned height)
{
    const unsigned noise_dn = 6U;
    uint64_t min = p->adaptive_min_tenths, max = p->adaptive_max_tenths;
    if (span <= noise_dn) {
        ws->detail_age = 0;
        return (uint32_t)round_even(min * 34944U, 85U);
    }

    unsigned target = p->adaptive_target_span;
    unsigned flat = span < 20 ? 3 * span : 60;
    if (span < 48 && target > flat && flat*10 < span*max &&
        min != max && target*10 > span*min) {
        if (ws->scene_changed) ws->detail_age = 0;
        if (ws->detail_age == 1) {
            ws->detail_age = 2;
        } else {
            unsigned goal = weighted_detail_q8(input, stride, width, height);
            ws->detail_q8 = ws->detail_age ? (3*ws->detail_q8 + goal + 2)/4 : goal;
            ws->detail_age = 1;
        }
        unsigned weight = span <= 24 ? 24 : 48-span;
        target -= ((target-flat)*(256-ws->detail_q8)*weight + 3072)/6144;
    } else {
        ws->detail_age = 0;
    }
    uint64_t numerator = target * 10U;
    if (numerator < min * span) numerator = min * span;
    if (numerator > max * span) numerator = max * span;
    uint64_t denominator = span;
    if (span < 2U * noise_dn) {
        numerator = min * span * noise_dn + (numerator - min * span) * (span - noise_dn);
        denominator *= noise_dn;
    }
    return (uint32_t)round_even(numerator * 34944U, denominator * 85U);
}

/* A long cold tail (e.g. sky) can take most of the slope budget even
 * when half of the pixels occupy only a few warm DNs. Transfer at most
 * enough to equalize the two halves, without changing the P1..P99 budget. */
static void weighted_split_gain(AGC_WEIGHTED_WORKSPACE *ws, const AGC_WEIGHTED_PARAMS *p,
    uint32_t base, unsigned low, unsigned median, unsigned high)
{
    unsigned cold = median - low, warm = high - median;
    ws->split.high = 0;
    if (warm <= 6 || cold <= 2 * warm) return;

    /* Ramp from zero at 2:1 to full at 3:1. Reuse the 6..12 DN noise guard. */
    uint64_t transfer = (uint64_t)base * (cold - warm) / 2;
    uint64_t ramp = (uint64_t)base * (cold - 2 * warm);
    if (transfer > ramp) transfer = ramp;
    if (warm < 12) transfer = transfer * (warm - 6) / 6;
    uint32_t min = (uint32_t)round_even(p->adaptive_min_tenths * 34944ULL, 85U);
    uint32_t max = (uint32_t)round_even(p->adaptive_max_tenths * 34944ULL, 85U);
    uint64_t give = (uint64_t)(base - min) * cold;
    uint64_t room = (uint64_t)(max - base) * warm;
    if (transfer > give) transfer = give;
    if (transfer > room) transfer = room;
    if (!transfer) return;
    ws->split.low = low;
    ws->split.median = median;
    ws->split.high = high;
    ws->split.cold_q8 = base - (uint32_t)round_even(transfer, cold);
    ws->split.warm_q8 = base + (uint32_t)round_even(transfer, warm);
}

static inline uint32_t weighted_step_cap(const AGC_WEIGHTED_WORKSPACE *ws,
    unsigned i, uint32_t base)
{
    if (i > ws->split.high || i <= ws->split.low) return base;
    return i <= ws->split.median ? ws->split.cold_q8 : ws->split.warm_q8;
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
    const uint16_t *input, size_t stride, unsigned width, unsigned height)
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
    /* Follow one quarter of each residual, up to one DN per update.
     * Project onto ordered knots after slewing the upper endpoints. */
    unsigned lower = bounds[1] << 8;
    for (unsigned k = 0; k < 3; ++k) {
        unsigned next = ws->stats.warm[k] << 8;
        if (!ws->scene_changed && bounds[2] - low >= 12U) {
            unsigned prev = ws->warm_q8[k];
            unsigned diff = next > prev ? next - prev : prev - next;
            unsigned step = diff >= 1024U ? 256U : (diff + 3U) / 4U;
            next = next > prev ? prev + step : prev - step;
        }
        lower = ws->warm_q8[k] = clamp_dn(next, lower, bounds[2] << 8);
    }
    const unsigned high = bounds[3];
    unsigned span = bounds[2] - low;
    uint32_t base = adaptive_limit_q8(ws, p, span, input, stride, width, height);
    /* Limit base-gain drift on consecutive updates of the same scene.
     * Always honor the narrow-scene noise guard immediately. */
    if (!ws->scene_changed && bounds[2] - low >= 12U) {
        uint32_t previous = ws->tone_slope_limit_q8;
        uint32_t step = (previous + 31U) / 32U;
        if (step < 128U) step = 128U;
        if (base > previous + step) base = previous + step;
        else if (previous > base + step) base = previous - step;
    }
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
        limit_q8 = weighted_adaptive_lut(ws, p, first, last, input, input_stride, width, height);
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
    return 0;
}

static int apply_lut(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS], int q3);

int agc_weighted_apply_lut_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS])
{
    return apply_lut(input, input_stride, output, output_stride, width, height, lut, 0);
}

int agc_weighted_apply_lut_q3(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS])
{
    return apply_lut(input, input_stride, output, output_stride, width, height, lut, 1);
}

static int apply_lut(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS], int q3)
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
            if (!q3) {
                out[x] = lut[pixel > 4095U ? 4095U : pixel];
            } else {
                /* Interpolate before quantizing the exported AGC output. */
                unsigned i = pixel >> 3, f = pixel & 7U;
                out[x] = i >= 4095U ? lut[4095] :
                    (uint16_t)(((8U - f) * lut[i] + f * lut[i + 1] + 4U) >> 3);
            }
        }
    }
    return 0;
}

/* Display-only Mode 4, with history in Q4 DN before tone offset/gain.
 * Between 1.5 and 5.5 DN, ramp the current weight up to 256/256. */
enum { NR_STILL = 24, NR_MOTION = 88 };

static inline uint16_t display_temporal_q4(unsigned current, unsigned old, unsigned history_q8)
{
    int diff = (int)current - (int)old;
    unsigned delta = (unsigned)abs(diff);
    if (delta > NR_MOTION) delta = NR_MOTION;
    unsigned ramp = delta > NR_STILL ? delta - NR_STILL : 0;
    unsigned weight = (256U - history_q8) + ((history_q8 * ramp) >> 6);
    int residual = (int)(delta - ((delta * weight + 128U) >> 8));
    return (uint16_t)((int)current + (diff > 0 ? -residual : residual));
}

#ifdef AGC_WEIGHTED_TONE_NEON
static inline uint16x8_t display_temporal_q4x8(uint16x8_t current, uint16x8_t old, unsigned history_q8)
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
#endif

static inline __attribute__((always_inline)) int weighted_prepare_tone_u12(const uint16_t *input,
    size_t input_stride, uint16_t *output, uint32_t width, uint32_t height,
    const AGC_WEIGHTED_TONE *tone, uint16_t *job_input, uint16_t *history, int valid, unsigned history_q8, int input_q3)
{
    if (!output || !tone || tone->input_offset_dn > 4095U || tone->input_gain_shift > 11U ||
        !weighted_frame_layout_valid(input, input_stride, width, height) ||
        (input == output && input_stride != width * sizeof(*output)))
        return -1;

    const unsigned shift = tone->input_gain_shift;
    const uint16_t offset = tone->input_offset_dn << 4;
    const uint16_t packed_limit = 4095U << 4;
#ifdef AGC_WEIGHTED_TONE_NEON
    const uint16x8_t offsets = vdupq_n_u16(offset);
    const uint16x8_t packed_limits = vdupq_n_u16(packed_limit);
    const int16x8_t shifts = vdupq_n_s16((int16_t)shift);
#endif
    for (uint32_t y = 0; y < height; ++y) {
        const uint16_t *row = (const uint16_t *)((const uint8_t *)input + y * input_stride);
        size_t row_index = (size_t)y * width;
        uint16_t *dst = output + row_index;
        uint16_t *job_row = job_input ? job_input + row_index : NULL;
        uint16_t *prev = history ? history + row_index : NULL;
        uint32_t x = 0;
#ifdef AGC_WEIGHTED_TONE_NEON
        for (; width - x >= 8U; x += 8U) {
            uint16x8_t raw = vld1q_u16(row + x);
            uint16x8_t pixels = input_q3 ?
                vshlq_n_u16(vminq_u16(raw, vdupq_n_u16(4095U << 3)), 1) :
                vshlq_n_u16(vminq_u16(raw, vdupq_n_u16(4095)), 4);
            /* Statistics and exports stay independent of display NR. */
            if (job_row) vst1q_u16(job_row + x, input_q3 ? vrshrq_n_u16(pixels, 4) : raw);
            if (prev) {
                if (valid) pixels = display_temporal_q4x8(pixels, vld1q_u16(prev + x), history_q8);
                vst1q_u16(prev + x, pixels);
            }
            pixels = vqsubq_u16(pixels, offsets);
            vst1q_u16(dst + x, vminq_u16(vqshlq_u16(pixels, shifts), packed_limits));
        }
#endif
        for (; x < width; ++x) {
            uint16_t raw = row[x];
            uint16_t pixel = input_q3 ?
                (uint16_t)((raw > 32760U ? 32760U : raw) << 1) :
                (uint16_t)((raw > 4095U ? 4095U : raw) << 4);
            if (job_row) job_row[x] = input_q3 ? (uint16_t)((pixel + 8U) >> 4) : raw;
            if (prev) {
                if (valid) pixel = display_temporal_q4(pixel, prev[x], history_q8);
                prev[x] = pixel;
            }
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
    return weighted_prepare_tone_u12(input, input_stride, output, width, height, tone, NULL, NULL, 0, 0, 0);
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

static void weighted_tone_sample_nodes(const uint16_t *lut, AGC_WEIGHTED_TONE *tone, double *samples)
{
    const double raw_per_input_dn = 1.0 / (1U << tone->input_gain_shift);
    for (unsigned i = 0; i < AGC_WEIGHTED_TONE_NODES; ++i) {
        samples[i] = weighted_tone_sample(lut, weighted_tone_knot(i),
            tone->input_offset_dn, raw_per_input_dn);
        tone->nodes[i] = (uint16_t)lround(samples[i]);
    }
}


static inline uint32_t weighted_final_cap(const AGC_WEIGHTED_WORKSPACE *ws, unsigned i)
{
    if (ws->boost_first && i >= ws->boost_first && i <= ws->boost_last)
        return ws->scratch[i];
    return weighted_step_cap(ws, i, ws->tone_slope_limit_q8);
}

/* Only the portion of the ISP interval within RAW12 can contribute. */
static unsigned adaptive_node_budget(const AGC_WEIGHTED_WORKSPACE *ws,
    const AGC_WEIGHTED_TONE *tone, unsigned index)
{
    unsigned scale = 1U << tone->input_gain_shift;
    unsigned begin = weighted_tone_knot(index - 1U), end = weighted_tone_knot(index);
    unsigned last = (4095U - tone->input_offset_dn) * scale;
    if (end > last) end = last;
    if (end <= begin) return 0;
    uint32_t cap = ws->tone_slope_limit_q8;
    if (ws->boost_first) {
        unsigned first = tone->input_offset_dn + begin / scale + 1U;
        unsigned final = tone->input_offset_dn + (end + scale - 1U) / scale;
        cap = weighted_final_cap(ws, first);
        for (unsigned i = first + 1U; i <= final; ++i) {
            uint32_t limit = weighted_final_cap(ws, i);
            if (limit < cap) cap = limit;
        }
    } else if (ws->split.high) {
        /* A single linear ISP segment must respect every DN it spans. */
        unsigned start = tone->input_offset_dn * scale + begin;
        unsigned stop = tone->input_offset_dn * scale + end;
        if (start < ws->split.median * scale && stop > ws->split.low * scale)
            cap = ws->split.cold_q8;
        else if (start >= ws->split.median * scale && stop <= ws->split.high * scale)
            cap = ws->split.warm_q8;
    }
    return (unsigned)((uint64_t)(end - begin) * cap / (scale * 256U));
}

/* Apply the same integer bounds before scoring either sampling grid and
 * after rounding the fitted curve, including the zero-cost fast path. */
static void weighted_bound_nodes(AGC_WEIGHTED_TONE *tone, unsigned *budgets,
    const AGC_WEIGHTED_WORKSPACE *compute)
{
    if (!budgets) return;
    for (unsigned i = 1; i < AGC_WEIGHTED_TONE_NODES; ++i) {
        unsigned low = tone->nodes[i - 1U];
        if (compute) budgets[i-1U] = adaptive_node_budget(compute, tone, i);
        unsigned high = low + budgets[i-1U];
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
    const unsigned anchors[2], uint64_t pixels, const unsigned *budgets, double *values)
{
    /* Each sample touches two neighboring knots. P1/P99 receive extra weight
     * so sparse black/white regions also influence the constrained fit. */
    double diagonal[AGC_WEIGHTED_TONE_NODES], rhs[AGC_WEIGHTED_TONE_NODES];
    double adjacent[AGC_WEIGHTED_TONE_NODES - 1U] = {0};
    double maximum_step[AGC_WEIGHTED_TONE_NODES - 1U];
    const double prior = fmax(1.0, pixels / 65536.0);
    const double raw_per_input_dn = 1.0 / (1U << tone->input_gain_shift);
    const double q8_to_input_slope = raw_per_input_dn / 256.0;
    const unsigned max_dn = AGC_WEIGHTED_BINS - 1U;
    for (unsigned i = 0; i < AGC_WEIGHTED_TONE_NODES; ++i) {
        diagonal[i] = prior;
        rhs[i] = prior * values[i];
        if (i) {
            unsigned span = weighted_tone_knot(i) - weighted_tone_knot(i - 1U);
            maximum_step[i - 1U] = budgets
                ? budgets[i-1U]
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
    /* Keep unrounded priors separate from integer, slope-bounded nodes.
     * The fitter updates the winning sample array in place. */
    double samples[2][AGC_WEIGHTED_TONE_NODES];
    double *values = samples[0];
    weighted_tone_sample_nodes(lut, &sampled, values);
    /* Budgets depend on the grid and current caps only. Reuse the
     * winning grid's exact integer bounds for fitting and rounding. */
    unsigned limits[2][AGC_WEIGHTED_TONE_NODES - 1U];
    unsigned *budgets = ws->adaptive_caps_valid ? limits[0] : NULL;
    weighted_bound_nodes(&sampled, budgets, ws);

    double sampled_cost = weighted_tone_cost(ws, lut, &sampled, first, last, anchors, pixels);
    /* Compare the full-range grid with half its gain, which places more of
     * the observed data in the denser left-hand ISP grid. */
    if (sampled.input_gain_shift && sampled_cost > 0.0) {
        AGC_WEIGHTED_TONE dense = sampled;
        --dense.input_gain_shift;
        weighted_tone_sample_nodes(lut, &dense, samples[1]);
        unsigned *dense_limits = ws->adaptive_caps_valid ? limits[1] : NULL;
        weighted_bound_nodes(&dense, dense_limits, ws);
        double dense_cost = weighted_tone_cost(ws, lut, &dense, first, last, anchors, pixels);
        if (dense_cost < sampled_cost) {
            sampled = dense;
            budgets = dense_limits;
            values = samples[1];
            sampled_cost = dense_cost;
        }
    }
    *cost = sampled_cost;
    if (sampled_cost == 0.0) return sampled;
    AGC_WEIGHTED_TONE fitted = sampled;
    weighted_fit_tone(ws, lut, &fitted, first, last, anchors, pixels, budgets, values);
    weighted_bound_nodes(&fitted, budgets, NULL);
    double fitted_cost = weighted_tone_cost(ws, lut, &fitted, first, last, anchors, pixels);
    if (fitted_cost >= sampled_cost) return sampled;
    *cost = fitted_cost;
    return fitted;
}

static AGC_WEIGHTED_TONE weighted_build_tone(const AGC_WEIGHTED_WORKSPACE *ws, const uint16_t *lut,
    uint64_t pixels)
{
    AGC_WEIGHTED_TONE sampled = {0};
    unsigned dns[4];
    if (!ws->stats_valid) {
        /* Percentile Linear has its own statistics and history. */
        uint64_t tail = pixels >= 100 ? pixels / 100 : 1;
        const uint64_t ranks[] = {0, tail - 1U, pixels - tail, pixels - 1U};
        histogram_rank_dns(ws->histogram, 0, ranks, 4, dns);
    }
    unsigned first = ws->stats_valid ? ws->stats.first : dns[0];
    unsigned last = ws->stats_valid ? ws->stats.last : dns[3];
    unsigned anchors[2] = {
        ws->stats_valid ? ws->stats.anchors[0] : dns[1],
        ws->stats_valid ? ws->stats.anchors[1] : dns[2]
    };
    if (ws->adaptive_caps_valid)
        anchors[0] = clamp_dn(ws->lower_dn, first, anchors[1]);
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
    int display_valid;
    unsigned nr_history_q8;
    int input_q3;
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
    uint16_t input[]; /* job copy followed by RAW-thread-only display history */
};

/* One brightness anchor per worker. Never blend a previous scene into the CDF. */
typedef struct {
    int valid;
    double raw_mean, gray_mean;
} WEIGHTED_BRIGHTNESS;

static int weighted_brightness_bias(WEIGHTED_BRIGHTNESS *anchor, const uint32_t *histogram,
    uint64_t pixels, const uint16_t *lut, unsigned first)
{
    /* Use the actual scene, never the synthetic Hot Memory counts. Trim
     * exactly floor(2%) per tail, including partial boundary bins. */
    uint64_t trim = pixels / 50U, end = pixels - trim, seen = 0;
    uint64_t raw_sum = 0, lut_sum = 0;
    for (unsigned i = first; i < AGC_WEIGHTED_BINS && seen < end; ++i) {
        if (!histogram[i]) continue;
        uint64_t left = seen > trim ? seen : trim;
        seen += histogram[i];
        uint64_t right = seen < end ? seen : end;
        if (right <= left) continue;
        uint64_t count = right - left;
        raw_sum += count * i;
        lut_sum += count * lut[i];
    }
    double n = (double)(pixels - 2 * trim);
    double raw = raw_sum / n;
    double gray = lut_sum / (16.0 * n);
    if (!anchor->valid || fabs(raw - anchor->raw_mean) > 6.0) {
        *anchor = (WEIGHTED_BRIGHTNESS){1, raw, gray};
        return 0;
    }

    anchor->raw_mean += (raw - anchor->raw_mean) / 16.0;
    /* Hold only the gray reference inside the deadband. Still apply the
     * bias below to cancel jitter. Ramp smoothly to normal tracking at 2 Gray. */
    double delta = gray - anchor->gray_mean;
    double magnitude = fabs(delta);
    if (magnitude >= 2.0)
        anchor->gray_mean += delta / 16.0;
    else if (magnitude > 0.5)
        anchor->gray_mean += delta * (magnitude - 0.5) / 24.0;

    /* Only shift brightness. One Gray is 16 LUT codes, so +/-8 is +/-128. */
    int bias = (int)lround((anchor->gray_mean - gray) * 16.0);
    return bias > 128 ? 128 : bias < -128 ? -128 : bias;
}

static void weighted_stabilize(WEIGHTED_BRIGHTNESS *anchor, const uint32_t *histogram,
    uint64_t pixels, const uint16_t *lut, unsigned first, uint16_t *out)
{
    int bias = weighted_brightness_bias(anchor, histogram, pixels, lut, first);
    if (!bias) {
        if (out != lut) memcpy(out, lut, AGC_WEIGHTED_BINS * sizeof(*out));
        return;
    }
    for (unsigned i = 0; i < AGC_WEIGHTED_BINS; ++i) {
        int value = lut[i] + bias;
        out[i] = (uint16_t)(value < 0 ? 0 : value > 4095 ? 4095 : value);
    }
}

static void *weighted_worker_run(void *arg)
{
    AGC_WEIGHTED_WORKER *worker = arg;
#ifdef __linux__
    (void)nice(5);
#endif
    unsigned history_generation = 0;
    WEIGHTED_BRIGHTNESS brightness = {0};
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
            brightness.valid = 0;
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
                ws->stats_valid = 0;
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
                if (ws->scene_changed) brightness.valid = 0;
                weighted_stabilize(&brightness, ws->histogram, pixels, ws->lut,
                    ws->stats.first, published->points);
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
        pixels > (SIZE_MAX - sizeof(AGC_WEIGHTED_WORKER)) / (2U * sizeof(uint16_t)))
        return NULL;
    AGC_WEIGHTED_WORKER *worker = calloc(1, sizeof(*worker) + (size_t)pixels * 2U * sizeof(uint16_t));
    if (!worker) return NULL;
    agc_lut_set_temporal_nr(worker, TEMPORAL_NR_DEFAULT);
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
    worker->display_valid = 0;
    ++worker->generation;
}

void agc_lut_worker_clear(AGC_WEIGHTED_WORKER *worker)
{
    if (!worker) return;
    worker->active_valid = 0;
    agc_weighted_worker_reset(worker);
}

void agc_lut_set_temporal_nr(AGC_WEIGHTED_WORKER *worker, unsigned level)
{
    /* int13 Mode 4 amounts 0/30/60/90. Compute the Q8 weight once per frame. */
    if (!worker || level > TEMPORAL_NR_HIGH) return;
    unsigned history_q8 = (level * 30U * 208U + 50U) / 100U;
    if (worker->nr_history_q8 != history_q8) {
        worker->nr_history_q8 = history_q8;
        worker->display_valid = 0;
    }
}

static inline int pack_display(AGC_WEIGHTED_WORKER *worker, const uint16_t *input,
    size_t stride, uint16_t *output, const AGC_WEIGHTED_TONE *tone, uint16_t *job)
{
    uint16_t *history = worker->nr_history_q8 ?
        worker->input + (size_t)worker->width * worker->height : NULL;
    int status = weighted_prepare_tone_u12(input, stride, output, worker->width,
        worker->height, tone, job, history, worker->display_valid,
        worker->nr_history_q8, worker->input_q3);
    worker->display_valid = history && status == 0;
    return status;
}

int agc_pack_unmapped_preview(AGC_WEIGHTED_WORKER *worker, const uint16_t *input,
    size_t stride, uint16_t *output, int input_q3)
{
    static const AGC_WEIGHTED_TONE identity = {0};
    if (!worker) return -1;
    if (worker->previous_mode != AGC_MODE_OFF || worker->input_q3 != input_q3) {
        agc_lut_worker_clear(worker);
        worker->previous_mode = AGC_MODE_OFF;
        worker->input_q3 = input_q3;
    }
    return pack_display(worker, input, stride, output, &identity, NULL);
}

int agc_lut_pack_preview(AGC_WEIGHTED_WORKER *worker, const uint16_t *input,
    size_t stride, uint16_t *output, const AGC_WEIGHTED_TONE *tone)
{
    if (!worker) return -1;
    return pack_display(worker, input, stride, output, tone, NULL);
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
    int input_q3 = preview && preview->input_q3;
    int mode_changed = worker->previous_mode != mode || worker->input_q3 != input_q3;
    worker->input_q3 = input_q3;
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
            /* Both modes can borrow an unfiltered, packed RAW12 plane. */
            if (!input_q3 && preview && preview->lend_input && stride == worker->width * sizeof(*input)) {
                /* The caller applies the current LUT after we release this lock.
                 * Both threads only read the completed DMA plane. */
                worker->job_input = input;
                preview->borrowed = 1;
            } else if (preview && preview->pixels && *lut) {
                /* Write this frame's RAWALL input in the job-copy pass. */
                status = pack_display(worker, input, stride, preview->pixels,
                    &(*lut)->tone, worker->input);
                preview->ready = status == 0;
            } else {
                size_t row_bytes = worker->width * sizeof(*input);
                if (input_q3) {
                    /* First statistics job has no tone yet. Convert only the
                     * histogram copy. Keep the display/source plane in Q3. */
                    for (uint32_t y = 0; y < worker->height; ++y) {
                        const uint16_t *row = (const uint16_t *)((const uint8_t *)input + y * stride);
                        uint16_t *dst = worker->input + (size_t)y * worker->width;
                        for (uint32_t x = 0; x < worker->width; ++x)
                            dst[x] = row[x] >= 32760U ? 4095U : (uint16_t)((row[x] + 4U) >> 3);
                    }
                } else if (stride == row_bytes) {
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
