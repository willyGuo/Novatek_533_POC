/* Ported from Tiffany_thermal/agc_weighted.c; specialized for NT533 RAW12.
 * Fixed: 4096 native RAW12 bins, populated-bin redistribution, global mapping,
 * output brightness stabilization.
 */
#include "agc_internal.h"
#include "agc_tone_fit.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <limits.h>
#include <pthread.h>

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
    const unsigned shift = tone->input_gain_shift;
    const unsigned scale = 1U << shift;
    unsigned begin = weighted_tone_knot(index - 1U), end = weighted_tone_knot(index);
    unsigned last = (4095U - tone->input_offset_dn) * scale;
    if (end > last) end = last;
    if (end <= begin) return 0;
    uint32_t cap = ws->tone_slope_limit_q8;
    if (ws->boost_first || ws->split.high) {
        /* A segment must respect every DN it spans, including a step
         * that straddles the fractional cold/warm boundary. */
        unsigned first = tone->input_offset_dn + (begin >> shift) + 1U;
        unsigned final = tone->input_offset_dn + ((end + scale - 1U) >> shift);
        cap = weighted_final_cap(ws, first);
        for (unsigned i = first + 1U; i <= final; ++i) {
            uint32_t limit = weighted_final_cap(ws, i);
            if (limit < cap) cap = limit;
        }
    }
    return (unsigned)(((uint64_t)(end - begin) * cap) >> (shift + 8U));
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
        double gradient_sum[AGC_WEIGHTED_TONE_NODES + 1U];
        gradient_sum[0] = 0.0;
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
    uint64_t pixels, int try_half, double *cost)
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
    if (try_half && sampled.input_gain_shift && sampled_cost > 0.0) {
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
    /* Identical rounded nodes on the same grid already have a score. */
    if (!memcmp(fitted.nodes, sampled.nodes, sizeof(fitted.nodes))) return sampled;
    double fitted_cost = weighted_tone_cost(ws, lut, &fitted, first, last, anchors, pixels);
    if (fitted_cost >= sampled_cost) return sampled;
    *cost = fitted_cost;
    return fitted;
}

AGC_WEIGHTED_TONE weighted_build_tone(AGC_WEIGHTED_WORKSPACE *ws, const uint16_t *lut,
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
    /* At x32 the left grid has a knot at every integer RAW DN. Splitting
     * those intervals further only magnifies integer slope rounding. */
    weighted_tone_normalization(&sampled, first, last);
    const unsigned unit_shift = 5U;
    const unsigned full_shift = sampled.input_gain_shift;
    if (ws->adaptive_caps_valid && full_shift > unit_shift) sampled.input_gain_shift = unit_shift;
    double cost;
    AGC_WEIGHTED_TONE best = weighted_fit_grid(ws, lut, sampled, first, last, anchors, pixels, 1, &cost);
    if (!ws->adaptive_caps_valid || first == last) {
        ws->grid.valid = 0;
        return best;
    }
    /* A remote outlier may force both dense peaks into one ISP segment.
     * Try the anchor range as well, scoring even the clipped tails against
     * the native histogram. Keep the original grid on ties. */
    if (full_shift <= unit_shift && cost > 0.0 && anchors[0] < anchors[1]) {
        AGC_WEIGHTED_TONE central = {0};
        weighted_tone_normalization(&central, anchors[0], anchors[1]);
        if (central.input_gain_shift > full_shift &&
            (full_shift < unit_shift || central.input_offset_dn != sampled.input_offset_dn)) {
            if (central.input_gain_shift > unit_shift) central.input_gain_shift = unit_shift;
            double central_cost;
            central = weighted_fit_grid(ws, lut, central, first, last, anchors, pixels, 1, &central_cost);
            if (central_cost < cost) {
                best = central;
                cost = central_cost;
            }
        }
    }
    /* Refit the previous grid only on a proposed shift change, and only
     * when it still covers every observed DN. Limit the excess weighted
     * squared error per pixel to 5^2 output codes (5 codes = 0.31 Gray). */
    if (ws->grid.valid && ws->grid.shift != best.input_gain_shift &&
        first >= ws->grid.offset && last - ws->grid.offset <= (4095U >> ws->grid.shift)) {
        AGC_WEIGHTED_TONE prior = {
            .input_offset_dn = ws->grid.offset, .input_gain_shift = ws->grid.shift
        };
        double prior_cost;
        prior = weighted_fit_grid(ws, lut, prior, first, last, anchors, pixels, 0, &prior_cost);
        if (prior_cost <= cost + 25.0 * pixels) best = prior;
    }
    ws->grid.valid = 1;
    ws->grid.offset = best.input_offset_dn;
    ws->grid.shift = best.input_gain_shift;
    return best;
}
