#ifndef RAW_TEMPORAL_KERNEL_H
#define RAW_TEMPORAL_KERNEL_H

#include <stdint.h>

#ifndef RAW_SPATIAL_SIMD
#if defined(__ARM_NEON) || defined(__ARM_NEON__) || defined(__aarch64__)
#define RAW_SPATIAL_SIMD 1
#else
#define RAW_SPATIAL_SIMD 0
#endif
#endif

typedef struct {
    uint32_t threshold, shift, weight, rounding;
    uint32_t history_permille, high, hysteresis, hold;
    uint32_t legacy_enable, legacy_history_limit, motion_history_limit;
} RAW_KERNEL_PARAMS;

static inline uint32_t raw_difference(uint32_t a, uint32_t b)
{
    return a > b ? a - b : b - a;
}

static inline uint32_t raw_legacy_step(uint32_t current, uint32_t *history,
    const RAW_KERNEL_PARAMS *p, int limit_history)
{
    uint32_t previous = *history;
    uint32_t value = raw_difference(current, previous) <= p->threshold ?
        (previous * p->weight + current + p->rounding) >> p->shift : current;
    if (limit_history) {
        int32_t upper = (int32_t)(current + p->legacy_history_limit);
        int32_t lower = (int32_t)current - (int32_t)p->legacy_history_limit;
        int32_t clipped = (int32_t)value;
        clipped = clipped > upper ? upper : clipped;
        clipped = clipped < lower ? lower : clipped;
        value = (uint32_t)clipped;
    }
    *history = value;
    return value;
}

#if RAW_SPATIAL_SIMD
#include <string.h>
#if defined(__ARM_NEON) || defined(__ARM_NEON__) || defined(__aarch64__)
#include <arm_neon.h>
#endif

typedef uint32_t RAW_U32X4 __attribute__((vector_size(16)));
typedef int32_t RAW_I32X4 __attribute__((vector_size(16)));
typedef uint16_t RAW_U16X4 __attribute__((vector_size(8)));

static inline RAW_U32X4 raw_load4(const uint32_t *source)
{
    RAW_U32X4 values;
    memcpy(&values, source, sizeof(values));
    return values;
}

static inline RAW_U32X4 raw_select4(RAW_U32X4 mask, RAW_U32X4 yes, RAW_U32X4 no)
{
    return (mask & yes) | (~mask & no);
}

static inline RAW_U32X4 raw_load_u16_4(const uint16_t *source)
{
    RAW_U16X4 values;
    memcpy(&values, source, sizeof(values));
    return __builtin_convertvector(values, RAW_U32X4);
}

static inline RAW_U32X4 raw_divide_1000_4(RAW_U32X4 value)
{
#if defined(__ARM_NEON) || defined(__ARM_NEON__) || defined(__aarch64__)
    /* floor(n / 1000) = floor((n >> 3) / 125). With a 29-bit input,
     * ceil(2^35 / 125) gives an exact quotient after the 35-bit shift. */
    uint32x4_t shifted = vshrq_n_u32((uint32x4_t)value, 3);
    uint32x2_t reciprocal = vdup_n_u32(274877907U);
    uint64x2_t lo = vmull_u32(vget_low_u32(shifted), reciprocal);
    uint64x2_t hi = vmull_u32(vget_high_u32(shifted), reciprocal);
    return (RAW_U32X4)vcombine_u32(vmovn_u64(vshrq_n_u64(lo, 35)),
        vmovn_u64(vshrq_n_u64(hi, 35)));
#else
    return value / 1000U;
#endif
}

static inline void raw_motion4(RAW_U32X4 current, RAW_U32X4 original,
    uint32_t *history, uint16_t *motion, uint16_t *output,
    const RAW_KERNEL_PARAMS *p, RAW_U32X4 strong)
{
    RAW_U32X4 previous = raw_load4(history);
    RAW_U32X4 age = raw_load_u16_4(motion);
    RAW_U32X4 high = p->high - ((age != 0U) & p->hysteresis);
    RAW_U32X4 negative = previous < current;
    RAW_U32X4 magnitude = raw_select4(negative, current - previous, previous - current);
    RAW_U32X4 entered = strong | (magnitude >= high);
    RAW_U32X4 held = age > 1U;
    RAW_U32X4 bypass = entered | held;
    /* Only blending lanes contribute. Their Q8 delta is less than
     * high <= 16383 * 256, so delta * weight + rounding fits UINT32.
     * Negative deltas use 499 to keep the scalar round-half-up result. */
    RAW_U32X4 numerator = (magnitude & ~bypass) * p->history_permille + 500U - (negative & 1U);
    RAW_U32X4 delta = raw_divide_1000_4(numerator);
    if (p->motion_history_limit)
        delta = raw_select4(delta > p->motion_history_limit, (RAW_U32X4){p->motion_history_limit,
            p->motion_history_limit, p->motion_history_limit, p->motion_history_limit}, delta);
    RAW_U32X4 blended = raw_select4(negative, current - delta, current + delta);
    RAW_U32X4 next_history = raw_select4(bypass, current, blended);
    RAW_U32X4 hold = {p->hold + 1U, p->hold + 1U, p->hold + 1U, p->hold + 1U};
    RAW_U16X4 next_age = __builtin_convertvector(raw_select4(entered, hold, (age - 1U) & held), RAW_U16X4);
    RAW_U16X4 result = __builtin_convertvector((raw_select4(bypass, original, blended) + 128U) >> 8,
        RAW_U16X4);
    memcpy(history, &next_history, sizeof(next_history));
    memcpy(motion, &next_age, sizeof(next_age));
    memcpy(output, &result, sizeof(result));
}

static inline __attribute__((always_inline)) void raw_legacy4(RAW_U32X4 current,
    uint32_t *history, uint16_t *output, const RAW_KERNEL_PARAMS *p, int limit_history)
{
    RAW_U32X4 previous = raw_load4(history);
    RAW_I32X4 difference = (RAW_I32X4)previous - (RAW_I32X4)current;
    RAW_I32X4 sign = difference < 0;
    RAW_U32X4 magnitude = (RAW_U32X4)((difference ^ sign) - sign);
    RAW_U32X4 mixed = (previous * p->weight + current + p->rounding) >> p->shift;
    RAW_U32X4 value = raw_select4(magnitude <= p->threshold, mixed, current);
    RAW_U16X4 rounded;
    if (limit_history) {
        RAW_I32X4 lower = (RAW_I32X4)current - (int32_t)p->legacy_history_limit;
        RAW_I32X4 upper = (RAW_I32X4)current + (int32_t)p->legacy_history_limit;
        value = raw_select4((RAW_I32X4)value < lower, (RAW_U32X4)lower, value);
        value = raw_select4((RAW_I32X4)value > upper, (RAW_U32X4)upper, value);
    }
    memcpy(history, &value, sizeof(value));
    rounded = __builtin_convertvector((value + 128U) >> 8, RAW_U16X4);
    memcpy(output, &rounded, sizeof(rounded));
}
#endif

static inline uint32_t raw_motion_step(uint32_t current, uint32_t filter_input, uint32_t original,
    uint32_t *history, uint16_t *motion,
    const RAW_KERNEL_PARAMS *p, int strong_motion)
{
    uint32_t previous = *history;
    uint32_t high = p->high - (*motion ? p->hysteresis : 0U);
    uint32_t value;

    if (strong_motion || raw_difference(current, previous) >= high) {
        *motion = (uint16_t)(p->hold + 1U);
        *history = current;
        return original;
    }
    if (*motion > 1U) {
        --*motion;
        *history = current;
        return original;
    }

    *motion = 0;
    value = (uint32_t)(((uint64_t)previous * p->history_permille +
        (uint64_t)filter_input * (1000U - p->history_permille) + 500U) / 1000U);
    if (p->motion_history_limit &&
        raw_difference(value, filter_input) > p->motion_history_limit)
        value = value > filter_input ? filter_input + p->motion_history_limit :
            filter_input - p->motion_history_limit;
    *history = value;
    return value;
}

#endif
