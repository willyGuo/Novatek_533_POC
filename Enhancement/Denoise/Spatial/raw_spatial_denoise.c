#include "../raw_denoise_internal.h"
#include <string.h>

static uint32_t forward_clamped(uint32_t index, uint32_t distance, uint32_t length)
{
    uint32_t remaining = length - 1U - index;
    return index + (distance < remaining ? distance : remaining);
}

static const uint16_t *raw_row_at(const uint16_t *input, size_t stride, uint32_t y)
{
    return (const uint16_t *)((const uint8_t *)input + (size_t)y * stride);
}

/* Keep the area constant in the pixel loop so the compiler can lower division. */
typedef void RAW_MEAN_ROW(const uint32_t *columns, uint32_t *mean, uint32_t width);

static inline uint32_t raw_mean3_q8(uint32_t sum)
{
    return ((sum << 8) + 4U) / 9U;
}

#if RAW_SPATIAL_SIMD
static inline RAW_U32X4 raw_mean3_sum4_q8(RAW_U32X4 sums)
{
    return ((sums << 8) + 4U) / 9U;
}

static inline RAW_U32X4 raw_mean3x4_q8(const uint32_t *center)
{
    RAW_U32X4 sums = raw_load4(center - 1) + raw_load4(center) + raw_load4(center + 1);
    return raw_mean3_sum4_q8(sums);
}
#endif

static void raw_mean_row_3(const uint32_t *columns, uint32_t *mean, uint32_t width)
{
    uint32_t x = 1U;
    if (width == 1U) {
        mean[0] = raw_mean3_q8(columns[0] * 3U);
        return;
    }
    mean[0] = raw_mean3_q8(2U * columns[0] + columns[1]);
    /* Three independent column sums let adjacent pixels run in parallel. */
#if RAW_SPATIAL_SIMD
    for (; width - x > 4U; x += 4U) {
        RAW_U32X4 rounded = raw_mean3x4_q8(columns + x);
        memcpy(mean + x, &rounded, sizeof(rounded));
    }
#endif
    for (; x + 1U < width; x++) {
        uint32_t sum = columns[x - 1U] + columns[x] + columns[x + 1U];
        mean[x] = raw_mean3_q8(sum);
    }
    mean[x] = raw_mean3_q8(columns[x - 1U] + 2U * columns[x]);
}

#define DEFINE_MEAN_ROW(SIZE) \
static void raw_mean_row_##SIZE(const uint32_t *columns, uint32_t *mean, uint32_t width) \
{ \
    const uint32_t radius = (SIZE) / 2U, area = (SIZE) * (SIZE); \
    uint32_t sum = columns[0] * (radius + 1U); \
    for (uint32_t i = 1; i <= radius; ++i) \
        sum += columns[forward_clamped(0, i, width)]; \
    for (uint32_t x = 0; x < width; ++x) { \
        mean[x] = ((sum << 8) + area / 2U) / area; \
        sum -= columns[x > radius ? x - radius : 0]; \
        sum += columns[forward_clamped(x, radius + 1U, width)]; \
    } \
}

DEFINE_MEAN_ROW(5)
DEFINE_MEAN_ROW(9)
#undef DEFINE_MEAN_ROW

static void update_columns(uint32_t *restrict columns, const uint16_t *entering,
    const uint16_t *leaving, uint32_t width)
{
    for (uint32_t x = 0; x < width; ++x)
        columns[x] = columns[x] + entering[x] - leaving[x];
}

static int raw_coherent_motion(uint16_t center, uint16_t north,
    uint16_t south, uint16_t east, uint16_t west, const uint16_t *previous,
    uint32_t width, const RAW_KERNEL_PARAMS *p)
{
    uint32_t magnitude = raw_difference(center, *previous);
    int32_t threshold = (int32_t)(p->high >> 8);
    int32_t direction;
    int support_north, support_south, support_east, support_west;

    if (magnitude < (uint32_t)threshold) return 0;
    direction = center > *previous ? 1 : -1;
    support_north = direction * ((int32_t)north - *(previous - width)) >= threshold;
    support_south = direction * ((int32_t)south - *(previous + width)) >= threshold;
    support_east = direction * ((int32_t)east - previous[1]) >= threshold;
    support_west = direction * ((int32_t)west - previous[-1]) >= threshold;
    return (support_north & support_south) | (support_east & support_west);
}

#if RAW_SPATIAL_SIMD
static inline RAW_U32X4 raw_motion_support4(const uint16_t *current, const uint16_t *previous,
    RAW_I32X4 direction, int32_t threshold)
{
    RAW_I32X4 delta = (RAW_I32X4)raw_load_u16_4(current) - (RAW_I32X4)raw_load_u16_4(previous);
    return (RAW_U32X4)(((delta ^ direction) - direction) >= threshold);
}

static inline RAW_U32X4 raw_coherent_motion4(const uint16_t *source, const uint16_t *north,
    const uint16_t *south, const uint16_t *previous, uint32_t width, int32_t threshold,
    RAW_U32X4 original)
{
    RAW_I32X4 delta = (RAW_I32X4)(original >> 8) - (RAW_I32X4)raw_load_u16_4(previous);
    RAW_I32X4 direction = delta <= 0;
    RAW_U32X4 center = (RAW_U32X4)(((delta ^ direction) - direction) >= threshold);
    if (!(center[0] | center[1] | center[2] | center[3])) return center;
    RAW_U32X4 vertical = raw_motion_support4(north, previous - width, direction, threshold) &
        raw_motion_support4(south, previous + width, direction, threshold);
    RAW_U32X4 horizontal = raw_motion_support4(source - 1, previous - 1, direction, threshold) &
        raw_motion_support4(source + 1, previous + 1, direction, threshold);
    return center & (vertical | horizontal);
}
#endif

static inline __attribute__((always_inline)) void raw_spatial_legacy_row(
    const uint32_t *mean, uint32_t *history, uint16_t *output, uint32_t width,
    const RAW_KERNEL_PARAMS *p, int limit_history)
{
    uint32_t x = 0;
#if RAW_SPATIAL_SIMD
    for (; width - x >= 4U; x += 4U)
        raw_legacy4(raw_load4(mean + x), history + x, output + x, p, limit_history);
#endif
    for (; x < width; ++x)
        output[x] = (uint16_t)((raw_legacy_step(mean[x], history + x, p, limit_history) + 128U) >> 8);
}

/* Consume the rounded Q8 mean directly in steady-state 3x3 Legacy mode. */
static inline __attribute__((always_inline)) void raw_mean3_legacy_row(
    const uint32_t *restrict columns, uint32_t *restrict history, uint16_t *restrict output, uint32_t width,
    const RAW_KERNEL_PARAMS *p, int limit_history)
{
    uint32_t x = 1U;
    uint32_t mean;
#if RAW_SPATIAL_SIMD
    if (width > 4U) {
        RAW_U32X4 center = raw_load4(columns);
        RAW_U32X4 left = {center[0], center[0], center[1], center[2]};
        raw_legacy4(raw_mean3_sum4_q8(left + center + raw_load4(columns + 1)),
            history, output, p, limit_history);
        for (x = 4U; width - x > 4U; x += 4U)
            raw_legacy4(raw_mean3x4_q8(columns + x), history + x, output + x, p, limit_history);
        if (width - x == 4U) {
            center = raw_load4(columns + x);
            RAW_U32X4 right = {center[1], center[2], center[3], center[3]};
            raw_legacy4(raw_mean3_sum4_q8(raw_load4(columns + x - 1U) + center + right),
                history + x, output + x, p, limit_history);
            return;
        }
    } else
#endif
    {
        mean = raw_mean3_q8(2U * columns[0] + columns[width > 1U ? 1U : 0U]);
        output[0] = (uint16_t)((raw_legacy_step(mean, history, p, limit_history) + 128U) >> 8);
        if (width == 1U) return;
    }
    for (; x + 1U < width; ++x) {
        mean = raw_mean3_q8(columns[x - 1U] + columns[x] + columns[x + 1U]);
        output[x] = (uint16_t)((raw_legacy_step(mean, history + x, p, limit_history) + 128U) >> 8);
    }
    mean = raw_mean3_q8(columns[x - 1U] + 2U * columns[x]);
    output[x] = (uint16_t)((raw_legacy_step(mean, history + x, p, limit_history) + 128U) >> 8);
}

static void filter_temporal_row(RAW_TEMPORAL_DENOISE_STATE *s, const uint16_t *input,
    size_t stride, uint16_t *output, uint32_t width, uint32_t height, uint32_t y,
    const uint32_t *mean, const RAW_KERNEL_PARAMS *p, int motion_protection, int reset)
{
    size_t offset = (size_t)y * width;
    int temporal = p->legacy_enable || motion_protection;
    uint32_t *history = temporal ? s->history_q8 + offset : NULL;
    uint16_t *motion = motion_protection ? s->motion + offset : NULL;
    uint32_t *legacy_history = motion_protection && p->legacy_enable ?
        s->legacy_history_q8 + offset : NULL;

    if (reset || !temporal) {
        if (history)
            memcpy(history, mean, (size_t)width * sizeof(*history));
        if (legacy_history)
            memcpy(legacy_history, mean, (size_t)width * sizeof(*legacy_history));
        if (motion_protection)
            memset(motion, 0, (size_t)width * sizeof(*motion));
        for (uint32_t x = 0; x < width; ++x)
            output[x] = (uint16_t)((mean[x] + 128U) >> 8);
    } else if (!motion_protection && !p->legacy_history_limit) {
        raw_spatial_legacy_row(mean, history, output, width, p, 0);
    } else if (!motion_protection) {
        raw_spatial_legacy_row(mean, history, output, width, p, 1);
    } else {
        const uint16_t *source = raw_row_at(input, stride, y);
        const uint16_t *previous = s->previous_raw + offset;
        const uint16_t *north = y > 0 && y + 1U < height ? raw_row_at(input, stride, y - 1U) : NULL;
        const uint16_t *south = north ? raw_row_at(input, stride, y + 1U) : NULL;
        uint32_t x = 0;
#if RAW_SPATIAL_SIMD
        if (!legacy_history && north && width >= 6U) {
            uint32_t original = (uint32_t)source[0] << 8;
            uint32_t value = raw_motion_step(mean[0], mean[0], original, history, motion, p, 0);
            output[0] = (uint16_t)((value + 128U) >> 8);
            for (x = 1; width - x > 4U; x += 4U) {
                RAW_U32X4 raw = raw_load_u16_4(source + x);
                RAW_U32X4 original4 = raw << 8;
                RAW_U32X4 strong = raw_coherent_motion4(source + x, north + x, south + x,
                    previous + x, width, (int32_t)(p->high >> 8), original4);
                RAW_U32X4 current = raw_select4(strong, original4, raw_load4(mean + x));
                raw_motion4(current, original4, history + x, motion + x, output + x, p, strong);
            }
        } else if (!legacy_history && !north) {
            for (; width - x >= 4U; x += 4U)
                raw_motion4(raw_load4(mean + x), raw_load_u16_4(source + x) << 8,
                    history + x, motion + x, output + x, p, (RAW_U32X4){0});
        }
#endif
        for (; x < width; ++x) {
            uint32_t original = (uint32_t)source[x] << 8;
            int strong = north && x > 0 && x + 1U < width &&
                raw_coherent_motion(source[x], north[x], south[x], source[x + 1U],
                    source[x - 1U], previous + x, width, p);
            uint32_t filtered = legacy_history ?
                raw_legacy_step(mean[x], legacy_history + x, p, p->legacy_history_limit != 0) :
                mean[x];
            uint32_t value = raw_motion_step(strong ? original : mean[x], filtered, original,
                history + x, motion + x, p, strong);
            output[x] = (uint16_t)((value + 128U) >> 8);
        }
    }
}

void raw_spatial_mean(RAW_TEMPORAL_DENOISE_STATE *s, const uint16_t *input,
    size_t input_stride, uint16_t *output, size_t output_stride,
    uint32_t width, uint32_t height, const RAW_KERNEL_PARAMS *p,
    uint32_t size, int motion_protection, int reset)
{
    uint32_t radius = size / 2U;
    uint32_t *columns = s->spatial_rows;
    uint32_t *mean = columns + width;
    int fuse_legacy = size == 3U && p->legacy_enable && !motion_protection && !reset;
    RAW_MEAN_ROW *mean_row = size == 3U ? raw_mean_row_3 :
        size == 5U ? raw_mean_row_5 : raw_mean_row_9;

    /* The first output row repeats the top source row at the edge. */
    for (uint32_t x = 0; x < width; ++x)
        columns[x] = input[x] * (radius + 1U);
    for (uint32_t i = 1; i <= radius; ++i) {
        const uint16_t *row = raw_row_at(input, input_stride, forward_clamped(0, i, height));
        for (uint32_t x = 0; x < width; ++x)
            columns[x] += row[x];
    }

    for (uint32_t y = 0; y < height; ++y) {
        uint16_t *out = (uint16_t *)((uint8_t *)output + (size_t)y * output_stride);
        if (fuse_legacy) {
            uint32_t *history = s->history_q8 + (size_t)y * width;
            if (p->legacy_history_limit)
                raw_mean3_legacy_row(columns, history, out, width, p, 1);
            else
                raw_mean3_legacy_row(columns, history, out, width, p, 0);
        } else {
            mean_row(columns, mean, width);
            filter_temporal_row(s, input, input_stride, out, width, height, y, mean, p,
                motion_protection, reset);
        }
        if (y + 1U < height) {
            const uint16_t *entering = raw_row_at(input, input_stride, forward_clamped(y, radius + 1U, height));
            const uint16_t *leaving = raw_row_at(input, input_stride, y > radius ? y - radius : 0);
            update_columns(columns, entering, leaving, width);
        }
        /* This is the last output row that needs the previous frame's row above it. */
        if (motion_protection && y > 0)
            memcpy(s->previous_raw + (size_t)(y - 1U) * width,
                raw_row_at(input, input_stride, y - 1U), (size_t)width * sizeof(*input));
    }
    if (motion_protection)
        memcpy(s->previous_raw + (size_t)(height - 1U) * width,
            raw_row_at(input, input_stride, height - 1U), (size_t)width * sizeof(*input));
}
