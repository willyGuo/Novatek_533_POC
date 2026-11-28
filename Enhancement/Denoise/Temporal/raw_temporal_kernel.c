#include "../raw_denoise_internal.h"

#define RAW_DEFINE_TEMPORAL_KERNEL(NAME, MOTION_PROTECTION, RESET, LIMIT_HISTORY) \
void NAME(RAW_TEMPORAL_DENOISE_STATE *s, const uint16_t *input, size_t input_stride, \
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height, const RAW_KERNEL_PARAMS *p) \
{ \
    uint32_t y, x; \
    for (y = 0; y < height; ++y) { \
        const uint16_t *source = (const uint16_t *)((const uint8_t *)input + y * input_stride); \
        uint16_t *row = (uint16_t *)((uint8_t *)output + y * output_stride); \
        size_t offset = (size_t)y * width; \
        uint32_t *history = s->history_q8 + offset; \
        uint16_t *motion = (MOTION_PROTECTION) ? s->motion + offset : NULL; \
        uint32_t *legacy_history = (MOTION_PROTECTION) && p->legacy_enable ? s->legacy_history_q8 + offset : NULL; \
        for (x = 0; x < width; ++x) { \
            uint32_t current = (uint32_t)source[x] << 8, value = current; \
            if (RESET) { \
                history[x] = current; \
                if (MOTION_PROTECTION) motion[x] = 0; \
                if (legacy_history) legacy_history[x] = current; \
            } else if (MOTION_PROTECTION) { \
                value = raw_motion_step(current, current, current, history + x, motion + x, p, 0); \
            } else { \
                value = raw_legacy_step(current, history + x, p, (LIMIT_HISTORY)); \
            } \
            row[x] = (uint16_t)((value + 128U) >> 8); \
        } \
    } \
}

RAW_DEFINE_TEMPORAL_KERNEL(raw_legacy,         0, 0, 0)
RAW_DEFINE_TEMPORAL_KERNEL(raw_legacy_limited, 0, 0, 1)
RAW_DEFINE_TEMPORAL_KERNEL(raw_init,           0, 1, 0)
RAW_DEFINE_TEMPORAL_KERNEL(raw_motion_init,    1, 1, 0)

void raw_motion(RAW_TEMPORAL_DENOISE_STATE *s, const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height, const RAW_KERNEL_PARAMS *p)
{
    for (uint32_t y = 0; y < height; ++y) {
        const uint16_t *source = (const uint16_t *)((const uint8_t *)input + y * input_stride);
        uint16_t *row = (uint16_t *)((uint8_t *)output + y * output_stride);
        size_t offset = (size_t)y * width;
        uint32_t *history = s->history_q8 + offset;
        uint16_t *motion = s->motion + offset;
        uint32_t *legacy_history = p->legacy_enable ? s->legacy_history_q8 + offset : NULL;
        uint32_t x = 0;
#if RAW_SPATIAL_SIMD
        if (!legacy_history) {
            for (; width - x >= 4U; x += 4U) {
                RAW_U32X4 current = raw_load_u16_4(source + x) << 8;
                raw_motion4(current, current, history + x, motion + x, row + x, p, (RAW_U32X4){0});
            }
        }
#endif
        for (; x < width; ++x) {
            uint32_t current = (uint32_t)source[x] << 8;
            uint32_t filtered = legacy_history ?
                raw_legacy_step(current, legacy_history + x, p, p->legacy_history_limit != 0) : current;
            uint32_t value = raw_motion_step(current, filtered, current, history + x, motion + x, p, 0);
            row[x] = (uint16_t)((value + 128U) >> 8);
        }
    }
}
