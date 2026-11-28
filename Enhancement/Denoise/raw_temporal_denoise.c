#include "raw_denoise_internal.h"
#include <stdlib.h>
#include <string.h>
#if defined(__LINUX)
#include <pthread.h>
#else
#include <FreeRTOS_POSIX.h>
#include <FreeRTOS_POSIX/pthread.h>
#endif

static RAW_TEMPORAL_DENOISE_PARAMS settings = RAW_TEMPORAL_DENOISE_DEFAULTS;
static pthread_mutex_t settings_lock = PTHREAD_MUTEX_INITIALIZER;

int raw_temporal_denoise_validate(const RAW_TEMPORAL_DENOISE_PARAMS *p)
{
    return !p || p->legacy_enable > 1U || !p->threshold_dn || p->threshold_dn > 16383U ||
        !p->history_shift || p->history_shift > 3U ||
        p->spatial_enable > 1U || ((p->spatial_enable || p->spatial_kernel_size) &&
            p->spatial_kernel_size != 3U && p->spatial_kernel_size != 5U &&
            p->spatial_kernel_size != 9U) ||
        p->motion_protection_enable > 1U || p->motion_history_permille > 990U ||
        p->motion_strong_threshold_dn > 16383U ||
        p->motion_hysteresis_dn > 16383U || p->motion_hold_frames > 255U ||
        p->motion_history_limit_dn > 16383U || p->legacy_history_limit_dn > 16383U ||
        (p->motion_protection_enable && (p->motion_strong_threshold_dn < 2U ||
            p->motion_hysteresis_dn >= p->motion_strong_threshold_dn)) ? -1 : 0;
}
void raw_temporal_denoise_get_params(RAW_TEMPORAL_DENOISE_PARAMS *p)
{
    if (!p) return;
    pthread_mutex_lock(&settings_lock);
    *p = settings;
    pthread_mutex_unlock(&settings_lock);
}
int raw_temporal_denoise_set_params(const RAW_TEMPORAL_DENOISE_PARAMS *p)
{
    if (raw_temporal_denoise_validate(p)) return -1;
    pthread_mutex_lock(&settings_lock);
    settings = *p;
    pthread_mutex_unlock(&settings_lock);
    return 0;
}
void raw_temporal_denoise_reset(RAW_TEMPORAL_DENOISE_STATE *s)
{
    if (s) s->valid = 0;
}
void raw_temporal_denoise_destroy(RAW_TEMPORAL_DENOISE_STATE *s)
{
    if (!s) return;
    free(s->history_q8);
    free(s->motion);
    free(s->spatial_rows);
    free(s->previous_raw);
    free(s->spatial_input_copy);
    free(s->legacy_history_q8);
    memset(s, 0, sizeof(*s));
}

static int raw_reserve(RAW_TEMPORAL_DENOISE_STATE *s, size_t count,
    uint32_t width, const RAW_TEMPORAL_DENOISE_PARAMS *p, int in_place)
{
    uint32_t *history = NULL, *rows = NULL, *legacy_history = NULL;
    uint16_t *motion = NULL, *previous_raw = NULL, *input_copy = NULL;
    int spatial = p->spatial_enable;
    int motion_protection = p->motion_protection_enable;
    if ((p->legacy_enable || motion_protection) && s->capacity < count) {
        history = (uint32_t *)malloc(count * sizeof(*history));
        if (!history) goto error;
    }
    if (p->legacy_enable && motion_protection && s->legacy_history_capacity < count) {
        legacy_history = (uint32_t *)malloc(count * sizeof(*legacy_history));
        if (!legacy_history) goto error;
    }
    if (motion_protection && s->motion_capacity < count) {
        motion = (uint16_t *)malloc(count * sizeof(*motion));
        if (!motion) goto error;
    }
    if (spatial && s->spatial_width_capacity < width) {
        rows = (uint32_t *)malloc((size_t)width * 2U * sizeof(*rows));
        if (!rows) goto error;
    }
    if (spatial && motion_protection && s->previous_raw_capacity < count) {
        previous_raw = (uint16_t *)malloc(count * sizeof(*previous_raw));
        if (!previous_raw) goto error;
    }
    if (spatial && in_place && s->spatial_copy_capacity < count) {
        input_copy = (uint16_t *)malloc(count * sizeof(*input_copy));
        if (!input_copy) goto error;
    }
    if (history) {
        free(s->history_q8);
        s->history_q8 = history;
        s->capacity = count;
    }
    if (legacy_history) {
        free(s->legacy_history_q8);
        s->legacy_history_q8 = legacy_history;
        s->legacy_history_capacity = count;
    }
    if (motion) {
        free(s->motion);
        s->motion = motion;
        s->motion_capacity = count;
    }
    if (rows) {
        free(s->spatial_rows);
        s->spatial_rows = rows;
        s->spatial_width_capacity = width;
    }
    if (previous_raw) {
        free(s->previous_raw);
        s->previous_raw = previous_raw;
        s->previous_raw_capacity = count;
    }
    if (input_copy) {
        free(s->spatial_input_copy);
        s->spatial_input_copy = input_copy;
        s->spatial_copy_capacity = count;
    }
    return 0;
error:
    free(history); free(legacy_history); free(motion); free(rows); free(previous_raw); free(input_copy);
    return RAW_TEMPORAL_ERROR_MEMORY;
}

int raw_temporal_denoise_process_to(RAW_TEMPORAL_DENOISE_STATE *s,
    const uint16_t *input, size_t input_stride, uint16_t *output, size_t output_stride,
    uint32_t width, uint32_t height,
    uint64_t timestamp_us, const RAW_TEMPORAL_DENOISE_PARAMS *p)
{
    RAW_KERNEL_PARAMS kernel;
    size_t count, input_size, output_size;
    uintptr_t input_address = (uintptr_t)input, output_address = (uintptr_t)output;
    int reset, spatial;
    if (!s || raw_temporal_denoise_validate(p)) return RAW_TEMPORAL_ERROR_PARAMS;
    if (!raw_temporal_denoise_enabled(p)) { raw_temporal_denoise_reset(s); return 0; }
    if (!input || !output || (input_address | output_address) % sizeof(uint16_t) ||
        !width || !height || width > SIZE_MAX / height ||
        (uint64_t)width * sizeof(*input) > input_stride || input_stride % sizeof(*input) ||
        (uint64_t)width * sizeof(*output) > output_stride || output_stride % sizeof(*output) ||
        (height > 1U && (input_stride > (SIZE_MAX - (size_t)width * 2U) / (height - 1U) ||
            output_stride > (SIZE_MAX - (size_t)width * 2U) / (height - 1U))))
        return RAW_TEMPORAL_ERROR_LAYOUT;
    input_size = (height - 1U) * input_stride + (size_t)width * 2U;
    output_size = (height - 1U) * output_stride + (size_t)width * 2U;
    if (input_address > UINTPTR_MAX - input_size || output_address > UINTPTR_MAX - output_size ||
        ((input_address != output_address || input_stride != output_stride) &&
         input_address < output_address + output_size && output_address < input_address + input_size))
        return RAW_TEMPORAL_ERROR_LAYOUT;
    count = (size_t)width * height;
    spatial = p->spatial_enable;
    if (count > SIZE_MAX / sizeof(*s->history_q8) ||
        (spatial && (uint64_t)width * 2U * sizeof(*s->spatial_rows) > SIZE_MAX))
        return RAW_TEMPORAL_ERROR_LAYOUT;
    reset = !s->valid || width != s->width || height != s->height ||
        memcmp(&s->params, p, sizeof(*p)) || timestamp_us <= s->timestamp_us ||
        timestamp_us - s->timestamp_us > 250000U;
    if (raw_reserve(s, count, width, p, input == output))
        return RAW_TEMPORAL_ERROR_MEMORY;
    kernel.threshold = p->threshold_dn << 8;
    kernel.shift = p->history_shift;
    kernel.weight = (1U << p->history_shift) - 1U;
    kernel.rounding = 1U << (p->history_shift - 1U);
    kernel.history_permille = p->motion_history_permille;
    kernel.high = p->motion_strong_threshold_dn << 8;
    kernel.hysteresis = p->motion_hysteresis_dn << 8;
    kernel.hold = p->motion_hold_frames;
    kernel.legacy_enable = p->legacy_enable;
    kernel.legacy_history_limit = p->legacy_history_limit_dn << 8;
    kernel.motion_history_limit = p->motion_history_limit_dn << 8;
    if (spatial) {
        if (input == output) {
            for (uint32_t y = 0; y < height; ++y) {
                memcpy(s->spatial_input_copy + (size_t)y * width,
                    (const uint8_t *)input + (size_t)y * input_stride, (size_t)width * sizeof(*input));
            }
            input = s->spatial_input_copy;
            input_stride = (size_t)width * sizeof(*input);
        }
        raw_spatial_mean(s, input, input_stride, output, output_stride, width, height,
            &kernel, p->spatial_kernel_size, p->motion_protection_enable, reset);
    } else {
        RAW_FRAME_KERNEL *filter = p->motion_protection_enable ?
            (reset ? raw_motion_init : raw_motion) :
            (reset ? raw_init : (kernel.legacy_history_limit ? raw_legacy_limited : raw_legacy));
        filter(s, input, input_stride, output, output_stride, width, height, &kernel);
    }
    s->width = width; s->height = height; s->timestamp_us = timestamp_us;
    s->params = *p; s->valid = 1;
    return reset ? 2 : 1;
}

/* Keep the established in-place API and its disabled/reset behavior. */
int raw_temporal_denoise_process(RAW_TEMPORAL_DENOISE_STATE *s,
    uint16_t *pixels, size_t stride, uint32_t width, uint32_t height,
    uint64_t timestamp_us, const RAW_TEMPORAL_DENOISE_PARAMS *p)
{
    return raw_temporal_denoise_process_to(s, pixels, stride, pixels, stride,
        width, height, timestamp_us, p);
}
