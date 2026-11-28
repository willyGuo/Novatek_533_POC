#ifndef RAW_DENOISE_INTERNAL_H
#define RAW_DENOISE_INTERNAL_H

#include "raw_temporal_denoise.h"
#include "Temporal/raw_temporal_kernel.h"

typedef void RAW_FRAME_KERNEL(RAW_TEMPORAL_DENOISE_STATE *s, const uint16_t *input,
    size_t input_stride, uint16_t *output, size_t output_stride,
    uint32_t width, uint32_t height, const RAW_KERNEL_PARAMS *p);

RAW_FRAME_KERNEL raw_legacy, raw_legacy_limited, raw_motion, raw_init, raw_motion_init;
void raw_spatial_mean(RAW_TEMPORAL_DENOISE_STATE *s, const uint16_t *input,
    size_t input_stride, uint16_t *output, size_t output_stride,
    uint32_t width, uint32_t height, const RAW_KERNEL_PARAMS *p,
    uint32_t size, int motion_protection, int reset);

#endif
