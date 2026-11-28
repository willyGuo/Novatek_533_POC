#ifndef RAW_TEMPORAL_DENOISE_H
#define RAW_TEMPORAL_DENOISE_H
#include <stdint.h>
#include <stddef.h>

typedef struct {
    uint32_t legacy_enable;
    uint32_t threshold_dn;  /* Native RAW DN versus filtered Q8 history; no scaling. */
    uint32_t history_shift; /* 1: previous 50%, 2: 75%, 3: 87.5%. */
    uint32_t spatial_enable;
    uint32_t spatial_kernel_size; /* Box edge length: 3, 5 or 9 pixels. */
    uint32_t motion_protection_enable;
    uint32_t motion_history_permille; /* 0..990, previous filtered weight. */
    uint32_t motion_strong_threshold_dn;
    uint32_t motion_hysteresis_dn;
    uint32_t motion_hold_frames;
    uint32_t motion_history_limit_dn; /* Max correction from history in native DN; 0 disables the limit. */
    uint32_t legacy_history_limit_dn; /* Same correction limit for the legacy filter. */
} RAW_TEMPORAL_DENOISE_PARAMS;
#define RAW_TEMPORAL_DENOISE_DEFAULTS { \
    .threshold_dn = 12U, .history_shift = 2U, .spatial_kernel_size = 3U, \
    .motion_history_permille = 875U, .motion_strong_threshold_dn = 8U, \
    .motion_hysteresis_dn = 1U, .motion_hold_frames = 3U, .motion_history_limit_dn = 1U \
}

static inline int raw_temporal_denoise_enabled(const RAW_TEMPORAL_DENOISE_PARAMS *p)
{
    return p->spatial_enable || p->legacy_enable || p->motion_protection_enable;
}

enum {
    RAW_TEMPORAL_ERROR_PARAMS = -1,
    RAW_TEMPORAL_ERROR_LAYOUT = -2,
    RAW_TEMPORAL_ERROR_MEMORY = -3
};

typedef struct {
    uint32_t *history_q8;
    size_t capacity;
    uint32_t width, height;
    uint64_t timestamp_us;
    int valid;
    RAW_TEMPORAL_DENOISE_PARAMS params;
    uint16_t *motion; /* 0 disables bypass; otherwise remaining hold + 1. */
    size_t motion_capacity;
    uint32_t *spatial_rows; /* Column sums followed by one Q8 mean row. */
    size_t spatial_width_capacity;
    uint16_t *previous_raw;
    size_t previous_raw_capacity;
    uint16_t *spatial_input_copy;
    size_t spatial_copy_capacity;
    uint32_t *legacy_history_q8; /* Additional history when both temporal stages run. */
    size_t legacy_history_capacity;
} RAW_TEMPORAL_DENOISE_STATE;

void raw_temporal_denoise_get_params(RAW_TEMPORAL_DENOISE_PARAMS *p);
int raw_temporal_denoise_validate(const RAW_TEMPORAL_DENOISE_PARAMS *p);
int raw_temporal_denoise_set_params(const RAW_TEMPORAL_DENOISE_PARAMS *p);
void raw_temporal_denoise_reset(RAW_TEMPORAL_DENOISE_STATE *s);
void raw_temporal_denoise_destroy(RAW_TEMPORAL_DENOISE_STATE *s);
/* CPU in-place processing of a dedicated RAW16-LSB buffer. NT533 sensor DN is
 * native RAW12; upstream corrections may extend it to 0..65535. Preserve
 * those DN without clipping, masking or shifting. UINT32 Q8 history and the
 * largest 9x9 mean and temporal weighted sums safely cover the UINT16 domain.
 * State must start zeroed; worker alone owns it. Scratch is allocated lazily.
 * Spatial is an equal-weight 3x3, 5x5 or 9x9 mean with replicated borders and
 * Q8 output to the enabled temporal stages. In-place spatial calls save the source first.
 * With Spatial and motion protection both enabled, a preceding RAW frame supports
 * coherent motion detection using the unfiltered source.
 * When both temporal stages are enabled, Legacy runs first and each stage
 * keeps its own history. Motion detection uses the signal before temporal
 * filtering. RAW bypass outputs the original pixel and refreshes the motion
 * history. A stage's history limit caps correction relative to its filter input.
 * Returns RAW_TEMPORAL_ERROR_* on error, 0 disabled, 1 filtered,
 * 2 initialized/reset (spatial-only if enabled, otherwise copy-through).
 * No DN rescaling. Gaps >250ms, backwards/repeated timestamps,
 * size/parameter changes reset history. Invalid input leaves pixels/state intact. */
int raw_temporal_denoise_process(RAW_TEMPORAL_DENOISE_STATE *s,
    uint16_t *pixels, size_t stride, uint32_t width, uint32_t height,
    uint64_t timestamp_us, const RAW_TEMPORAL_DENOISE_PARAMS *p);
/* Same filtering/state semantics, reading source directly into a dedicated
 * output (no staging memcpy). Input/output may be identical with equal stride
 * or must have disjoint ranges; partial overlaps are rejected before writes.
 * Separate input and row padding stay untouched. Disabled: reset state and
 * return 0 without writing output. Invalid layout/allocation failure writes
 * neither pixels nor filter history. Caller owns cache sync and frame lease. */
int raw_temporal_denoise_process_to(RAW_TEMPORAL_DENOISE_STATE *s,
    const uint16_t *input, size_t input_stride, uint16_t *output, size_t output_stride,
    uint32_t width, uint32_t height, uint64_t timestamp_us,
    const RAW_TEMPORAL_DENOISE_PARAMS *p);
#endif
