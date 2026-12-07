#ifndef AGC_WEIGHTED_H
#define AGC_WEIGHTED_H
#include <stddef.h>
#include <stdint.h>
#define AGC_WEIGHTED_BINS 4096U
#define AGC_WEIGHTED_GROUPED_BINS 1024U
typedef struct {
    uint32_t clip_tenths; /* 0 off, 1..1000: 0.1..100.0 */
    uint32_t gain_limit_tenths; /* High: 0 off, 1..40: 0.1..4.0 Gray/RAW12 DN */
    uint32_t gain_limit_low_tenths;
    uint32_t gain_limit_high_span_dn; /* 0 fixed High, else P99-P1 RAW12 DN */
    uint32_t fast_optimize_enable;
    uint32_t fast_optimize_strength_percent;
    uint32_t band_weight_tenths; /* 10 off, 11..40: 1.1..4.0 multiplier */
    uint32_t band_low_percentile;
    uint32_t band_high_percentile;
} AGC_WEIGHTED_PARAMS;
#define AGC_WEIGHTED_DEFAULT_PARAMS {20,20,0,0,1,100,10,90,99}
typedef struct {
    uint32_t histogram[AGC_WEIGHTED_BINS], scratch[AGC_WEIGHTED_BINS];
    uint16_t lut[AGC_WEIGHTED_BINS];
    uint32_t previous_lut_q8[AGC_WEIGHTED_BINS];
    AGC_WEIGHTED_PARAMS last_params;
    uint32_t last_width,last_height;
    int temporal_valid;
    uint32_t gain_offset_q8;
    int gain_offset_valid;
    uint32_t brightness_q8;
    float *local_buffer;
    size_t local_capacity_pixels;
} AGC_WEIGHTED_WORKSPACE;
void agc_weighted_default_params(AGC_WEIGHTED_PARAMS *);
int agc_weighted_validate_params(const AGC_WEIGHTED_PARAMS *);
void agc_weighted_get_params(AGC_WEIGHTED_PARAMS *);
int agc_weighted_set_params(const AGC_WEIGHTED_PARAMS *);
int agc_weighted_is_enabled(void);
void agc_weighted_state_reset(AGC_WEIGHTED_WORKSPACE *);
void agc_weighted_workspace_release(AGC_WEIGHTED_WORKSPACE *);
/* Input/output are native RAW12 in UINT16, strides are bytes and must be even.
 * ws starts zeroed and belongs to one RAW worker. Input is preserved unless
 * input==output (equal strides required). Fixed 1024-bin statistics; populated
 * bins only receive redistributed counts, retaining the clip cap.
 * Gain Limit applies to the base LUT before Fast Optimize, whose residual is
 * limited separately to +/-32 Gray. Gamma is not part of this algorithm.
 */
int agc_weighted_apply_u12(const uint16_t *,size_t,uint16_t *,size_t,uint32_t,uint32_t,
    AGC_WEIGHTED_WORKSPACE *,const AGC_WEIGHTED_PARAMS *);
#endif
