#ifndef AGC_WEIGHTED_H
#define AGC_WEIGHTED_H
#include <stddef.h>
#include <stdint.h>
#include "agc_histogram_p1_p99.h"
#define AGC_WEIGHTED_BINS 4096U
#define AGC_WEIGHTED_TONE_LEFT_NUM 65U
#define AGC_WEIGHTED_TONE_RIGHT_NUM 17U
#define AGC_WEIGHTED_TONE_NODES (AGC_WEIGHTED_TONE_LEFT_NUM + AGC_WEIGHTED_TONE_RIGHT_NUM - 1U)
enum { AGC_WEIGHTED_CDF_WEIGHTED = 0, AGC_WEIGHTED_CDF_HE = 1 };
enum {
    AGC_WEIGHTED_APPLY_CPU_LUT = 0,
    AGC_WEIGHTED_APPLY_ISP_TONE = 1
};
typedef struct {
    uint32_t clip_tenths; /* 0 off, 1..1000: 0.1..100.0 */
    uint32_t gain_limit_tenths; /* High in tenths of Gray/RAW12 DN; 0 disables gain limiting. */
    uint32_t gain_limit_low_tenths; /* Low endpoint in the same units. */
    uint32_t gain_limit_high_span_dn; /* 0 fixed High, else P99-P1 RAW12 DN */
    uint32_t lut_apply_mode;
    uint32_t cdf_mode;
    uint32_t adaptive_gain_enable;
    uint32_t adaptive_min_tenths, adaptive_max_tenths;
    uint32_t lut_redistribution_enable;
} AGC_WEIGHTED_PARAMS;
#define AGC_WEIGHTED_DEFAULT_PARAMS {20,10,0,0,AGC_WEIGHTED_APPLY_ISP_TONE,AGC_WEIGHTED_CDF_WEIGHTED,1,14,50,1}
typedef struct {
    uint32_t histogram[AGC_WEIGHTED_BINS];
    uint32_t scratch[AGC_WEIGHTED_BINS];
    uint16_t lut[AGC_WEIGHTED_BINS];
    uint32_t previous_lut_q8[AGC_WEIGHTED_BINS];
    AGC_WEIGHTED_PARAMS last_params;
    uint32_t last_width,last_height;
    int temporal_valid;
    uint32_t tone_slope_limit_q8;
    int adaptive_caps_valid; /* scratch[i] holds the Q8 cap from i-1 to i */
} AGC_WEIGHTED_WORKSPACE;
typedef struct AGC_WEIGHTED_WORKER AGC_WEIGHTED_WORKER;
typedef struct {
    uint16_t nodes[AGC_WEIGHTED_TONE_NODES];
    uint16_t input_offset_dn;
    uint16_t input_gain_shift; /* u12 = clamp((RAW12 - offset) * (1 << shift)). */
} AGC_WEIGHTED_TONE;
typedef struct {
    uint16_t points[AGC_WEIGHTED_BINS];
    uint16_t rawall_points[AGC_WEIGHTED_BINS]; /* RAW12 LUT values scaled by 16 for RAWALL. */
    AGC_WEIGHTED_TONE tone;
    uint64_t revision;
} AGC_WEIGHTED_LUT;
/* Packed RAWALL input for one frame: the ISP tone expansion or the x16 CPU LUT. */
typedef struct {
    uint16_t *pixels;
    int ready;
    /* Offer a packed correction plane. On acceptance, keep that plane
     * immutable until the next accepted loan or worker shutdown. */
    int lend_input;
    int borrowed;
} AGC_ISP_PREVIEW;
int agc_weighted_validate_params(const AGC_WEIGHTED_PARAMS *);
void agc_weighted_get_params(AGC_WEIGHTED_PARAMS *);
int agc_weighted_set_params(const AGC_WEIGHTED_PARAMS *);
int agc_weighted_is_enabled(void);
void agc_weighted_state_reset(AGC_WEIGHTED_WORKSPACE *);
/* Build the RAW12 LUT directly from 4096 native bins. Only populated bins receive
 * redistributed counts. The workspace starts zeroed and belongs to one worker.
 * Clamp UINT16 input into RAW12. Returns 0 on success or -1 on error.
 */
int agc_weighted_build_lut_u12(const uint16_t *input, size_t input_stride,
    uint32_t width, uint32_t height, AGC_WEIGHTED_WORKSPACE *ws, const AGC_WEIGHTED_PARAMS *params);
/* Clamp UINT16 input to RAW12 before lookup; copy the full UINT16 table value.
 * Strides are even byte counts.
 * In-place mapping is supported when input and output strides match.
 */
int agc_weighted_apply_lut_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS]);
/* CPU LUT with RAW capture in one input pass: capture receives the RAW12 LUT
 * value and rawall the same value times 16, matching separate passes with
 * points and rawall_points. Strides are even byte counts. The outputs must
 * differ; either may be exactly in-place when its stride matches the input.
 */
int agc_weighted_apply_lut_capture_u12(const uint16_t *input, size_t input_stride,
    uint16_t *capture, size_t capture_stride, uint16_t *rawall, size_t rawall_stride,
    uint32_t width, uint32_t height, const uint16_t lut[AGC_WEIGHTED_BINS]);

/* Normalize RAW12 using the same immutable tone result as the ISP nodes,
 * then pack the normalized RAW12 times 16. Offset/gain are fused into this pass.
 * Clamp UINT16 input into RAW12. Returns 0 on success or -1 on error.
 * Input and output must be disjoint or exactly in-place with a packed stride.
 */
int agc_weighted_prepare_tone_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, uint32_t width, uint32_t height, const AGC_WEIGHTED_TONE *tone);

AGC_WEIGHTED_WORKER *agc_weighted_worker_start(uint32_t width, uint32_t height);
/* Stop and join the calculator after the RAW caller has exited. */
void agc_weighted_worker_stop(AGC_WEIGHTED_WORKER *worker);
/* The RAW thread owns reset/update and the returned LUT. Reset starts a new
 * history, keeping the last usable LUT until a result from the new history arrives. */
void agc_weighted_worker_reset(AGC_WEIGHTED_WORKER *worker);
/* Discard the active result at an AGC mode boundary. */
void agc_lut_worker_clear(AGC_WEIGHTED_WORKER *worker);
/* Call once per processed RAW frame. Submit when the worker is idle and use
 * the latest completed LUT. A NULL LUT means the first usable job is pending.
 * CPU-to-ISP switching also returns NULL until a tone-bearing result is ready,
 * retaining the mapping history. CPU-only jobs omit ISP tone fitting.
 * The returned LUT remains usable until the next call on the RAW thread.
 * Supply one set of AGC parameters. In either apply mode, an optional ISP
 * preview can be filled in the same pass as a new job's input copy. Its packed
 * buffer must be separate from the input, and ready is false when separate
 * apply is needed. */
int agc_lut_worker_update_frame(AGC_WEIGHTED_WORKER *worker, const uint16_t *input,
    size_t stride, const AGC_WEIGHTED_PARAMS *params, const AGC_HISTOGRAM_P1_P99_PARAMS *histogram_params,
    const AGC_WEIGHTED_LUT **lut, AGC_ISP_PREVIEW *preview);
#endif
