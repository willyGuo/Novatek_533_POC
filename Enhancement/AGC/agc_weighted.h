#ifndef AGC_WEIGHTED_H
#define AGC_WEIGHTED_H
#include <stddef.h>
#include <stdint.h>
#include "agc_histogram_p1_p99.h"
#define AGC_WEIGHTED_BINS 4096U
#define AGC_WEIGHTED_TONE_LEFT_NUM 65U
#define AGC_WEIGHTED_TONE_RIGHT_NUM 17U
#define AGC_WEIGHTED_TONE_NODES (AGC_WEIGHTED_TONE_LEFT_NUM + AGC_WEIGHTED_TONE_RIGHT_NUM - 1U)
typedef struct {
    uint32_t clip_tenths; /* 0 off, 1..1000: 0.1..100.0 */
    uint32_t gain_limit_tenths; /* High in tenths of Gray/RAW12 DN; 0 disables gain limiting. */
    uint32_t gain_limit_low_tenths; /* Low endpoint in the same units. */
    uint32_t gain_limit_high_span_dn; /* 0 fixed High, else P99-P1 RAW12 DN */
    uint32_t adaptive_gain_enable;
    uint32_t adaptive_min_tenths, adaptive_max_tenths;
    uint32_t hot_memory_enable;
    uint32_t adaptive_target_span; /* 1..255 Gray ceiling for the detail-adjusted target */
} AGC_WEIGHTED_PARAMS;
#define AGC_WEIGHTED_DEFAULT_PARAMS {20,10,0,0,1,20,80,1,160}
typedef struct {
    unsigned first, last, quartiles[3], anchors[2], warm[3]; /* P85, P90, P97 */
    unsigned adaptive[4]; /* guarded P1, P50, P99 and P99.9 band means */
    uint32_t span_q14; /* Live P99 minus guarded P1 before endpoint rounding. */
} AGC_WEIGHTED_STATS;
typedef struct {
    AGC_WEIGHTED_STATS stats, hot_stats;
    unsigned stats_valid, scene_changed, lower_dn, upper_dn[2], warm_q8[3];
    int pending_iqr_delta; /* One unconfirmed change in interquartile range. */
    uint32_t boost_q8; /* previous total extra output, RAW12 Q8 */
    unsigned detail_q8, detail_age; /* 0 invalid, 1 measured, 2 reused */
    uint32_t guard_span_q14; /* Hysteresis reference for the low-contrast gain ramp. */
    /* Reference is always learned from a real frame. Effective counts
     * keep the same population as the native histogram. */
    uint32_t hot_reference[AGC_WEIGHTED_BINS];
    uint32_t effective[AGC_WEIGHTED_BINS];
    uint64_t hot_time_ms;
    uint32_t hot_count, hot_start, hot_median, hot_width, hot_remaining_ms;
    uint32_t histogram[AGC_WEIGHTED_BINS];
    uint32_t scratch[AGC_WEIGHTED_BINS];
    uint16_t lut[AGC_WEIGHTED_BINS];
    AGC_WEIGHTED_PARAMS last_params;
    uint32_t last_width,last_height;
    uint32_t tone_slope_limit_q8;
    struct {
        unsigned low, median_q8, high;
        uint32_t cold_q8, boundary_q8, warm_q8, transfer_q8;
    } split; /* Only active for a long cold tail. */
    struct {
        unsigned valid, offset, shift;
    } grid; /* Previous Adaptive ISP sampling grid, never the old nodes. */
    unsigned boost_first, boost_last; /* scratch holds final Q8 caps in this range */
    int adaptive_caps_valid; /* enforce integer ISP node budgets */
} AGC_WEIGHTED_WORKSPACE;
typedef struct AGC_WEIGHTED_WORKER AGC_WEIGHTED_WORKER;
typedef struct {
    uint16_t nodes[AGC_WEIGHTED_TONE_NODES];
    uint16_t input_offset_dn;
    uint16_t input_gain_shift; /* u12 = clamp((RAW12 - offset) * (1 << shift)). */
} AGC_WEIGHTED_TONE;
typedef struct {
    uint16_t points[AGC_WEIGHTED_BINS];
    AGC_WEIGHTED_TONE tone;
    uint64_t revision;
} AGC_WEIGHTED_LUT;
/* Packed, normalized RAWALL input for ISP Tone Curve. */
typedef struct {
    uint16_t *pixels;
    int ready;
    /* Offer a packed native or Q3 correction plane. Keep an accepted loan
     * immutable until the next accepted loan or worker shutdown. */
    int lend_input;
    int borrowed;
    int input_q3; /* Corrected plane contains 1/8 DN, including FFC. */
    struct TEMPORAL_NR *nr; /* Optional, owned by the RAW producer. */
    unsigned spatial_nr_strength; /* Independent of temporal history. */
    struct NR_WORKER *nr_worker; /* Optional. All rows finish before ready is set. */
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
int agc_weighted_apply_lut_q3(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS]);
int agc_weighted_apply_lut_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, size_t output_stride, uint32_t width, uint32_t height,
    const uint16_t lut[AGC_WEIGHTED_BINS]);
/* Normalize RAW12 using the same immutable tone result as the ISP nodes,
 * then pack the normalized RAW12 times 16. Offset/gain are fused into this pass.
 * Clamp UINT16 input into RAW12. Returns 0 on success or -1 on error.
 * Input and output must be disjoint or exactly in-place with a packed stride.
 */
int agc_weighted_prepare_tone_u12(const uint16_t *input, size_t input_stride,
    uint16_t *output, uint32_t width, uint32_t height, const AGC_WEIGHTED_TONE *tone);

AGC_WEIGHTED_WORKER *agc_weighted_worker_start(uint32_t width, uint32_t height);
/* Pack once if the job-copy pass did not produce a preview. NULL tone uses
 * identity scaling for AGC Off and requires no background worker. */
int agc_pack_preview(const uint16_t *input, size_t stride, uint32_t width, uint32_t height,
    const AGC_WEIGHTED_TONE *tone, AGC_ISP_PREVIEW *preview);
/* Stop and join the calculator after the RAW caller has exited. */
void agc_weighted_worker_stop(AGC_WEIGHTED_WORKER *worker);
/* The RAW thread owns reset/update and the returned LUT. Reset starts a new
 * history, keeping the last usable LUT until a result from the new history arrives. */
void agc_weighted_worker_reset(AGC_WEIGHTED_WORKER *worker);
/* Discard the active result at an AGC mode boundary. */
void agc_lut_worker_clear(AGC_WEIGHTED_WORKER *worker);
/* Call once per processed RAW frame. Submit when the worker is idle and use
 * the latest completed LUT. A NULL LUT means the first usable job is pending.
 * The returned LUT remains usable until the next call on the RAW thread.
 * Supply one set of AGC parameters. An optional ISP
 * preview can be filled in the same pass as a new job's input copy.
 * Both AGC modes take their statistics from unfiltered input (Q3 rounded
 * to RAW12). Only the display uses the temporal history.
 * Keep the packed preview separate from input. If ready is false and a
 * LUT is available, the caller must pack the preview. */
int agc_lut_worker_update_frame(AGC_WEIGHTED_WORKER *worker, const uint16_t *input,
    size_t stride, const AGC_WEIGHTED_PARAMS *params, const AGC_HISTOGRAM_P1_P99_PARAMS *histogram_params,
    const AGC_WEIGHTED_LUT **lut, AGC_ISP_PREVIEW *preview);
#endif
