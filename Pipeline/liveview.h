#ifndef LIVEVIEW_H
#define LIVEVIEW_H
#include <stddef.h>
#include <stdint.h>
#include "Output/output_types.h"
#include "../Device/Sensor/ATTO640/atto640_register.h"
#include "../Correction/TDC/tdc_diagnostic.h"

/* Sensor timing is fixed. The configured FPS paces both UVC and MIPI. */
#define LIVEVIEW_CAPTURE_FPS 60U
#define LIVEVIEW_MIN_UVC_FPS 30U
#define LIVEVIEW_MAX_UVC_FPS 60U

/* The host command and UART paths hold liveview_control_lock while updating CFG. */
int liveview_set_output_route(int route, int source, OUTPUT_ERROR *error);
int liveview_get_output_route(void);

#define LIVEVIEW_TEST_PATTERN_MAX 10U
/* Positive patterns replace MIPI RAW with video on all active outputs.
 * Zero only clears the runtime pattern, leaving a RAW selection alone. */
const char *liveview_remote_test_pattern(unsigned pattern);
/* Called under the control lock after a successful video/RAW source write. */
void liveview_clear_test_pattern(void);

static inline int liveview_fps_supported(long fps)
{
	return fps == LIVEVIEW_MIN_UVC_FPS || fps == LIVEVIEW_MAX_UVC_FPS;
}

void liveview_control_lock(void);
void liveview_control_unlock(void);

/* One corrected, unmirrored frame. Values retain any fractional NUC bits. */
typedef struct {
    unsigned x, y, value;
} LIVEVIEW_RAW_POINT;
typedef struct {
    LIVEVIEW_RAW_POINT minimum, maximum, center;
    unsigned counts_per_dn;
} LIVEVIEW_RAW_POINTS;
const char *liveview_read_raw_points(LIVEVIEW_RAW_POINTS *result);

/* Call under the control lock for a manual reload or a committed upload.
 * Returns 0 when loaded, 1 when stopped, or -1 on reload failure. */
int liveview_reload_uploaded_table(int is_bpr);
/* Remote RAW stages: -1 all (snapshot), 0 original, 1 corrected, 2 agc. */
enum {
	LIVEVIEW_RAW_START_OK = 0,
	LIVEVIEW_RAW_START_INVALID = -1,
	LIVEVIEW_RAW_START_UNAVAILABLE = -2,
	LIVEVIEW_RAW_START_BUSY = -3,
	LIVEVIEW_RAW_START_AGC_DISABLED = -4,
	LIVEVIEW_RAW_START_SHUTTER_CLOSED = -6,
};
int liveview_remote_snapshot(int stage,uint32_t request_id);
int liveview_remote_record_start(int stage,unsigned count,uint32_t request_id);
int liveview_remote_bpr_record_start(unsigned count,uint32_t request_id);
void liveview_remote_bpr_cancel(void);
void liveview_remote_record_stop(void);
int liveview_remote_capture_busy(void);
int liveview_remote_status(char *out,size_t capacity);
/* Read-only counters since the current pipeline start. */
/* SDK parameter readback, serialized with live frame curve updates and Stop. */
typedef struct {
    uint32_t pipeline_id;
    uint64_t revision;
    const char *agc;
    unsigned enabled, mode, manual, auto_select;
    unsigned normalization_offset_dn, normalization_gain;
    uint16_t left[65], right[17];
    uint8_t input_yv_blend[9];
} LIVEVIEW_TONE_CURVE;
const char *liveview_read_tone_curve(LIVEVIEW_TONE_CURVE *out);
typedef enum {
	LIVEVIEW_NUC_START, LIVEVIEW_NUC_LOW, LIVEVIEW_NUC_HIGH,
	LIVEVIEW_NUC_FINISH_LOW, LIVEVIEW_NUC_FINISH_HIGH, LIVEVIEW_NUC_CANCEL
} LIVEVIEW_NUC_ACTION;
const char *liveview_remote_nuc(LIVEVIEW_NUC_ACTION action, void *raw);
/* A NULL temperature output omits that component's read. */
const char *liveview_remote_tdc_capture(void *raw, float *sensor, float *lens);
const char *liveview_install_tdc_table(const char *temporary, int sensor_table);
int liveview_reload_tdc_tables(void);
int liveview_tdc_can_load_tables(void);
int liveview_tdc_status(char *out, size_t capacity);
const char *liveview_run_tdc_diagnostic(TDC_DIAGNOSTIC *result);
int liveview_remote_ffc(int shading);
#define LIVEVIEW_FFC_RAW_COUNT 4U
typedef struct {
    unsigned char *frames; /* Original and FFC input, interleaved by sample. */
    uint64_t timestamp_us[LIVEVIEW_FFC_RAW_COUNT];
    size_t frame_bytes;
    unsigned width, height, count;
    int shutter_reopened;
    int input_q3;
} LIVEVIEW_FFC_RAW_CAPTURE;
int liveview_remote_ffc_raw(LIVEVIEW_FFC_RAW_CAPTURE *capture);
void liveview_release_ffc_raw(LIVEVIEW_FFC_RAW_CAPTURE *capture);
int liveview_manual_calibration_busy(void);
int liveview_shutter_calibrating(void);
int liveview_manual_shutter_command(int open);
int liveview_remote_shutter(int open);
int liveview_remote_gamma(int enabled);
int liveview_read_sensor(ATTO_SENSOR_FIELD field, uint16_t *value);
int liveview_write_sensor(ATTO_SENSOR_FIELD field, uint16_t value);
int liveview_init(void);
int liveview_start(void);
/* Nonzero means cleanup is incomplete and Stop can be retried. */
int liveview_stop(void);
int liveview_restart(void);
int liveview_is_running(void);
int liveview_get_result(void);
int liveview_get_shutter_fault(void);
/* Returns 0 when applied, 1 when stopped (CFG only), -1 on failure. */
int liveview_set_bpr_enabled(int enabled);
void liveview_set_runtime_bpr_enabled(int enabled);
int liveview_set_nuc_enabled(int enabled);
/* FFC returns 2 while its first calibration is queued, 1 when stopped. */
int liveview_set_ffc_enabled(int enabled);
int liveview_apply_shutter_close_wait_ms(unsigned int wait_ms);
int liveview_set_shutter_interval_sec(unsigned int interval_sec);
void liveview_set_mirror(int enabled);
int liveview_get_mirror(void);
int liveview_set_fps(unsigned int fps);
unsigned int liveview_get_fps(void);
void liveview_set_startup_skip_frames(unsigned int frame_count);
unsigned int liveview_get_startup_skip_frames(void);
void liveview_set_shutter_close_wait_ms(unsigned int wait_ms);
unsigned int liveview_get_shutter_close_wait_ms(void);
int liveview_menu_run(void);
void liveview_deinit(void);

#endif
