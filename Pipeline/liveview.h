#ifndef LIVEVIEW_H
#define LIVEVIEW_H
#include <stddef.h>
#include <stdint.h>
#include "../Correction/TDC/tdc_diagnostic.h"

#define LIVEVIEW_MAX_UVC_FPS 60U

void liveview_control_lock(void);
void liveview_control_unlock(void);
/* Call under the control lock after the upload is committed.
 * Returns 0 when loaded, 1 when stopped, or -1 on reload failure. */
int liveview_reload_uploaded_table(int is_bpr);
/* Remote RAW stages: -1 all (snapshot), 0 original, 1 corrected, 2 agc, 3 dns. */
enum {
	LIVEVIEW_RAW_START_OK = 0,
	LIVEVIEW_RAW_START_INVALID = -1,
	LIVEVIEW_RAW_START_UNAVAILABLE = -2,
	LIVEVIEW_RAW_START_BUSY = -3,
	LIVEVIEW_RAW_START_AGC_DISABLED = -4,
	LIVEVIEW_RAW_START_DENOISE_DISABLED = -5,
	LIVEVIEW_RAW_START_SHUTTER_CLOSED = -6,
	LIVEVIEW_RAW_START_DPC_BYPASS_FAILED = -7,
};
int liveview_remote_snapshot(int stage,uint32_t request_id);
int liveview_remote_record_start(int stage,unsigned count,uint32_t request_id);
int liveview_remote_bpr_record_start(unsigned count,uint32_t request_id);
void liveview_remote_bpr_cancel(void);
void liveview_remote_record_stop(void);
int liveview_remote_capture_busy(void);
int liveview_remote_status(char *out,size_t capacity);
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
} LIVEVIEW_FFC_RAW_CAPTURE;
int liveview_remote_ffc_raw(LIVEVIEW_FFC_RAW_CAPTURE *capture);
void liveview_release_ffc_raw(LIVEVIEW_FFC_RAW_CAPTURE *capture);
int liveview_remote_shutter(int open);
int liveview_remote_gamma(int enabled);
int liveview_read_gsk(uint16_t *value);
int liveview_write_gsk(uint16_t value);
int liveview_init(void);
int liveview_start(void);
void liveview_stop(void);
int liveview_restart(void);
int liveview_is_running(void);
int liveview_get_result(void);
int liveview_get_shutter_fault(void);
/* Returns 0 when applied, 1 when stopped (CFG only), -1 on failure. */
int liveview_set_bpr_enabled(int enabled);
int liveview_set_nuc_enabled(int enabled);
/* FFC returns 2 while its first calibration is queued, 1 when stopped. */
int liveview_set_ffc_enabled(int enabled);
int liveview_apply_shutter_close_wait_ms(unsigned int wait_ms);
int liveview_set_shutter_interval_sec(unsigned int interval_sec);
void liveview_set_mirror(int enabled);
int liveview_get_mirror(void);
int liveview_set_fps(unsigned int fps);
unsigned int liveview_get_fps(void);
int liveview_set_output_mode(unsigned int mode);
unsigned int liveview_get_output_mode(void);
void liveview_set_startup_skip_frames(unsigned int frame_count);
unsigned int liveview_get_startup_skip_frames(void);
void liveview_set_runtime_skip_frames(unsigned int frame_count);
unsigned int liveview_get_runtime_skip_frames(void);
void liveview_set_shutter_close_wait_ms(unsigned int wait_ms);
unsigned int liveview_get_shutter_close_wait_ms(void);
int liveview_menu_run(void);
void liveview_deinit(void);

#endif
