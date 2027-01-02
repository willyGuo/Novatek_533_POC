#ifndef PIPELINE_CALIBRATION_FFC_SEQUENCE_H
#define PIPELINE_CALIBRATION_FFC_SEQUENCE_H

#include "../liveview_internal.h"

/* Only the startup thread owns these borrowed planes, before RAW starts. */
typedef struct {
	HD_VIDEO_FRAME frames[FFC_AVERAGE_FRAME_COUNT];
	UINT64 opened_ms;
} STARTUP_FFC;

int liveview_capture_startup_ffc(VIDEO_LIVEVIEW *stream, STARTUP_FFC *dark, UINT32 wait_ms);
int liveview_finish_startup_ffc(VIDEO_LIVEVIEW *stream, const STARTUP_FFC *dark);
int liveview_request_ffc_operation(int kind, LIVEVIEW_FFC_RAW_CAPTURE *capture);
int liveview_request_ffc_test(void);
int liveview_request_shading_calibration(void);
int liveview_take_ffc_test_request(LIVEVIEW_FFC_RAW_CAPTURE **capture);
int liveview_ffc_request_pending(void);
void liveview_finish_ffc_test(int result);
void liveview_set_ffc_test_worker_active(int active);
int liveview_prepare_shutter_interval(UINT64 *next_ms);
int liveview_poll_corrections(UINT64 *tdc_next_update_ms);
int liveview_run_shading_calibration(VIDEO_LIVEVIEW *stream,
	UINT64 *tdc_next);
int liveview_run_shutter_calibration_cycle(
	VIDEO_LIVEVIEW *p_stream0,
	UINT64 *tdc_next_update_ms,
	int test_mode, int force_ffc, LIVEVIEW_FFC_RAW_CAPTURE *capture);

#endif
