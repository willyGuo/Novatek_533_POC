#ifndef PIPELINE_PROCESSING_TONE_CONTROL_H
#define PIPELINE_PROCESSING_TONE_CONTROL_H

#include "../liveview_internal.h"

HD_RESULT liveview_bypass_initial_isp_tone(void);
int liveview_prepare_agc_lut(
	VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *input, int input_patched, HD_VIDEO_FRAME *output,
	const RAW_INPUT_SLOT *slot, HD_VIDEO_FRAME *scaled_input, int capture_raw,
	const AGC_WEIGHTED_PARAMS *params, const AGC_HISTOGRAM_P1_P99_PARAMS *histogram_params,
	const AGC_WEIGHTED_LUT **lut);
HD_RESULT liveview_program_weighted_tone(VIDEO_LIVEVIEW *stream, const AGC_WEIGHTED_LUT *lut);
HD_RESULT liveview_apply_agc_request(VIDEO_LIVEVIEW *stream);
void liveview_recover_agc_failure(VIDEO_LIVEVIEW *stream);
void liveview_capture_baseline_tone(void);

#endif
