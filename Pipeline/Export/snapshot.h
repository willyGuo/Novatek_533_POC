#ifndef PIPELINE_EXPORT_SNAPSHOT_H
#define PIPELINE_EXPORT_SNAPSHOT_H

#include "../liveview_internal.h"

int queue_pipeline_snapshot(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *p_input_frame,
	HD_VIDEO_FRAME *p_final_frame,
	HD_VIDEO_FRAME *p_agc_output_frame, int repair_original);

#endif
