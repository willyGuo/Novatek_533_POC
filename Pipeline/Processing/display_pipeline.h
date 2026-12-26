#ifndef PIPELINE_PROCESSING_DISPLAY_PIPELINE_H
#define PIPELINE_PROCESSING_DISPLAY_PIPELINE_H

#include "../liveview_internal.h"

HD_RESULT set_proc_cfg(HD_PATH_ID *p_video_proc_ctrl, HD_DIM* p_max_dim, HD_OUT_ID _out_id);
HD_RESULT set_proc_param(HD_PATH_ID video_proc_path, HD_DIM* p_dim,
	HD_VIDEO_PXLFMT pxlfmt, UINT32 depth);
HD_RESULT liveview_set_proc_input_direction(HD_PATH_ID path);
void *display_pipeline_thread(void *arg);

#endif
