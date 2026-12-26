#ifndef PIPELINE_INPUT_VIDEO_CAPTURE_H
#define PIPELINE_INPUT_VIDEO_CAPTURE_H

#include "../liveview_internal.h"

HD_RESULT set_cap_cfg(HD_PATH_ID *p_video_cap_ctrl);
HD_RESULT set_cap_param(HD_PATH_ID video_cap_path);
HD_RESULT liveview_cap_pull(VIDEO_LIVEVIEW *stream,
	HD_VIDEO_FRAME *frame, INT32 wait_ms);
HD_RESULT liveview_cap_release(VIDEO_LIVEVIEW *stream);
void skip_vcap_frame(VIDEO_LIVEVIEW *stream, UINT32 skip_cnt);

#endif
