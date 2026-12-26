#ifndef PIPELINE_BUFFER_FRAME_SYNC_H
#define PIPELINE_BUFFER_FRAME_SYNC_H

#include "../liveview_internal.h"

HD_RESULT raw_input_begin(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *input);
void raw_input_cancel(VIDEO_LIVEVIEW *stream);
void raw_input_reset_after_stop(VIDEO_LIVEVIEW *stream);
void raw_input_complete(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *output);
HD_RESULT raw_input_wait(VIDEO_LIVEVIEW *stream);
HD_RESULT raw_input_drain(VIDEO_LIVEVIEW *stream);
void raw_input_wake(void);

#endif
