#ifndef DSI_VIDEO_H
#define DSI_VIDEO_H

#include "hdal.h"

/* Serialized with LCD0 push and Stop. Only static patterns may reuse pixels. */
HD_RESULT dsi_video_prepare(const HD_VIDEO_FRAME *source, unsigned pattern, int color,
                            HD_VIDEO_FRAME *frame);
HD_RESULT dsi_video_release(void);

#endif
