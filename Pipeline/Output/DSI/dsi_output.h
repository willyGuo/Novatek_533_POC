#ifndef DSI_OUTPUT_H
#define DSI_OUTPUT_H

#include "hdal.h"
#include "../output_types.h"

/* Serialized by output_route. Stop releases partial starts and can be retried. */
HD_RESULT dsi_output_start(int raw, int pattern, OUTPUT_ERROR *error);
/* Called only when output_route crosses the video/RAW boundary. */
HD_RESULT dsi_output_set_raw(int raw, int pattern, OUTPUT_ERROR *error);
HD_RESULT dsi_output_stop(void);
int dsi_output_started(void);
HD_RESULT dsi_output_push(const HD_VIDEO_FRAME *frame, unsigned pattern, int *queue_full);

#endif
