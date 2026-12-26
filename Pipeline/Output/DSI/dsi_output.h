#ifndef DSI_OUTPUT_H
#define DSI_OUTPUT_H

#include "hdal.h"

/* Serialized by output_route. Stop releases partial starts and can be retried. */
HD_RESULT dsi_output_start(void);
HD_RESULT dsi_output_stop(void);
int dsi_output_started(void);
HD_RESULT dsi_output_push(const HD_VIDEO_FRAME *frame);

#endif
