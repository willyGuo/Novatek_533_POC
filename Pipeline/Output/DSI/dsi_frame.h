#ifndef DSI_FRAME_H
#define DSI_FRAME_H

#include "hdal.h"
#include "mipi_format.h"

/* Each producer owns a zero-initialized surface. HDAL retains its own VB
 * reference on submission. Acquire returns the previous application lease. */
typedef struct {
    HD_VIDEO_FRAME frame;
    uint8_t *pixels;
} DSI_FRAME;

HD_RESULT dsi_frame_acquire(DSI_FRAME *out);
HD_RESULT dsi_frame_release(DSI_FRAME *out);

#endif
