#ifndef OUTPUT_ROUTE_H
#define OUTPUT_ROUTE_H

#include "hdal.h"
#include "../liveview.h"

typedef struct {
    int route;
    unsigned submitted, dropped;
    HD_RESULT error;
} OUTPUT_ROUTE_STATUS;

typedef struct {
    int uvc, dsi;
} OUTPUT_TARGETS;

/* The control path may switch routes while the display thread is running.
 * Stop runs after the producer joins, before releasing the video pools. */
HD_RESULT output_route_set(int route);
int output_route_get(void);
OUTPUT_ROUTE_STATUS output_route_status(void);
HD_RESULT output_route_stop(void);

/* Take one snapshot per display frame. Keep USB/CDC open in DSI Only. */
static inline OUTPUT_TARGETS output_route_targets(int route, int host_streaming)
{
    return (OUTPUT_TARGETS){host_streaming && route != LIVEVIEW_OUTPUT_DSI,
                            route != LIVEVIEW_OUTPUT_UVC};
}

/* Returns 1 only if VideoOut accepted a reference to this frame. */
int output_route_push_dsi(const HD_VIDEO_FRAME *frame);

#endif
