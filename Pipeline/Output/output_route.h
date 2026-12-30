#ifndef OUTPUT_ROUTE_H
#define OUTPUT_ROUTE_H

#include "hdal.h"
#include "output_types.h"

typedef struct {
    int route;
    unsigned submitted, dropped, overruns, restarts;
    HD_RESULT error;
    unsigned mipi_source, raw_skipped;
} OUTPUT_ROUTE_STATUS;

typedef struct {
    int uvc, dsi;
} OUTPUT_TARGETS;

/* The control path may switch routes while the display thread is running.
 * Stop runs after the producer joins, before releasing the video pools. */
HD_RESULT output_route_set(int route, int source, OUTPUT_ERROR *error);
/* A nonzero ticket identifies any active MIPI source, including video. */
unsigned output_mipi_ticket(void);
void output_route_video_changed(void);
int output_route_get(void);
OUTPUT_ROUTE_STATUS output_route_status(void);
/* Cancel pending DSI work before waiting for producers and USB to drain. */
void output_route_request_stop(void);
HD_RESULT output_route_stop(void);

/* Take one snapshot per display frame. Keep USB/CDC open in DSI Only. */
static inline OUTPUT_TARGETS output_route_targets(int route, int host_streaming)
{
    return (OUTPUT_TARGETS){host_streaming && route != LIVEVIEW_OUTPUT_DSI,
                            route != LIVEVIEW_OUTPUT_UVC};
}

/* Only the currently selected source may submit to LCD0. */
int output_route_push_dsi(const HD_VIDEO_FRAME *frame, unsigned ticket, unsigned pattern);
int output_route_push_raw(const HD_VIDEO_FRAME *frame, unsigned ticket);
void output_route_raw_failed(unsigned ticket, HD_RESULT error);

#endif
