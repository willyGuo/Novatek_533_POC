#ifndef PIPELINE_EXPORT_RAW_POINTS_H
#define PIPELINE_EXPORT_RAW_POINTS_H

#include "../liveview_internal.h"

unsigned raw_points_ticket(void);
void raw_points_service(unsigned ticket, VIDEO_LIVEVIEW *stream,
    const HD_VIDEO_FRAME *frame, int patched);
void raw_points_cancel(const char *reason);

#endif
