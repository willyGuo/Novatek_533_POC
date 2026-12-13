#ifndef FRAME_LEASE_H
#define FRAME_LEASE_H

#include "hdal.h"

/* One owner thread while running; Stop may retry only after joining it. */
typedef struct {
    HD_VIDEO_FRAME frame;
    int held;
} FRAME_LEASE;

typedef HD_RESULT (*FRAME_PULL_FN)(HD_PATH_ID, HD_VIDEO_FRAME *, INT32);
typedef HD_RESULT (*FRAME_RELEASE_FN)(HD_PATH_ID, HD_VIDEO_FRAME *);

static inline HD_RESULT frame_lease_pull(FRAME_LEASE *lease,
    FRAME_PULL_FN pull, HD_PATH_ID path, HD_VIDEO_FRAME *frame, INT32 wait_ms)
{
    HD_RESULT ret;
    if (lease->held) return HD_ERR_NG;
    ret = pull(path, frame, wait_ms);
    if (ret == HD_OK) {
        lease->frame = *frame;
        lease->held = 1;
    }
    return ret;
}

static inline HD_RESULT frame_lease_release(FRAME_LEASE *lease,
    FRAME_RELEASE_FN release, HD_PATH_ID path)
{
    HD_RESULT ret;
    HD_VIDEO_FRAME descriptor;
    if (!lease->held) return HD_OK;
    /* Keep the original even if an unsuccessful SDK call modifies its input. */
    descriptor = lease->frame;
    ret = release(path, &descriptor);
    if (ret == HD_OK) lease->held = 0;
    return ret;
}
#endif
