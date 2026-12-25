#ifndef VTEMP_CAPTURE_H
#define VTEMP_CAPTURE_H

#include "hdal.h"

#define VTEMP_ACTIVE_WIDTH 640U
#define VTEMP_RX_WIDTH (VTEMP_ACTIVE_WIDTH + 8U)
#define VTEMP_POOL_WIDTH 672U /* 648 RAW16 samples rounded up to 64-byte row alignment */

/* Only the VCAP owner writes or maps frames. Stop runs after the owner joins. */
HD_RESULT vtemp_capture_frame(HD_VIDEO_FRAME *frame, UINT32 block_bytes);
HD_RESULT vtemp_capture_stop(void);

#endif
