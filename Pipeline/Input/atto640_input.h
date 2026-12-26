#ifndef ATTO640_INPUT_H
#define ATTO640_INPUT_H

#include "hdal.h"

#define ATTO640_INPUT_ACTIVE_WIDTH 640U
#define ATTO640_INPUT_RX_WIDTH (ATTO640_INPUT_ACTIVE_WIDTH + 8U)
#define ATTO640_INPUT_POOL_WIDTH 672U /* 648 RAW16 samples rounded up to 64-byte row alignment */

/* Only the VCAP owner writes or maps frames. Stop runs after the owner joins. */
HD_RESULT atto640_input_frame(HD_VIDEO_FRAME *frame, UINT32 block_bytes);
HD_RESULT atto640_input_stop(void);

#endif
