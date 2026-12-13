#ifndef VPE_MIRROR_H
#define VPE_MIRROR_H
#include "hdal.h"

#define VPE_MIRROR_BUFFER_COUNT 2U

HD_RESULT vpe_mirror_start(UINT32 width, UINT32 height, UINT32 buffer_size);
HD_RESULT vpe_mirror_stop(void);
/* A separate output stays reserved until the caller retires its JPEG. */
HD_RESULT vpe_mirror_process(HD_VIDEO_FRAME *input, HD_VIDEO_FRAME **output,
 int *separate_output);
HD_RESULT vpe_mirror_release(HD_VIDEO_FRAME *output);
#endif
