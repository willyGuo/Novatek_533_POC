#ifndef PIPELINE_CALIBRATION_CALIBRATION_CONTROL_H
#define PIPELINE_CALIBRATION_CALIBRATION_CONTROL_H

#include "../liveview_internal.h"

int liveview_copy_next_raw(UINTPTR dst_va, UINT32 size);
void liveview_service_raw_copy(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *frame, int repair_copy);
int liveview_on_manual_calibration_state(const char *name, int active);
void liveview_cancel_raw_copy(void);
int liveview_raw_copy_pending(void);

#endif
