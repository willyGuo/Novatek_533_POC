#ifndef PIPELINE_EXPORT_RECORDING_H
#define PIPELINE_EXPORT_RECORDING_H

#include "../liveview_internal.h"
#include "export_status.h"

void raw_recording_stop(const char *reason);
int liveview_bpr_capture_active(void);
/* A successful begin holds the export lock until end. */
int raw_recording_begin_bpr_update(void);
void raw_recording_end_bpr_update(void);
int raw_recording_transfer_pending(void);
unsigned raw_recording_reserve(int bpr_bypassed);
void raw_recording_cancel_reservation(void);
void raw_recording_queue(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *input,
	HD_VIDEO_FRAME *corrected, HD_VIDEO_FRAME *agc, int repair_original);

#endif
