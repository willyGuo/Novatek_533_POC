#ifndef PIPELINE_EXPORT_RAW_TRANSFER_H
#define PIPELINE_EXPORT_RAW_TRANSFER_H

#include "../liveview_internal.h"

int snapshot_writer_start(void);
void snapshot_writer_stop(void);
int raw_export_claim_ffc(LIVEVIEW_FFC_RAW_CAPTURE *capture);
void raw_export_release_ffc(LIVEVIEW_FFC_RAW_CAPTURE *capture);

#endif
