#ifndef MIPI_RAW_H
#define MIPI_RAW_H

#include "hdal.h"
#include "mipi_format.h"

HD_RESULT mipi_raw_start(void);
void mipi_raw_request_stop(void);
HD_RESULT mipi_raw_stop(void);
unsigned mipi_raw_skipped(void);
void mipi_raw_reset_stats(void);

/* One RAW producer. Every successful reservation must be finished, even on
 * a failed copy. The worker never accesses a VCAP or correction buffer. */
uint8_t *mipi_raw_reserve(unsigned ticket, const HD_VIDEO_FRAME *capture);
void mipi_raw_finish(int copy_result);

#endif
