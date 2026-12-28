#ifndef DISPLAY_TEST_PATTERN_H
#define DISPLAY_TEST_PATTERN_H

#include "hdal.h"

#define DISPLAY_TEST_PATTERN_BUFFER_COUNT 3U

HD_RESULT display_test_pattern_set(unsigned id);
unsigned display_test_pattern_get(void);
/* The display worker leases one descriptor at a time. After a failed JPEG
 * completion it leaves the lease held until the encoder has stopped. */
int display_test_pattern_acquire(HD_VIDEO_FRAME *frame);
void display_test_pattern_complete(void);
/* Called after the display worker joins and both outputs have stopped. */
HD_RESULT display_test_pattern_stop(void);

#endif
