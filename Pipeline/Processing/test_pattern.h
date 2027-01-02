#ifndef DISPLAY_TEST_PATTERN_H
#define DISPLAY_TEST_PATTERN_H

#include "hdal.h"

#define DISPLAY_TEST_PATTERN_BUFFER_COUNT 3U
#define DISPLAY_PATTERN_PENDING (-1)

unsigned display_test_pattern_get(void);
/* Includes the RAW-to-pattern transition before the pattern is published. */
int display_test_pattern_active(void);
/* Returns a leased ID, zero for camera or DISPLAY_PATTERN_PENDING
 * to hold MIPI while UVC continues with camera frames. After a failed JPEG
 * completion it leaves the lease held until the encoder has stopped. */
int display_test_pattern_acquire(HD_VIDEO_FRAME *frame);
void display_test_pattern_complete(void);
/* Called after the display worker joins and both outputs have stopped. */
HD_RESULT display_test_pattern_stop(void);

#endif
