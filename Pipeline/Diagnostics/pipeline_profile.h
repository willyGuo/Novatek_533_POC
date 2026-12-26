#ifndef PIPELINE_DIAGNOSTICS_PIPELINE_PROFILE_H
#define PIPELINE_DIAGNOSTICS_PIPELINE_PROFILE_H

#include "hdal.h"

/* Sample one in seven RAW attempts to cover both detail-filter phases.
 * Record successful submissions only. No printing or blocking on the RAW
 * thread; the menu copies the latest eight samples before formatting. */
enum { RAW_PROFILE_SAMPLES = 8, RAW_PROFILE_STAGES = 6 };

UINT64 raw_profile_us(void);
void raw_profile_record(const UINT64 *times);
void raw_profile_print(void);
void raw_profile_reset(void);

#endif
