#ifndef LIVEVIEW_PERFORMANCE_H
#define LIVEVIEW_PERFORMANCE_H

#include <stdint.h>
#include <time.h>

typedef struct {
	uint64_t count, total, max;
} LIVEVIEW_TIMING;

/* Private to the RAW thread until it publishes a completed iteration. */
typedef struct {
	uint64_t captured, pull_failed, fps_skipped, runtime_skipped, lut_pending, submitted;
	uint64_t combined_reused, lut_borrowed, capture_gaps, last_capture_us;
	LIVEVIEW_TIMING pull, correction, agc, isp_wait, tone, raw, calibration;
} LIVEVIEW_RAW_STATS;

/* Read and published under g_raw_input_lock. No per-frame output or allocation. */
typedef struct {
	uint64_t started_us, isp_since_us, processed, unmatched, no_host, color_failed;
	LIVEVIEW_RAW_STATS raw;
	LIVEVIEW_TIMING isp, mirror, pseudo;
} LIVEVIEW_PERFORMANCE;

static inline uint64_t liveview_now_us(void)
{
	struct timespec ts;
	if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
	return (uint64_t)ts.tv_sec * 1000000U + (uint64_t)ts.tv_nsec / 1000U;
}

static inline void liveview_measure(LIVEVIEW_TIMING *timing, uint64_t start, uint64_t end)
{
	if (!start || end < start) return;
	uint64_t elapsed = end - start;
	++timing->count;
	timing->total += elapsed;
	if (elapsed > timing->max) timing->max = elapsed;
}

/* Compare successive VCAP timestamps, before the application FPS selector.
 * Count unusually long intervals, not an inferred number of lost frames. */
static inline void liveview_count_capture(LIVEVIEW_RAW_STATS *raw, uint64_t timestamp,
	uint32_t source_fps)
{
	++raw->captured;
	if (raw->last_capture_us && timestamp > raw->last_capture_us &&
	    timestamp - raw->last_capture_us > 1500000U / source_fps)
		++raw->capture_gaps;
	raw->last_capture_us = timestamp;
}

#endif
