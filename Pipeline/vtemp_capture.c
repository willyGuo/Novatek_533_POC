/* ATTO640 VTEMP_D travels in the parallel interline clocks, not in the active image. */
#include "vtemp_capture.h"
#include "../Device/SensorTemp/sensor_temp.h"
#include <pthread.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#endif

#define VTEMP_ROWS 480U
#define VTEMP_CODES 4096U
#define VTEMP_WINDOW 30U
#define VTEMP_MIN_FRAMES 4U
#define VTEMP_FRESH_MS 1000U

/* One noncached mapping per capture block, retained only until Liveview Stop.
 * Keep the histogram off the capture stack. Neither is accessed by readers. */
static struct {
	UINTPTR pa;
	UINT32 bytes;
	void *va;
} maps[32];
static uint16_t histogram[VTEMP_CODES];

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static struct {
	uint64_t ms;
	uint32_t q4;
} samples[VTEMP_WINDOW];
static unsigned next_sample, count;

static uint64_t monotonic_ms(void)
{
	struct timespec ts;
	if (clock_gettime(CLOCK_MONOTONIC, &ts)) return 0;
	return (uint64_t)ts.tv_sec * 1000U + (uint64_t)ts.tv_nsec / 1000000U;
}

int vtemp_d_read(VTEMP_D_READING *out)
{
	if (!out) return -1;
	unsigned n = 0, age = 0;
	uint32_t sum = 0;
	pthread_mutex_lock(&lock);
	const uint64_t now = monotonic_ms();
	for (; n < count; ++n) {
		const unsigned i = (next_sample + VTEMP_WINDOW - 1U - n) % VTEMP_WINDOW;
		if (now < samples[i].ms || now - samples[i].ms >= VTEMP_FRESH_MS) break;
		if (!n) age = (unsigned)(now - samples[i].ms);
		sum += samples[i].q4;
	}
	pthread_mutex_unlock(&lock);
	if (n < VTEMP_MIN_FRAMES) return -1;
	/* int13 conversion: 12-bit B13..B2 codes, with four fractional bits. */
	*out = (VTEMP_D_READING){ .celsius = (float)(355.65 - 0.00684 * sum / n),
		.frames = n, .age_ms = age };
	return 0;
}

static void sample_tail(const uint8_t *plane, unsigned stride)
{
	unsigned n = 0, low = VTEMP_CODES, high = 0;
	for (unsigned y = 0; y < VTEMP_ROWS; ++y) {
		/* Skip the first four clocks to allow settling. The last four are
		 * aligned and inside the received row even without any padding. */
		const uint8_t *src = plane + y * stride + (VTEMP_RX_WIDTH - 4U) * 2U;
		uint16_t v[4];
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
		vst1_u8((uint8_t *)v, vld1_u8(src));
#else
		memcpy(v, src, sizeof(v));
#endif
		for (unsigned x = 0; x < 4; ++x) {
			const unsigned code = v[x];
			if (code >= VTEMP_CODES) continue;
			if (code < low) low = code;
			if (code > high) high = code;
			++histogram[code];
			++n;
		}
	}
	/* Drop 10 percent of the observations at each end, including partial bins. */
	const unsigned trim = n / 10U;
	unsigned sum = 0, rank = 0;
	for (unsigned code = low; code <= high; ++code) {
		if (!histogram[code]) continue;
		unsigned begin = rank;
		rank += histogram[code];
		histogram[code] = 0;
		if (begin < trim) begin = trim;
		const unsigned end = rank < n - trim ? rank : n - trim;
		if (end > begin) sum += (end - begin) * code;
	}
	const unsigned kept = n - 2U * trim;
	/* Reject missing, stuck-low and full-scale tails. Never report an ADC substitute. */
	if (n < 100U || !sum || sum == kept * (VTEMP_CODES - 1U)) return;
	const uint32_t q4 = (sum * 16U + kept / 2U) / kept;
	const uint64_t ms = monotonic_ms();
	if (!ms) return;
	pthread_mutex_lock(&lock);
	samples[next_sample].ms = ms;
	samples[next_sample].q4 = q4;
	next_sample = (next_sample + 1U) % VTEMP_WINDOW;
	if (count < VTEMP_WINDOW) ++count;
	pthread_mutex_unlock(&lock);
}

static const uint8_t *map_capture(UINTPTR pa, UINT32 bytes)
{
	for (unsigned i = 0; i < sizeof(maps) / sizeof(maps[0]); ++i) {
		if (maps[i].va) {
			if (maps[i].pa == pa) return maps[i].bytes >= bytes ? maps[i].va : NULL;
			continue;
		}
		void *va = hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_NONCACHE, pa, bytes);
		if (!va || va == (void *)-1) return NULL;
		maps[i].pa = pa;
		maps[i].bytes = bytes;
		maps[i].va = va;
		return va;
	}
	return NULL;
}

HD_RESULT vtemp_capture_frame(HD_VIDEO_FRAME *frame, UINT32 block_bytes)
{
	const unsigned width = frame->dim.w;
	if (width != VTEMP_RX_WIDTH && width != VTEMP_ACTIVE_WIDTH) return HD_ERR_NG;
	unsigned stride = frame->loff[0];
	if (stride < width * 2U) stride *= 2U; /* some VCAP descriptors count pixels */
	if (!frame->phy_addr[0] || (frame->phy_addr[0] & 1U) || frame->dim.h != VTEMP_ROWS ||
	    (frame->ph[0] && frame->ph[0] < VTEMP_ROWS) || stride < width * 2U ||
	    (stride & 3U) || stride > VTEMP_POOL_WIDTH * 2U) return HD_ERR_NG;

	if (width == VTEMP_RX_WIDTH) {
		UINTPTR pa = frame->blk ? hd_common_mem_blk2pa(frame->blk) : 0;
		if (!pa) pa = frame->phy_addr[0];
		const UINT32 plane_bytes = stride * VTEMP_ROWS;
		if (frame->phy_addr[0] < pa || plane_bytes > block_bytes ||
		    frame->phy_addr[0] - pa > block_bytes - plane_bytes) return HD_ERR_NG;
		const UINT32 offset = (UINT32)(frame->phy_addr[0] - pa);
		const uint8_t *mapped = map_capture(pa, offset + plane_bytes);
		/* A temperature mapping failure must not interrupt video. */
		if (mapped) sample_tail(mapped + offset, stride);
	}

	/* The lease still owns the original descriptor. Forward only the active
	 * columns and retain the actual byte distance to the next row. */
	frame->dim.w = VTEMP_ACTIVE_WIDTH;
	frame->pw[0] = VTEMP_ACTIVE_WIDTH;
	frame->ph[0] = VTEMP_ROWS;
	frame->loff[0] = stride;
	return HD_OK;
}

HD_RESULT vtemp_capture_stop(void)
{
	pthread_mutex_lock(&lock);
	next_sample = count = 0;
	pthread_mutex_unlock(&lock);
	HD_RESULT result = HD_OK;
	for (unsigned i = 0; i < sizeof(maps) / sizeof(maps[0]); ++i) {
		if (!maps[i].va) continue;
		if (hd_common_mem_munmap(maps[i].va, maps[i].bytes) == HD_OK)
			maps[i].va = NULL;
		else
			result = HD_ERR_NG; /* retain the mapping for a Stop retry */
	}
	return result;
}
