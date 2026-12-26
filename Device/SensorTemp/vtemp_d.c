/* ATTO640 digital temperature. The capture owner updates one histogram.
 * Queries only lock the rolling sample window, never the frame data. */
#include "vtemp_d.h"
#include <pthread.h>
#include <string.h>
#include <time.h>
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#endif

#define VTEMP_CODES 4096U
#define VTEMP_WINDOW 30U
#define VTEMP_MIN_FRAMES 4U
#define VTEMP_FRESH_MS 1000U

_Static_assert(VTEMP_D_SAMPLES_PER_ROW * sizeof(uint16_t) == 8, "VTEMP_D NEON load width");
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

void vtemp_d_add_frame(const uint8_t *first_samples, unsigned stride_bytes)
{
	if (!first_samples || stride_bytes < VTEMP_D_SAMPLES_PER_ROW * sizeof(uint16_t)) return;
	unsigned n = 0, low = VTEMP_CODES, high = 0;
	for (unsigned y = 0; y < VTEMP_D_ROWS; ++y) {
		const uint8_t *src = first_samples + y * stride_bytes;
		uint16_t v[VTEMP_D_SAMPLES_PER_ROW];
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
		vst1_u8((uint8_t *)v, vld1_u8(src));
#else
		memcpy(v, src, sizeof(v));
#endif
		for (unsigned x = 0; x < VTEMP_D_SAMPLES_PER_ROW; ++x) {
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

void vtemp_d_reset(void)
{
	pthread_mutex_lock(&lock);
	next_sample = count = 0;
	pthread_mutex_unlock(&lock);
}
