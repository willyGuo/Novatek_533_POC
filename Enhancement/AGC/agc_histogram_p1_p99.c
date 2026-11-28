#include "agc_histogram_p1_p99.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "agc_mode.h"
#if defined(__LINUX)
#include <pthread.h>
#else
#include <FreeRTOS_POSIX.h>
#include <FreeRTOS_POSIX/pthread.h>
#endif

/*
 * Histogram P1/P99 AGC core with a 12-bit mapping domain in UINT16.
 * Corrected input above 4095 saturates to 4095 before statistics/mapping;
 * it must not wrap into the low histogram bins.
 *
 * This file intentionally contains only the CPU algorithm. The liveview
 * owner is responsible for mapping HD_VIDEO_FRAME memory, synchronizing the
 * cache, and providing buffers whose lifetime covers this call.
 *
 * Input and output may be the same buffer for exact in-place processing, or
 * they may be separate non-overlapping buffers. Padding bytes at the end of a
 * row are not modified.
 */

#define AGC_RAW_BITS                 12U
#define AGC_RAW_MAX                  ((1U << AGC_RAW_BITS) - 1U)
#define AGC_HISTOGRAM_BIN_COUNT      (1U << AGC_RAW_BITS)
#define AGC_PERCENT_SCALE            100U
#define AGC_BRIGHTNESS_SCALE         256U
#define AGC_BRIGHTNESS_PREVIOUS_PERCENT 95U
#define MENU_OPTION_REFRESH          (-2)

static const AGC_HISTOGRAM_P1_P99_PARAMS g_histogram_defaults =
	AGC_HISTOGRAM_P1_P99_DEFAULT_PARAMS;
static AGC_HISTOGRAM_P1_P99_PARAMS g_histogram_params =
	AGC_HISTOGRAM_P1_P99_DEFAULT_PARAMS;
static pthread_mutex_t g_histogram_params_lock = PTHREAD_MUTEX_INITIALIZER;

static uint16_t agc_raw12_clamp(uint16_t value)
{
	return value > AGC_RAW_MAX ? (uint16_t)AGC_RAW_MAX : value;
}

void agc_histogram_p1_p99_get_default_params(
	AGC_HISTOGRAM_P1_P99_PARAMS *params)
{
	if (params != NULL) {
		*params = g_histogram_defaults;
	}
}

int agc_histogram_p1_p99_validate_params(
	const AGC_HISTOGRAM_P1_P99_PARAMS *params)
{
	if (params == NULL || params->temporal_previous_percent > 99U ||
	    params->minimum_span_dn > AGC_HISTOGRAM_P1_P99_MAX_SPAN_DN ||
	    params->percentile_high > 100U ||
	    params->percentile_low >= params->percentile_high) {
		return -1;
	}
	return 0;
}

int agc_histogram_p1_p99_set_params(
	const AGC_HISTOGRAM_P1_P99_PARAMS *params)
{
	if (agc_histogram_p1_p99_validate_params(params) != 0) {
		return -1;
	}
	pthread_mutex_lock(&g_histogram_params_lock);
	g_histogram_params = *params;
	pthread_mutex_unlock(&g_histogram_params_lock);
	return 0;
}

void agc_histogram_p1_p99_get_params(
	AGC_HISTOGRAM_P1_P99_PARAMS *params)
{
	if (params == NULL) {
		return;
	}
	pthread_mutex_lock(&g_histogram_params_lock);
	*params = g_histogram_params;
	pthread_mutex_unlock(&g_histogram_params_lock);
}

void agc_histogram_p1_p99_state_reset(AGC_HISTOGRAM_P1_P99_STATE *state)
{
	if (state != NULL) {
		memset(state, 0, sizeof(*state));
	}
}

static int agc_histogram_p1_p99_read_option(void)
{
	char buf[32];
	char *end;
	unsigned long value;

	printf(">> ");
	if (fgets(buf, sizeof(buf), stdin) == NULL) {
		return -1;
	}

	if (buf[0] == 'q' || buf[0] == 'Q') {
		return -1;
	}

	value = strtoul(buf, &end, 0);
	if (end == buf) {
		if (buf[0] != '\n' && buf[0] != '\r') {
			printf("Invalid option\n");
		}
		return MENU_OPTION_REFRESH;
	}
	while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') {
		end++;
	}
	if (*end != '\0' || value > INT_MAX) {
		printf("Invalid option\n");
		return MENU_OPTION_REFRESH;
	}

	return (int)value;
}

size_t agc_histogram_p1_p99_workspace_bins(void)
{
	return AGC_HISTOGRAM_BIN_COUNT;
}

static uint16_t smooth_threshold(uint16_t current, uint16_t previous, uint32_t previous_percent)
{
	return (uint16_t)(((uint32_t)current * (AGC_PERCENT_SCALE - previous_percent) +
		(uint32_t)previous * previous_percent + AGC_PERCENT_SCALE / 2U) / AGC_PERCENT_SCALE);
}

static void update_brightness_reference(AGC_HISTOGRAM_P1_P99_STATE *state,
					const uint32_t *histogram, uint32_t low,
					uint32_t high, uint64_t high_count,
					uint64_t pixel_count)
{
	uint32_t range = high - low;
	uint64_t output_sum = high_count * AGC_RAW_MAX;
	uint32_t current_q8;
	uint32_t bin;

	/* Bins at or above P99 are already counted by the percentile search. */
	for (bin = low + 1U; bin < high; ++bin) {
		if (histogram[bin]) {
			uint32_t mapped = (bin - low) * AGC_RAW_MAX / range;
			output_sum += (uint64_t)histogram[bin] * mapped;
		}
	}
	current_q8 = (uint32_t)((output_sum * AGC_BRIGHTNESS_SCALE + pixel_count / 2U) /
		pixel_count);
	if (state->brightness_valid) {
		current_q8 = (current_q8 * (AGC_PERCENT_SCALE - AGC_BRIGHTNESS_PREVIOUS_PERCENT) +
			state->brightness_q8 * AGC_BRIGHTNESS_PREVIOUS_PERCENT +
			AGC_PERCENT_SCALE / 2U) / AGC_PERCENT_SCALE;
	}
	state->brightness_q8 = current_q8;
	state->brightness_valid = 1;
}

static void build_minimum_span_lut(uint32_t *lut, uint32_t low, uint32_t high,
				   uint32_t span, uint32_t brightness_q8)
{
	uint32_t range = high - low;
	uint32_t offset = (uint32_t)(((uint64_t)brightness_q8 * (span - range) +
		(uint64_t)span * (AGC_BRIGHTNESS_SCALE / 2U)) / AGC_BRIGHTNESS_SCALE);
	uint32_t output_low = offset / span;
	uint32_t output_high = (AGC_RAW_MAX * range + offset) / span;
	uint32_t bin;

	for (bin = 0; bin <= low; ++bin) {
		lut[bin] = output_low;
	}
	for (; bin < high; ++bin) {
		uint32_t mapped = (bin - low) * AGC_RAW_MAX / range;
		lut[bin] = (mapped * range + offset) / span;
	}
	for (; bin < AGC_HISTOGRAM_BIN_COUNT; ++bin) {
		lut[bin] = output_high;
	}
}

/*
 * Return values:
 *   0  Linear AGC applied successfully.
 *   1  P99 <= P1; the input was saturated to RAW12 without stretching.
 *   2  Minimum-span linear mapping applied successfully.
 *  -1  Invalid pointer, size, stride, or workspace.
 */
int agc_histogram_p1_p99_apply_u14(const uint16_t *input,
				   uint32_t input_stride_bytes,
				   uint16_t *output,
				   uint32_t output_stride_bytes,
				   uint32_t width,
				   uint32_t height,
				   uint32_t *histogram_workspace,
				   size_t histogram_bins,
				   AGC_HISTOGRAM_P1_P99_STATE *state,
				   uint16_t *p1_result,
				   uint16_t *p99_result)
{
	AGC_HISTOGRAM_P1_P99_PARAMS params;
	uint64_t pixel_count;
	uint64_t low_target;
	uint64_t high_target;
	uint64_t cumulative;
	uint64_t high_count = 0U;
	uint16_t p1_value = 0;
	uint16_t p99_value = AGC_RAW_MAX;
	uint16_t current_p1;
	uint16_t current_p99;
	uint32_t x;
	uint32_t y;
	uint32_t bin;
	uint32_t range;
	int limit_span;

	agc_histogram_p1_p99_get_params(&params);
	if (input == NULL || output == NULL || histogram_workspace == NULL ||
	    state == NULL ||
	    width == 0U || height == 0U ||
	    histogram_bins < AGC_HISTOGRAM_BIN_COUNT ||
	    input_stride_bytes < width * sizeof(uint16_t) ||
	    output_stride_bytes < width * sizeof(uint16_t) ||
	    (input_stride_bytes & 1U) != 0U ||
	    (output_stride_bytes & 1U) != 0U) {
		return AGC_HISTOGRAM_P1_P99_STATUS_INVALID_ARGUMENT;
	}

	pixel_count = (uint64_t)width * height;
	if (pixel_count > UINT32_MAX) {
		return AGC_HISTOGRAM_P1_P99_STATUS_INVALID_ARGUMENT;
	}

	memset(histogram_workspace, 0,
	       AGC_HISTOGRAM_BIN_COUNT * sizeof(histogram_workspace[0]));

	for (y = 0; y < height; y++) {
		const uint16_t *input_row =
			(const uint16_t *)((const uint8_t *)input +
					     (size_t)y * input_stride_bytes);

		for (x = 0; x < width; x++) {
			bin = agc_raw12_clamp(input_row[x]);
			histogram_workspace[bin]++;
		}
	}

	/* Preserve the original integer tail ranks; P0/P100 select min/max. */
	low_target = pixel_count * params.percentile_low / AGC_PERCENT_SCALE;
	high_target = pixel_count *
		(AGC_PERCENT_SCALE - params.percentile_high) /
		AGC_PERCENT_SCALE;
	if (low_target == 0U) {
		low_target = 1U;
	}
	if (high_target == 0U) {
		high_target = 1U;
	}

	cumulative = 0U;
	for (bin = 0; bin < AGC_HISTOGRAM_BIN_COUNT; bin++) {
		cumulative += histogram_workspace[bin];
		if (cumulative >= low_target) {
			p1_value = (uint16_t)bin;
			break;
		}
	}

	for (bin = AGC_HISTOGRAM_BIN_COUNT; bin > 0U; bin--) {
		uint32_t current_bin = bin - 1U;

		high_count += histogram_workspace[current_bin];
		if (high_count >= high_target) {
			p99_value = (uint16_t)current_bin;
			break;
		}
	}
	current_p1 = p1_value;
	current_p99 = p99_value;

	if (memcmp(&state->previous_params, &params, sizeof(params)) != 0) {
		agc_histogram_p1_p99_state_reset(state);
		state->previous_params = params;
	}
	if (state->temporal_valid) {
		p1_value = smooth_threshold(p1_value, state->previous_p1, params.temporal_previous_percent);
		p99_value = smooth_threshold(p99_value, state->previous_p99, params.temporal_previous_percent);
	}
	state->previous_p1 = p1_value;
	state->previous_p99 = p99_value;
	state->temporal_valid = 1;

	if (p1_result != NULL) {
		*p1_result = p1_value;
	}
	if (p99_result != NULL) {
		*p99_result = p99_value;
	}

	if (p99_value <= p1_value) {
		state->brightness_valid = 0;
		for (y = 0; y < height; y++) {
			const uint16_t *input_row =
				(const uint16_t *)((const uint8_t *)input +
					(size_t)y * input_stride_bytes);
			uint16_t *output_row =
				(uint16_t *)((uint8_t *)output +
					(size_t)y * output_stride_bytes);

			for (x = 0; x < width; x++) {
				output_row[x] = agc_raw12_clamp(input_row[x]);
			}
		}
		return AGC_HISTOGRAM_P1_P99_STATUS_FLAT_RANGE;
	}

	range = (uint32_t)p99_value - p1_value;
	limit_span = range < params.minimum_span_dn;
	if (limit_span) {
		/* Use this frame's percentiles for brightness, even while the contrast endpoints lag. */
		if (current_p99 > current_p1) {
			update_brightness_reference(state, histogram_workspace, current_p1, current_p99,
				high_count, pixel_count);
		}
		/* A collapsed current range has no stretched mean. Reuse history or start at midgray. */
		build_minimum_span_lut(histogram_workspace, p1_value, p99_value,
				       params.minimum_span_dn, state->brightness_valid ? state->brightness_q8 :
				       AGC_RAW_MAX * (AGC_BRIGHTNESS_SCALE / 2U));
	} else {
		state->brightness_valid = 0;
		/* The histogram is no longer needed. Reuse its workspace for the
		 * exact integer stretch, so each RAW12 value is divided at most once. */
		for (bin = 0; bin <= p1_value; ++bin) {
			histogram_workspace[bin] = 0U;
		}
		for (; bin < p99_value; ++bin) {
			histogram_workspace[bin] = (bin - p1_value) * AGC_RAW_MAX / range;
		}
		for (; bin < AGC_HISTOGRAM_BIN_COUNT; ++bin) {
			histogram_workspace[bin] = AGC_RAW_MAX;
		}
	}
	for (y = 0; y < height; y++) {
		const uint16_t *input_row =
			(const uint16_t *)((const uint8_t *)input +
					     (size_t)y * input_stride_bytes);
		uint16_t *output_row =
			(uint16_t *)((uint8_t *)output +
				     (size_t)y * output_stride_bytes);

		for (x = 0; x < width; x++) {
			uint32_t value = agc_raw12_clamp(input_row[x]);

			output_row[x] = (uint16_t)histogram_workspace[value];
		}
	}

	return limit_span ? AGC_HISTOGRAM_P1_P99_STATUS_MIN_SPAN : AGC_HISTOGRAM_P1_P99_STATUS_OK;
}

void agc_histogram_p1_p99_set_enabled(int enable)
{
	if (enable) {
		agc_mode_set(AGC_MODE_HISTOGRAM_P1_P99_CPU);
	} else if (agc_mode_get() == AGC_MODE_HISTOGRAM_P1_P99_CPU) {
		agc_mode_set(AGC_MODE_OFF);
	}
}

int agc_histogram_p1_p99_is_enabled(void)
{
	return agc_mode_get() == AGC_MODE_HISTOGRAM_P1_P99_CPU;
}

int agc_histogram_p1_p99_menu_run(void)
{
	int option;
	int running = 1;

	while (running) {
		AGC_HISTOGRAM_P1_P99_PARAMS params;
		agc_histogram_p1_p99_get_params(&params);
		printf("----------------------------------------\n");
		printf("Histogram P1/P99 AGC (CPU) status\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("selected runtime AGC: %s\n",
		       agc_mode_name(agc_mode_get()));
		printf("mapping: P%u..P%u, RAW12 container 0..4095, %s\n",
		       params.percentile_low, params.percentile_high,
		       params.minimum_span_dn ? "minimum-span linear stretch" : "CPU Linear Stretch");
		if (params.minimum_span_dn) {
			printf("Minimum Stretch Span: %u RAW DN\n", params.minimum_span_dn);
			printf("Brightness Reference: current percentiles, %u%% previous\n",
			       AGC_BRIGHTNESS_PREVIOUS_PERCENT);
		}
		printf("pipeline: after RAW snapshot, before VideoProc\n");
		printf("Settings: CFG Setting -> AGC setting (mutually exclusive)\n");

		option = agc_histogram_p1_p99_read_option();
		switch (option) {
		case 0:
		case -1:
			running = 0;
			break;
		case MENU_OPTION_REFRESH:
			break;
		default:
			printf("Invalid option\n");
			break;
		}
	}

	return 0;
}
