/**
	@brief Thermal camera ffc sequence.

	@file ffc_sequence.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "../Buffer/raw_buffer.h"
#include "calibration_control.h"
#include "ffc_sequence.h"
#include "../Input/video_capture.h"
#include "../Export/recording.h"
#include "../../Correction/BPR/bpr_table.h"
#include "../../Correction/FFC/ffc.h"
#include "../../Correction/NUC/nuc.h"
#include "../../Correction/TDC/tdc_files.h"
#include "../../Device/Shutter/shutter.h"
#include "vendor_gfx.h"

static pthread_mutex_t g_ffc_test_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_ffc_test_cond = PTHREAD_COND_INITIALIZER;

/* Pending operation: 0 idle, 1 reference capture, 2 shading calibration. */
static int g_ffc_test_pending = 0;
static int g_ffc_test_running = 0;
static int g_ffc_test_worker_active = 0;
static int g_ffc_test_result = -1;
static LIVEVIEW_FFC_RAW_CAPTURE *g_ffc_test_capture;
static int g_ffc_enable_after_test;
int g_shutter_calibrating;

int liveview_request_ffc_operation(int kind, LIVEVIEW_FFC_RAW_CAPTURE *capture)
{
	int result;

	pthread_mutex_lock(&g_ffc_test_lock);
	if (!g_liveview.running || !g_ffc_test_worker_active) {
		printf("Run FFC test unavailable: Liveview pipeline is not running\n");
		pthread_mutex_unlock(&g_ffc_test_lock);
		return -1;
	}
	if (g_ffc_test_pending || g_ffc_test_running || g_ffc_test_capture ||
	    liveview_manual_calibration_busy()) {
		printf("Run FFC test is already pending\n");
		pthread_mutex_unlock(&g_ffc_test_lock);
		return -1;
	}

	g_ffc_test_result = -1;
	g_ffc_test_capture = capture;
	__atomic_store_n(&g_ffc_test_pending, kind, __ATOMIC_RELAXED);
	while (g_ffc_test_pending || g_ffc_test_running) {
		pthread_cond_wait(&g_ffc_test_cond, &g_ffc_test_lock);
	}
	result = g_ffc_test_result;
	if (capture) g_ffc_test_capture = NULL;
	pthread_mutex_unlock(&g_ffc_test_lock);

	return result;
}

int liveview_request_ffc_test(void)
{
	return liveview_request_ffc_operation(1, NULL);
}

int liveview_request_shading_calibration(void)
{
	return liveview_request_ffc_operation(2, NULL);
}

int liveview_take_ffc_test_request(LIVEVIEW_FFC_RAW_CAPTURE **capture)
{
	pthread_mutex_lock(&g_ffc_test_lock);
	*capture = NULL;
	int requested = g_ffc_test_pending;
	if (requested) {
		__atomic_store_n(&g_ffc_test_pending, 0, __ATOMIC_RELAXED);
		g_ffc_test_running = 1;
		*capture = g_ffc_test_capture;
	}
	pthread_mutex_unlock(&g_ffc_test_lock);

	return requested;
}

int liveview_ffc_request_pending(void)
{
	return __atomic_load_n(&g_ffc_test_pending, __ATOMIC_RELAXED);
}

void liveview_finish_ffc_test(int result)
{
	pthread_mutex_lock(&g_shutter_calibration_lock);
	pthread_mutex_lock(&g_manual_calibration_lock);
	pthread_mutex_lock(&g_ffc_test_lock);
	if (g_ffc_test_pending || g_ffc_test_running) {
		if (g_ffc_enable_after_test) {
			int ready = result == 0 && ffc_table_is_ready();
			int requested = g_ffc_enable_after_test > 0;
			if (!ready)
				ffc_init_table();
			ffc_set_enabled(ready && requested);
			g_shutter_reschedule = 1;
			if (!ready)
				printf("FFC enable calibration failed; compensation remains off\n");
			else
				printf(requested ? "FFC calibration complete; compensation applied\n" :
				       "FFC calibration complete; compensation remains off as requested\n");
		}
		g_ffc_enable_after_test = 0;
		__atomic_store_n(&g_ffc_test_pending, 0, __ATOMIC_RELAXED);
		g_ffc_test_running = 0;
		g_ffc_test_result = result;
		pthread_cond_broadcast(&g_ffc_test_cond);
	}
	pthread_mutex_unlock(&g_ffc_test_lock);
	pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);
}

void liveview_set_ffc_test_worker_active(int active)
{
	pthread_mutex_lock(&g_ffc_test_lock);
	g_ffc_test_worker_active = active ? 1 : 0;
	if (!g_ffc_test_worker_active &&
	    (g_ffc_test_pending || g_ffc_test_running)) {
		__atomic_store_n(&g_ffc_test_pending, 0, __ATOMIC_RELAXED);
		g_ffc_test_running = 0;
		g_ffc_test_result = -1;
        g_ffc_enable_after_test = 0;
		pthread_cond_broadcast(&g_ffc_test_cond);
	}
	pthread_mutex_unlock(&g_ffc_test_lock);
}

/* Only the RAW worker owns the deadline. Setters ask it to reschedule
 * under the same lock used to commit a shutter cycle. */
int liveview_prepare_shutter_interval(UINT64 *next_ms)
{
	pthread_mutex_lock(&g_shutter_calibration_lock);
	if (!*next_ms || g_shutter_reschedule) {
		UINT32 interval = ffc_is_enabled() ? ffc_get_shutter_interval_sec() : 0;
		*next_ms = interval ? liveview_get_time_ms() + (UINT64)interval * 1000U : 0;
		g_shutter_reschedule = 0;
	}
	int paused = g_manual_calibration_active || liveview_bpr_capture_active();
	pthread_mutex_unlock(&g_shutter_calibration_lock);
	return paused;
}

static int liveview_run_ffc_gfx_test(VIDEO_LIVEVIEW *p_stream,
				     UINT32 lineoffset)
{
	HD_VIDEO_FRAME average_frame = {0};
	HD_VIDEO_FRAME output_frame = {0};
	UINT32 blk_size =
		VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT);
	HD_RESULT ret;

	if (p_stream == NULL || lineoffset == 0 ||
	    p_stream->thermal_ffc_out.pa == 0 ||
	    p_stream->thermal_ffc_out.va == 0 ||
	    p_stream->thermal_ffc_b_plus_pa == 0 ||
	    p_stream->thermal_ffc_b_minus_pa == 0 ||
	    p_stream->thermal_nuc_minus_pa == 0 ||
	    p_stream->thermal_nuc_out.pa == 0 ||
	    p_stream->thermal_nuc_out.va == 0 ||
	    p_stream->thermal_nuc_out.blk == 0) {
		printf("Run FFC test buffer is invalid\n");
		return -1;
	}

	/* The averaged input is in ffc_out. The last NUC pass has finished,
	 * leaving nuc_out free for this separate diagnostic result. */
	average_frame.phy_addr[0] = p_stream->thermal_ffc_out.pa;
	average_frame.blk = p_stream->thermal_ffc_out.blk;
	average_frame.loff[0] = lineoffset;
	average_frame.dim.w = RAW_SIZE_W;
	average_frame.dim.h = RAW_SIZE_H;
	average_frame.ph[0] = RAW_SIZE_H;

	ret = ffc_apply(&average_frame,
			&output_frame,
			p_stream->thermal_ffc_b_plus_pa,
			p_stream->thermal_ffc_b_minus_pa,
			p_stream->thermal_nuc_minus_pa,
			p_stream->thermal_nuc_out.pa,
			p_stream->thermal_nuc_out.blk,
			RAW_SIZE_W,
			RAW_SIZE_H,
			NULL, 0, 0);
	if (ret != HD_OK) {
		printf("Run FFC test GFX apply fail=%d\n", ret);
		return -1;
	}

	UINTPTR output_va = p_stream->thermal_ffc_out.va;
	if (output_frame.phy_addr[0] != average_frame.phy_addr[0]) {
		/* DMA has written the entire diagnostic output. */
		output_va = p_stream->thermal_nuc_out.va;
		if (hd_common_mem_cache_sync((void *)output_va, blk_size,
				HD_COMMON_MEM_DMA_FROM_DEVICE) != HD_OK) return -1;
	}

	return ffc_compare_gfx_samples(
		p_stream->thermal_ffc_out.va,
		output_va,
		lineoffset,
		RAW_ACTIVE_X,
		RAW_ACTIVE_Y,
		RAW_ACTIVE_W,
		RAW_ACTIVE_H,
		FFC_TEST_SAMPLE_COUNT);
}

/* Caller holds g_manual_calibration_lock through TDC publication and FFC sync. */
static void liveview_update_temperature_tables_locked(
	UINT64 *tdc_next_update_ms)
{
	if (!tdc_update_needed()) return;
	UINT64 now_ms = liveview_get_time_ms();

	/*
	 * Keep active corrections fixed during manual NUC calibration.
	 * Postpone new requests until one full interval after calibration.
	 */
	if (g_manual_calibration_active || tdc_poll_update(now_ms >= *tdc_next_update_ms, now_ms)) {
		*tdc_next_update_ms =
			now_ms + (UINT64)tdc_get_interval_sec() * 1000U;
	}
}

/* Call under g_manual_calibration_lock, before consuming/publishing FFC. */
static int liveview_sync_ffc_upstream(void)
{
	/* Manual calibration replaces its tables outside this mutex while the
	 * worker bypasses corrections. Read the epoch only after it completes. */
	if (g_manual_calibration_active) return ffc_refresh_is_required();
	return ffc_set_upstream_state(nuc_is_enabled(), tdc_is_active(),
		nuc_correction_generation(), tdc_correction_generation(),
		__atomic_load_n(&g_correction_calibration_generation, __ATOMIC_RELAXED));
}

int liveview_poll_corrections(UINT64 *tdc_next_update_ms)
{
	pthread_mutex_lock(&g_manual_calibration_lock);
	liveview_update_temperature_tables_locked(tdc_next_update_ms);
	int pending = liveview_sync_ffc_upstream() && ffc_is_enabled();
	pthread_mutex_unlock(&g_manual_calibration_lock);
	return pending;
}

/* Hold the correction lock across the entire sequence. Neither the static
 * nor the previous runtime mask may modify the frames used for detection. */
static UINT32 *liveview_collect_ffc_sum(VIDEO_LIVEVIEW *stream, UINT32 frames,
    LIVEVIEW_FFC_RAW_CAPTURE *capture, const STARTUP_FFC *dark)
{
    UINT32 *sum = calloc((size_t)RAW_ACTIVE_W * RAW_ACTIVE_H, sizeof(*sum));
    UINT32 frame;
    if (!sum) return NULL;
    if (dark && (capture || frames != FFC_AVERAGE_FRAME_COUNT)) goto done;
    if (capture && (!capture->frames || capture->frame_bytes != SNAPSHOT_FRAME_BYTES ||
                    frames > LIVEVIEW_FFC_RAW_COUNT)) goto done;
    liveview_sync_ffc_upstream();
    for (frame = 0; frame < frames && !liveview_is_stopping(stream); ++frame) {
        HD_VIDEO_FRAME captured = {0}, tdc_frame = {0}, nuc_frame = {0};
        HD_VIDEO_FRAME *current = &captured;
        HD_RESULT status = HD_OK;
        if (dark) captured = dark->frames[frame];
        else status = liveview_cap_pull(stream, &captured, 1000);
        if (status != HD_OK) {
            printf("FFC calibration capture failed: frame=%u error=%d\n", frame + 1U, status);
            goto done;
        }
        if (status == HD_OK && tdc_is_active()) {
            status = tdc_apply(current, &tdc_frame, stream->thermal_tdc_out.pa,
                stream->thermal_tdc_out.blk, RAW_SIZE_W, RAW_SIZE_H);
            if (status == HD_OK && tdc_frame.phy_addr[0] != current->phy_addr[0])
                current = &tdc_frame;
        }
        if (status == HD_OK && nuc_is_enabled()) {
            status = nuc_apply(current, &nuc_frame, stream->thermal_k_frame_pa,
                stream->thermal_b_plus_pa, stream->thermal_b_minus_pa,
                stream->thermal_nuc_minus_pa, stream->thermal_nuc_plus_pa,
                stream->thermal_nuc_out.pa, stream->thermal_nuc_out.blk,
                RAW_SIZE_W, RAW_SIZE_H);
            if (status == HD_OK) current = &nuc_frame;
        }
        /* Sum the mapped rows while the frame is leased. Only the explicit
         * save request needs a packed copy of each original and FFC input. */
        RAW_CPU_READ read;
        if (status == HD_OK)
            status = raw_cpu_read_open(stream, current, &read);
        if (status == HD_OK) {
            for (UINT32 y = 0; y < RAW_ACTIVE_H; ++y) {
                const UINT16 *row = raw_active_row(&read, y);
                UINT32 *dst = sum + (size_t)y * RAW_ACTIVE_W;
                for (UINT32 x = 0; x < RAW_ACTIVE_W; ++x) dst[x] += row[x];
            }
            if (capture) {
                capture->input_q3 = current == &nuc_frame;
                size_t bytes = capture->frame_bytes;
                unsigned char *original = capture->frames + 2U * frame * bytes;
                copy_active_rows(&read, original + bytes);
                if (current == &captured) memcpy(original, original + bytes, bytes);
                capture->timestamp_us[frame] = captured.timestamp;
            }
            status = raw_cpu_read_close(stream, &read);
        }
        if (status == HD_OK && capture && current != &captured &&
            copy_active_raw_frame(stream, &captured, capture->frames + 2U * frame * capture->frame_bytes,
                                  capture->frame_bytes, 0) != 0)
            status = HD_ERR_NG;
        HD_RESULT released = dark ? HD_OK : liveview_cap_release(stream);
        if (status != HD_OK || released != HD_OK) goto done;
        if (capture) ++capture->count;
    }
    if (frame == frames && !liveview_is_stopping(stream)) return sum;
done:
    free(sum);
    return NULL;
}

/* Non-blocking queue drain only. The very next new frame is usable. */
static int liveview_drain_shutter_queue(VIDEO_LIVEVIEW *stream)
{
    HD_VIDEO_FRAME frame = {0};
    for (unsigned i = 0; i < 64U && !liveview_is_stopping(stream); ++i) {
        HD_RESULT ret = liveview_cap_pull(stream, &frame, 0);
        if (ret == HD_ERR_UNDERRUN) return 0;
        if (ret != HD_OK || liveview_cap_release(stream) != HD_OK) return -1;
    }
    return -1;
}

static int liveview_wait_shutter(VIDEO_LIVEVIEW *stream, UINT64 switched_ms, UINT32 wait_ms)
{
    UINT64 now = liveview_get_time_ms();
    UINT64 elapsed = switched_ms && now >= switched_ms ? now - switched_ms : 0;
    if (elapsed < wait_ms)
        liveview_sleep_ms(wait_ms - (UINT32)elapsed);
    return liveview_drain_shutter_queue(stream);
}

/* Only Start can use these four planes. The LUT worker has not received a
 * loan, no frame has gone to VideoProc, and the FFC loader only writes B+/-.
 * The TDC and NUC output planes must stay separate for replay. */
int liveview_capture_startup_ffc(VIDEO_LIVEVIEW *stream, STARTUP_FFC *dark, UINT32 wait_ms)
{
    const RAW_INPUT_SLOT *slots[] = {
        &stream->raw_input_slots[0], &stream->raw_input_slots[1],
        &stream->thermal_ffc_out, &stream->thermal_lut_source
    };
    _Static_assert(RAW_INPUT_SLOT_COUNT >= 2U &&
                   sizeof(slots) / sizeof(slots[0]) == FFC_AVERAGE_FRAME_COUNT,
                   "Each startup exposure needs its own RAW plane");
    int result = -1;
    if (gpio_shutter_close() != 0) goto reopen;
    if (liveview_wait_shutter(stream, liveview_get_time_ms(), wait_ms) != 0) goto reopen;
    for (unsigned i = 0; i < FFC_AVERAGE_FRAME_COUNT; ++i) {
        HD_VIDEO_FRAME frame = {0};
        const RAW_INPUT_SLOT *slot = slots[i];
        if (liveview_is_stopping(stream) || liveview_cap_pull(stream, &frame, 1000) != HD_OK)
            goto reopen;
        int copied = copy_active_raw_frame(stream, &frame, (unsigned char *)slot->va,
                                           SNAPSHOT_FRAME_BYTES, 0);
        if (liveview_cap_release(stream) != HD_OK || copied != 0) goto reopen;
        if (hd_common_mem_cache_sync((void *)slot->va, SNAPSHOT_FRAME_BYTES,
                                     HD_COMMON_MEM_DMA_TO_DEVICE) != HD_OK) goto reopen;
        raw_cpu_output_frame(&dark->frames[i], &frame, slot->blk, slot->pa);
    }
    if (!liveview_is_stopping(stream)) result = 0;
reopen:
    if (gpio_shutter_open() != 0) {
        liveview_set_shutter_fault(1);
        return -1;
    }
    dark->opened_ms = liveview_get_time_ms();
    return result;
}

static UINT16 *liveview_ffc_average(const UINT32 *sum, unsigned frames)
{
    UINT16 *average = malloc(SNAPSHOT_FRAME_BYTES);
    if (!average) return NULL;
    const UINT32 rounding = frames == 32U ? frames / 2U : 0;
    for (size_t i = 0; i < (size_t)RAW_ACTIVE_W * RAW_ACTIVE_H; ++i)
        average[i] = (UINT16)((sum[i] + rounding) / frames);
    return average;
}

/* Called only after reopening. Keep the diagnostic and table calculations
 * inside the shutter settling window without changing the RAW lease lifetime. */
static int liveview_update_ffc(VIDEO_LIVEVIEW *stream, int test_mode,
    const UINT16 *average, const UINT16 *open_raw, const unsigned char *exclude)
{
    const UINT32 stride = RAW_ACTIVE_W * sizeof(*average);
    if (open_raw && ffc_shading_calibrate(open_raw, average, tdc_is_active(), exclude) != 0)
        return -1;
    ffc_set_shading_input_mode(nuc_is_enabled(), tdc_is_active());
    if (ffc_update_table_from_raw((UINTPTR)average, stride, 0, 0, RAW_ACTIVE_W, RAW_ACTIVE_H, exclude) != 0)
        return -1;
    if (!test_mode) return 0;
    void *diagnostic_input = (void *)stream->thermal_ffc_out.va;
    if (!diagnostic_input) return -1;
    memcpy(diagnostic_input, average, SNAPSHOT_FRAME_BYTES);
    if (hd_common_mem_flush_cache(diagnostic_input, (UINT32)SNAPSHOT_FRAME_BYTES) != HD_OK) {
        liveview_request_fault_stop(stream, 0);
        return -1;
    }
    return liveview_run_ffc_gfx_test(stream, stride);
}

static int liveview_finish_shutter(VIDEO_LIVEVIEW *stream, const UINT32 *sum,
    const UINT16 *open_raw, int test_mode, UINT64 opened_ms)
{
    const UINT64 compute_start_ms = liveview_get_time_ms();
    const unsigned frames = open_raw ? 32U : FFC_AVERAGE_FRAME_COUNT;
    BPR_PLAN *pending = NULL;
    int result = -1;
    if (sum && !liveview_is_stopping(stream)) {
        UINT16 *average = liveview_ffc_average(sum, frames);
        if (average) {
            pending = bpr_prepare_runtime(sum, frames);
            if (!pending) printf("Runtime BPR unavailable, keeping previous repair list\n");
            const unsigned char *exclude = bpr_plan_mask(pending);
            if (!liveview_is_stopping(stream))
                result = liveview_update_ffc(stream, test_mode, average, open_raw, exclude);
            free(average);
        }
    }
    UINT64 computed_ms = liveview_get_time_ms();
    if (liveview_wait_shutter(stream, opened_ms, g_shutter_close_wait_ms) != 0) result = -1;
    if (result == 0) bpr_publish_runtime(pending);
    else bpr_discard_table(pending);
    if (compute_start_ms && computed_ms >= compute_start_ms)
        printf("FFC after reopen: processing=%llu ms, settle=%u ms, result=%d\n",
               (unsigned long long)(computed_ms - compute_start_ms), g_shutter_close_wait_ms, result);
    return result;
}

/* Apply the final upstream tables to each uncorrected exposure before
 * averaging so GFX rounding, saturation and BPR stay intact. */
int liveview_finish_startup_ffc(VIDEO_LIVEVIEW *stream, const STARTUP_FFC *dark)
{
    int result = -1;
    pthread_mutex_lock(&g_shutter_calibration_lock);
    pthread_mutex_lock(&g_manual_calibration_lock);
    if (!liveview_is_stopping(stream) && !g_manual_calibration_active && !liveview_bpr_capture_active()) {
        if (tdc_update_correction_table() == HD_OK)
            stream->startup_tdc_next_ms = liveview_get_time_ms() + (UINT64)tdc_get_interval_sec() * 1000U;
        liveview_update_temperature_tables_locked(&stream->startup_tdc_next_ms);
        UINT32 *sum = liveview_collect_ffc_sum(stream, FFC_AVERAGE_FRAME_COUNT, NULL, dark);
        result = liveview_finish_shutter(stream, sum, NULL, 0, dark->opened_ms);
        free(sum);
        if (result == 0) {
            stream->startup_ffc_done = 1;
            __atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
        }
    }
    pthread_mutex_unlock(&g_manual_calibration_lock);
    pthread_mutex_unlock(&g_shutter_calibration_lock);
    return result;
}

int liveview_run_shading_calibration(VIDEO_LIVEVIEW *stream,
	UINT64 *tdc_next)
{
	UINT16 *open_raw = NULL;
	UINT32 *sum = NULL;
	int result = -1;
	int shutter_touched = 0;

	pthread_mutex_lock(&g_shutter_calibration_lock);
	pthread_mutex_lock(&g_manual_calibration_lock);
	liveview_update_temperature_tables_locked(tdc_next);
	if (g_manual_calibration_active || liveview_bpr_capture_active()) {
		goto done;
	}
	if (!nuc_is_enabled()) {
		printf("Shading calibration requires NUC on\n");
		goto done;
	}
	if (RAW_ACTIVE_W != FFC_SHADING_WIDTH || RAW_ACTIVE_H != FFC_SHADING_HEIGHT) {
		printf("Shading calibration geometry does not match sensor profile\n");
		goto done;
	}
	shutter_touched = 1;
	if (gpio_shutter_open() != 0 ||
	    liveview_wait_shutter(stream, liveview_get_time_ms(), g_shutter_close_wait_ms) != 0)
		goto done;
	printf("Shading: capture uniform blackbody, 32 frames (NUC on, FFC bypassed)\n");
	sum = liveview_collect_ffc_sum(stream, 32U, NULL, NULL);
	if (!sum) goto done;
	open_raw = liveview_ffc_average(sum, 32U);
	free(sum);
	sum = NULL;
	if (!open_raw || gpio_shutter_close() != 0 ||
	    liveview_wait_shutter(stream, liveview_get_time_ms(), g_shutter_close_wait_ms) != 0) goto done;
	printf("Shading: capture closed shutter, 32 frames (same NUC/TDC)\n");
	sum = liveview_collect_ffc_sum(stream, 32U, NULL, NULL);
	if (gpio_shutter_open() != 0) goto done;
	shutter_touched = 0;
	if (liveview_finish_shutter(stream, sum, open_raw, 0, liveview_get_time_ms()) != 0) goto done;
	printf("Shading calibration complete. Enable ffc_shading_enable in Shutter / FFC setting.\n");
	result = 0;
done:
    /* Includes parameter changes after a failed acquisition. */
    __atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
	if (shutter_touched) {
		if (gpio_shutter_open() != 0) result = -1;
		else if (liveview_wait_shutter(stream, liveview_get_time_ms(), g_shutter_close_wait_ms) != 0) result = -1;
	}
	free(open_raw);
	free(sum);
	pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);
	return result;
}

int liveview_run_shutter_calibration_cycle(
	VIDEO_LIVEVIEW *p_stream0,
	UINT64 *tdc_next_update_ms,
	int test_mode, int force_ffc, LIVEVIEW_FFC_RAW_CAPTURE *capture)
{
	int shutter_result = -1;
	UINT32 *sum = NULL;

	pthread_mutex_lock(&g_shutter_calibration_lock);
	/* The interval may have changed while waiting for RAW/USB completion.
	 * Startup, upstream refresh and explicit requests are independent. */
	if (!test_mode && !force_ffc && (g_shutter_reschedule ||
	    !ffc_is_enabled() || !ffc_get_shutter_interval_sec())) {
		pthread_mutex_unlock(&g_shutter_calibration_lock);
		return SHUTTER_CALIBRATION_PAUSED;
	}
	pthread_mutex_lock(&g_manual_calibration_lock);
	liveview_update_temperature_tables_locked(tdc_next_update_ms);
	if (g_manual_calibration_active || liveview_bpr_capture_active()) {
		pthread_mutex_unlock(&g_manual_calibration_lock);
		pthread_mutex_unlock(&g_shutter_calibration_lock);
		return SHUTTER_CALIBRATION_PAUSED;
	}

	if (gpio_shutter_close() != 0) {
		printf("Shutter calibration close shutter fail\n");
        pthread_mutex_unlock(&g_manual_calibration_lock);
		pthread_mutex_unlock(&g_shutter_calibration_lock);
		return -1;
	}

	if (liveview_wait_shutter(p_stream0, liveview_get_time_ms(), g_shutter_close_wait_ms) == 0)
		sum = liveview_collect_ffc_sum(p_stream0, FFC_AVERAGE_FRAME_COUNT, capture, NULL);

	/* Always try to reopen, even if the queue drain or capture failed. */
	if (gpio_shutter_open() != 0) {
		printf("Shutter calibration open shutter fail\n");
	} else {
		if (capture) capture->shutter_reopened = 1;
		shutter_result = liveview_finish_shutter(p_stream0, sum, NULL, test_mode, liveview_get_time_ms());
	}
	free(sum);
	pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);
	if (shutter_result != 0) {
		printf("Shutter calibration failed\n");
		return -1;
	}
	__atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
	return shutter_result;
}

int liveview_set_ffc_enabled(int enabled)
{
	int ret = 1;
	liveview_control_lock();
	if (g_liveview.running) {
		pthread_mutex_lock(&g_shutter_calibration_lock);
		pthread_mutex_lock(&g_manual_calibration_lock);
		pthread_mutex_lock(&g_ffc_test_lock);
		if (!enabled) {
			if (g_ffc_enable_after_test)
				g_ffc_enable_after_test = -1; /* Keep ownership, cancel auto-apply. */
			ffc_set_enabled(0);
			g_shutter_reschedule = 1;
			ret = 0;
		} else if (g_ffc_enable_after_test) {
			g_ffc_enable_after_test = 1;
			ret = 2;
		} else if (ffc_table_is_ready()) {
			ffc_set_enabled(enabled);
			g_shutter_reschedule = 1;
			ret = 0;
		} else if (g_ffc_test_worker_active && !g_ffc_test_capture) {
			ffc_set_enabled(0);
			g_ffc_enable_after_test = 1;
			if (!g_ffc_test_pending && !g_ffc_test_running) {
				g_ffc_test_result = -1;
				__atomic_store_n(&g_ffc_test_pending, 1, __ATOMIC_RELAXED);
			}
			printf("FFC enable requested; calibrating before applying compensation\n");
			ret = 2;
		} else {
			printf("FFC enable unavailable: calibration worker is not active\n");
			ret = -1;
		}
		pthread_mutex_unlock(&g_ffc_test_lock);
		pthread_mutex_unlock(&g_manual_calibration_lock);
		pthread_mutex_unlock(&g_shutter_calibration_lock);
	}
	liveview_control_unlock();
	return ret;
}
