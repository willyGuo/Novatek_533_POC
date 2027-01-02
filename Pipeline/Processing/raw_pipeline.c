/**
	@brief Thermal camera raw pipeline.

	@file raw_pipeline.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "../Buffer/frame_sync.h"
#include "../Buffer/raw_buffer.h"
#include "../Calibration/calibration_control.h"
#include "../Calibration/ffc_sequence.h"
#include "../Diagnostics/pipeline_profile.h"
#include "../Export/raw_points.h"
#include "../Export/recording.h"
#include "../Export/snapshot.h"
#include "../Input/video_capture.h"
#include "../Output/DSI/mipi_raw.h"
#include "../Output/output_route.h"
#include "raw_pipeline.h"
#include "tone_control.h"
#include "vendor_videocapture.h"
#include "vendor_videoprocess.h"
#include "../../Config/app_config.h"
#include "../../Enhancement/Noise/Spatial_NR/spatial_nr.h"
#include "../../Correction/BPR/bpr_table.h"
#include "../../Correction/FFC/ffc.h"
#include "../../Correction/NUC/nuc.h"
#include "../../Correction/TDC/tdc_files.h"
#include "vendor_gfx.h"

/* The RAW worker owns the selected plane until it is handed to AGC or GFX.
 * Reuse the cached mapping for a DMA output, never create a noncached alias. */
static HD_RESULT liveview_apply_bpr(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame)
{
	_Static_assert(RAW_SIZE_W == BPR_RAW_WIDTH && RAW_SIZE_H == BPR_RAW_HEIGHT,
		"CPU BPR coordinates must match VCAP");
	RAW_CPU_READ map;
	if (raw_cpu_open(stream, frame, &map, RAW_CPU_PATCH) != HD_OK)
		return HD_ERR_NG;
	BPR_DIRTY_ROWS dirty = bpr_apply((volatile uint16_t *)map.data, map.stride / sizeof(uint16_t));
	if (map.correction) {
		/* Fixed planes have cache-line-aligned 1280-byte rows. All edited
		 * ranges must be clean before GFX or the LUT worker can use the slot. */
		for (unsigned i = 0; i < dirty.count; ++i) {
			const BPR_ROW_SPAN *span = &dirty.spans[i];
			UINTPTR start = map.correction->va + (size_t)span->first * map.stride;
			HD_RESULT ret = hd_common_mem_cache_sync((void *)start, span->count * map.stride,
				HD_COMMON_MEM_DMA_TO_DEVICE);
			if (ret != HD_OK) return ret;
		}
		return HD_OK;
	}
	__sync_synchronize();
	return raw_cpu_read_close(stream, &map);
}

typedef struct {
	UINT64 next_us;
	UINT64 previous_us;
	UINT32 period_us;
	int capture_clock;
	int idle;
} VCAP_RATE_LIMIT;

static VCAP_RATE_LIMIT liveview_vcap_rate_init(unsigned fps)
{
	VCAP_RATE_LIMIT rate = {0};
	if (fps < LIVEVIEW_CAPTURE_FPS)
		rate.period_us = 1000000U / fps;
	return rate;
}

static int liveview_vcap_rate_skip(VCAP_RATE_LIMIT *limit,
	const HD_VIDEO_FRAME *frame, int bypass_skip)
{
	if (!limit->period_us) return 0;
	if (bypass_skip) {
		limit->next_us = 0;
		return 0;
	}

	int capture_clock = frame->timestamp != 0;
	UINT64 now_us = capture_clock ? frame->timestamp : liveview_get_time_ms() * 1000U;
	if (capture_clock != limit->capture_clock || now_us < limit->previous_us)
		limit->next_us = 0;
	limit->capture_clock = capture_clock;
	limit->previous_us = now_us;
	if (!now_us) {
		limit->next_us = 0;
		return 0;
	}

	/* Allow capture timestamp jitter without letting it shift future deadlines. */
	if (limit->next_us > now_us && limit->next_us - now_us > 1000U)
		return 1;
	if (!limit->next_us || (now_us >= limit->next_us &&
	    now_us - limit->next_us >= limit->period_us))
		limit->next_us = now_us + limit->period_us;
	else
		limit->next_us += limit->period_us;
	return 0;
}

/* Check USB and export state before taking the calibration lock. A request
 * racing this snapshot stays pending for the next VCAP frame. */
static int liveview_output_idle(VIDEO_LIVEVIEW *stream, unsigned raw_ticket)
{
	const int route = liveview_get_output_route();
	if (route != LIVEVIEW_OUTPUT_UVC && !raw_ticket) return 0;
	if (route != LIVEVIEW_OUTPUT_DSI && !uvc_output_is_idle(&stream->uvc_output)) return 0;
	return !__atomic_load_n(&stream->cap_snap, __ATOMIC_ACQUIRE) && !raw_recording_is_busy();
}

/* Drain the last RAWALL input before dropping preview history. Both USB idle
 * and a stand-alone RAW tap stop feeding the ISP until a consumer returns. */
static int liveview_idle_preview(VIDEO_LIVEVIEW *stream, VCAP_RATE_LIMIT *rate)
{
	if (rate->idle) return 1;
	if (raw_input_drain(stream) != HD_OK) return 0;
	rate->idle = 1;
	agc_lut_worker_clear(stream->agc_weighted_worker);
	temporal_nr_reset(stream->temporal_nr);
	return 1;
}

/* Snapshot at the stage boundary. Later CPU BPR can modify this very
 * plane, and VCAP or GFX may reuse its storage on the next frame. */
static void mipi_copy_stage(VIDEO_LIVEVIEW *stream, unsigned ticket,
	const HD_VIDEO_FRAME *capture, const HD_VIDEO_FRAME *frame)
{
	_Static_assert(SNAPSHOT_FRAME_BYTES == MIPI_Y_BYTES, "MIPI RAW geometry");
	uint8_t *dst = mipi_raw_reserve(ticket, capture);
	if (dst)
		mipi_raw_finish(copy_active_raw_frame(stream, frame, dst, MIPI_Y_BYTES, 0));
}

/* A submitted frame or an intentional skip succeeds. Only failures need backoff. */
static int liveview_process_live_frame(VIDEO_LIVEVIEW *p_stream0, VCAP_RATE_LIMIT *rate,
	int record_frame)
{
	HD_VIDEO_FRAME vcap_video_frame = {0};
	HD_VIDEO_FRAME tdc_video_frame;
	HD_VIDEO_FRAME nuc_video_frame;
	HD_VIDEO_FRAME ffc_video_frame;
	HD_VIDEO_FRAME agc_histogram_p1_p99_video_frame;
	HD_VIDEO_FRAME mul16_video_frame;
	HD_VIDEO_FRAME *current_frame = &vcap_video_frame;
	HD_VIDEO_FRAME *snapshot_final_frame = NULL;
	HD_VIDEO_FRAME *snapshot_agc_output_frame = NULL;
	int correction_lock_held = 0;
	unsigned record_stages = 0;
	int agc_status;
	HD_RESULT ret;
	HD_RESULT push_ret;
	RAW_INPUT_SLOT *raw_slot;
	unsigned correction_epoch;

	static unsigned attempt; /* sole RAW producer */
	/* A request arriving during processing waits for the next capture. */
	const unsigned points_ticket = raw_points_ticket();
	const int sample = attempt++ % 7U == 0;
	UINT64 times[RAW_PROFILE_STAGES+1];
	if (sample) times[0] = raw_profile_us();
	ret = liveview_cap_pull(p_stream0, &vcap_video_frame, 100);
	if (sample) times[1] = raw_profile_us();
	if (ret != HD_OK) {
		if (ret != HD_ERR_UNDERRUN) {
			printf("cap_pull error=%d !!\r\n\r\n", ret);
		}
		return 0;
	}
	if (liveview_is_stopping(p_stream0) || liveview_apply_agc_request(p_stream0) != HD_OK)
		goto release_vcap_frame;
	/* Only RAW advances the index, and it does so when arming an idle ISP.
	 * The selected slot therefore can't belong to the preceding submission. */
	raw_slot = &p_stream0->raw_input_slots[p_stream0->raw_input_next_slot];
	const unsigned mipi_ticket = output_mipi_ticket();
	const unsigned raw_ticket = (mipi_ticket & MIPI_SOURCE_MASK) ? mipi_ticket : 0;
	const int output_idle = liveview_output_idle(p_stream0, raw_ticket);

	/*
	 * A calibration callback first waits for any in-flight correction here,
	 * then marks manual calibration active. While active, keep pulling VCAP
	 * frames for calibration RAW requests but bypass TDC/NUC/FFC so none of
	 * them reads a table buffer that calibration may be replacing.
	 */
	pthread_mutex_lock(&g_manual_calibration_lock);
	correction_lock_held = 1;
	correction_epoch = __atomic_load_n(&g_correction_calibration_generation, __ATOMIC_RELAXED);

	const int bpr_bypassed = liveview_bpr_capture_active();
	const int manual_calibration = g_manual_calibration_active;
	/* Calibration and requested RAW copies need the next capture. Drop early
	 * preview frames before correction, recording reservations or ISP submission. */
	const int calibration = bpr_bypassed || manual_calibration || liveview_raw_copy_pending();
	const int skip_preview = output_idle && !calibration;
	const int idle = skip_preview && !raw_ticket && !points_ticket;
	/* An earlier MIPI tap still gets its frame, but a points query needs BPR. */
	const int raw_only = skip_preview && !points_ticket;
	if (idle || liveview_vcap_rate_skip(rate, &vcap_video_frame, calibration)) {
		pthread_mutex_unlock(&g_manual_calibration_lock);
		if (liveview_cap_release(p_stream0) != HD_OK) return 0;
		if (!idle) return 1;
		rate->next_us = 0;
		return liveview_idle_preview(p_stream0, rate);
	}
	if (!skip_preview) rate->idle = 0;

	/* RAW and preview use the same Liveview capture cadence. */
	const unsigned ticket = (manual_calibration || bpr_bypassed) ? 0 : raw_ticket;
	const int bpr_active = !bpr_bypassed && bpr_cpu_active();
	const unsigned source = ticket & MIPI_SOURCE_MASK;
	if (source == LIVEVIEW_MIPI_SENSOR) {
		mipi_copy_stage(p_stream0, ticket, &vcap_video_frame, current_frame);
		if (raw_only) goto raw_delivered;
	}
	/* NUC and TDC calibration use a private copy of the capture. */
	liveview_service_raw_copy(p_stream0, &vcap_video_frame, bpr_active);
	const int tdc_active = tdc_is_active();
	const int nuc_enabled = nuc_is_enabled();
	const int ffc_enabled = ffc_is_enabled();
	/* Live path: VCAP -> TDC -> NUC -> FFC (including shading) -> CPU BPR. */
	if (!manual_calibration && tdc_active) {
		ret = tdc_apply(current_frame,
				&tdc_video_frame,
				p_stream0->thermal_tdc_out.pa,
				p_stream0->thermal_tdc_out.blk,
				RAW_SIZE_W,
				RAW_SIZE_H);
		if (ret != HD_OK) {
			printf("TDC correction error=%d !!\r\n\r\n", ret);
			goto release_vcap_frame;
		}

		/* A zero TDC table forwards the VCAP buffer itself. */
		if (tdc_video_frame.phy_addr[0] != current_frame->phy_addr[0])
			current_frame = &tdc_video_frame;
	}
	if (source == LIVEVIEW_MIPI_TDC) {
		mipi_copy_stage(p_stream0, ticket, &vcap_video_frame, current_frame);
		if (raw_only) goto raw_delivered;
	}

	const unsigned nuc_generation = nuc_correction_generation();
	const unsigned tdc_generation = tdc_correction_generation();
	/* Manual calibration can replace upstream tables outside this lock.
	 * Keep the last published generations until calibration completes. */
	FFC_FRAME_STATE ffc_state = manual_calibration ?
		ffc_set_shading_input_mode(nuc_enabled, tdc_active) :
		ffc_prepare_live_frame(nuc_enabled, tdc_active,
			nuc_generation, tdc_generation, correction_epoch);
	const int apply_ffc = !manual_calibration && ffc_enabled && ffc_state.table_ready;
	UINTPTR deferred_minus_pa = 0;
	if (!manual_calibration && nuc_enabled) {
		/* A NUC tap needs both offset planes before FFC. */
		if (source != LIVEVIEW_MIPI_NUC && apply_ffc && ffc_state.has_b_plus && nuc_has_negative_offset())
			deferred_minus_pa = p_stream0->thermal_b_minus_pa;
		ret = nuc_apply(current_frame,
				&nuc_video_frame,
				p_stream0->thermal_k_frame_pa,
				p_stream0->thermal_b_plus_pa,
				deferred_minus_pa ? 0 : p_stream0->thermal_b_minus_pa,
				p_stream0->thermal_nuc_minus_pa,
				p_stream0->thermal_nuc_plus_pa,
				p_stream0->thermal_nuc_out.pa,
				p_stream0->thermal_nuc_out.blk,
				RAW_SIZE_W,
				RAW_SIZE_H);
		if (ret != HD_OK) {
			printf("nuc correction error=%d !!\r\n\r\n", ret);
			goto release_vcap_frame;
		}

		current_frame = &nuc_video_frame;
	}
	if (source == LIVEVIEW_MIPI_NUC) {
		mipi_copy_stage(p_stream0, ticket, &vcap_video_frame, current_frame);
		if (raw_only) goto raw_delivered;
	}

	if (apply_ffc) {
		/* NUC is finished. Reuse its gain scratch for the FFC intermediate. */
		ret = ffc_apply(current_frame,
				&ffc_video_frame,
				p_stream0->thermal_ffc_b_plus_pa,
				p_stream0->thermal_ffc_b_minus_pa,
				p_stream0->thermal_nuc_minus_pa,
				p_stream0->thermal_ffc_out.pa,
				p_stream0->thermal_ffc_out.blk,
				RAW_SIZE_W,
				RAW_SIZE_H,
				&ffc_state,
				deferred_minus_pa,
				p_stream0->thermal_nuc_ffc_minus_pa);
		if (ret != HD_OK) {
			printf("ffc correction error=%d !!\r\n\r\n", ret);
			goto release_vcap_frame;
		}

		/* A forwarded capture frame still owns the VCAP lease. */
		if (ffc_video_frame.phy_addr[0] != current_frame->phy_addr[0])
			current_frame = &ffc_video_frame;
	}
	if (source == LIVEVIEW_MIPI_FFC) {
		mipi_copy_stage(p_stream0, ticket, &vcap_video_frame, current_frame);
		if (raw_only) goto raw_delivered;
	}

	/* A disabled or pass-through stage leaves current_frame at the last
	 * available plane. Repair there, including Q3, before any AGC read. */
	if (bpr_active && liveview_apply_bpr(p_stream0, current_frame) != HD_OK) {
		printf("CPU BPR could not access or synchronize the live frame\n");
		liveview_request_fault_stop(p_stream0, 0);
		goto release_vcap_frame;
	}
	if (source == LIVEVIEW_MIPI_BPR) {
		mipi_copy_stage(p_stream0, ticket, &vcap_video_frame, current_frame);
		if (raw_only) goto raw_delivered;
	}
	/* When every correction passed through, VCAP itself is already repaired. */
	const int repair_original = bpr_active && current_frame != &vcap_video_frame;

    /* Corrected RAW is also the input to AGC or the display scale pass. */
    p_stream0->corrected_q3 = !manual_calibration && nuc_enabled;
    snapshot_final_frame = current_frame;
    if (points_ticket && !calibration)
        raw_points_service(points_ticket, p_stream0, current_frame, bpr_active);
    if (skip_preview) goto raw_delivered;
    AGC_MODE agc_mode = agc_mode_get();
    const int agc_enabled = agc_mode != AGC_MODE_OFF;
    /* Latch display settings once. Calibration and BPR bypass use neither
     * filter and must not seed the next live frame's temporal history. */
    _Static_assert(RAW_SIZE_W <= SPATIAL_NR_MAX_WIDTH, "Spatial NR rows must cover active pixels");
    const int bypass_nr = manual_calibration || bpr_bypassed;
    const unsigned nr = bypass_nr ? TEMPORAL_NR_OFF : app_config_temporal_nr_strength();
    p_stream0->spatial_nr_strength = bypass_nr ? SPATIAL_NR_OFF : app_config_spatial_nr_strength();
    temporal_nr_set_level(p_stream0->temporal_nr, nr);
    const int pack_preview = agc_enabled || nr || p_stream0->spatial_nr_strength;
    if (pack_preview) {
        unsigned generation = __atomic_load_n(&g_weighted_history_generation, __ATOMIC_RELAXED);
        unsigned tag = (unsigned)tdc_active |
            ((unsigned)nuc_enabled << 1) |
            ((unsigned)(ffc_enabled && ffc_state.table_ready) << 2) |
            ((unsigned)bpr_active << 3) |
            ((unsigned)manual_calibration << 4);
        if (generation != p_stream0->raw_history_generation ||
            tag != p_stream0->raw_correction_tag ||
            ffc_state.table_generation != p_stream0->raw_ffc_generation ||
            nuc_generation != p_stream0->raw_nuc_generation ||
            tdc_generation != p_stream0->raw_tdc_generation) {
            /* A new FFC table changes the RAW domain. Skip preview until
             * the first matching curve arrives, just as at startup. */
            if (ffc_state.table_generation != p_stream0->raw_ffc_generation ||
                ((tag ^ p_stream0->raw_correction_tag) & (2U | 4U | 16U)))
                agc_lut_worker_clear(p_stream0->agc_weighted_worker);
            else
                agc_weighted_worker_reset(p_stream0->agc_weighted_worker);
            temporal_nr_reset(p_stream0->temporal_nr);
            p_stream0->raw_history_generation = generation;
            p_stream0->raw_correction_tag = tag;
            p_stream0->raw_ffc_generation = ffc_state.table_generation;
            p_stream0->raw_nuc_generation = nuc_generation;
            p_stream0->raw_tdc_generation = tdc_generation;
        }
    }
    pthread_mutex_unlock(&g_manual_calibration_lock);
    correction_lock_held = 0;

	const int weighted_enabled = agc_mode == AGC_MODE_WEIGHTED;
	AGC_WEIGHTED_PARAMS weighted_params;
	AGC_HISTOGRAM_P1_P99_PARAMS histogram_params;
	const AGC_WEIGHTED_LUT *agc_lut = NULL;
	/* A separate correction buffer can outlive the VCAP lease. Keep the
	 * original only for pending RAW snapshots or recordings. */
	if (record_frame) record_stages = raw_recording_reserve(bpr_bypassed);
	const unsigned capture_stages = record_stages |
		__atomic_load_n(&p_stream0->cap_snap, __ATOMIC_ACQUIRE);
	if (!capture_stages && current_frame != &vcap_video_frame) {
		ret = liveview_cap_release(p_stream0);
		if (ret != HD_OK) return 0;
	}

	if (sample) times[2] = raw_profile_us();
	if (pack_preview) {
		if (weighted_enabled) {
			agc_weighted_get_params(&weighted_params);
		} else if (agc_enabled) {
			agc_histogram_p1_p99_get_params(&histogram_params);
		}
		const int capture_agc = agc_enabled && (capture_stages & 4U) != 0;

		agc_status = liveview_prepare_agc_lut(p_stream0, current_frame, bpr_active,
			&agc_histogram_p1_p99_video_frame, raw_slot, &mul16_video_frame,
			capture_agc, weighted_enabled ? &weighted_params : NULL,
			agc_mode == AGC_MODE_HISTOGRAM_P1_P99 ? &histogram_params : NULL, &agc_lut);
		if (agc_status > 0) {
			goto release_vcap_frame;
		}
		if (agc_status < 0) {
			if (agc_enabled) liveview_recover_agc_failure(p_stream0);
			else liveview_request_fault_stop(p_stream0, 0);
			goto release_vcap_frame;
		}
		if (capture_agc)
			snapshot_agc_output_frame = &agc_histogram_p1_p99_video_frame;
	} else {
		VENDOR_GFX_GRPH_TRIGGER_PARAM param_mul = {0};
		param_mul.command = VENDOR_GFX_GRPH_CMD_MULTIPLY_DIV;
		param_mul.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
		param_mul.property[0].en = 1;
		param_mul.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
		/* RAWALL is Q4. With AGC off scale Q3 by 2, or native RAW by 16. */
		param_mul.property[0].data.property = VENDOR_GFX_GRPH_MULT_PROPTY(FALSE, 0, 0,
			p_stream0->corrected_q3 ? NUC_OUTPUT_FRAC_BITS : 0);

		param_mul.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
		param_mul.images[0].dram_addr = current_frame->phy_addr[0];
		param_mul.images[0].lineoffset = current_frame->loff[0];
		if (param_mul.images[0].lineoffset < RAW_SIZE_W * 2) {
			param_mul.images[0].lineoffset *= sizeof(UINT16);
		}
		param_mul.images[0].width = RAW_SIZE_W * 2;
		param_mul.images[0].height = RAW_SIZE_H;

		param_mul.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
		param_mul.images[1].dram_addr = p_stream0->thermal_raw_scale_pa;
		param_mul.images[1].lineoffset = RAW_SIZE_W;

		param_mul.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
		param_mul.images[2].dram_addr = raw_slot->pa;
		param_mul.images[2].lineoffset = RAW_SIZE_W * 2;

		/* The 16-bit command reuses the last shift. Program it explicitly,
		 * including when NUC was just disabled. Overwrite the setup row. */
		param_mul.format = VENDOR_GFX_GRPH_FORMAT_8BITS;
		param_mul.images[0].width = RAW_SIZE_W;
		param_mul.images[0].height = 1;
		ret = vendor_gfx_grph_trigger(0, &param_mul);
		if (ret != HD_OK) goto release_vcap_frame;
		param_mul.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
		param_mul.images[0].width = RAW_SIZE_W * 2;
		param_mul.images[0].height = RAW_SIZE_H;
		ret = vendor_gfx_grph_trigger(0, &param_mul);
		if (ret != HD_OK) {
			printf("AGC display scale failed=%d\n", ret);
			goto release_vcap_frame;
		}
		raw_cpu_output_frame(&mul16_video_frame, current_frame, raw_slot->blk, raw_slot->pa);
	}
	current_frame = &mul16_video_frame;
	if (sample) times[3] = raw_profile_us();

	/* A request arriving after the source return or before AGC output is
	 * available waits for the next eligible frame. Never snapshot a BPR bypass frame. */
	const int raw_capture_ready = p_stream0->cap_lease.held;
	const unsigned snapshot_stages = raw_capture_ready && !bpr_bypassed ?
		__atomic_load_n(&p_stream0->cap_snap, __ATOMIC_ACQUIRE) : 0;
	if (snapshot_stages && (!(snapshot_stages & 4U) || !agc_enabled || snapshot_agc_output_frame) &&
	    __atomic_exchange_n(&p_stream0->cap_snap, 0U, __ATOMIC_ACQ_REL) &&
	    queue_pipeline_snapshot(p_stream0, &vcap_video_frame, snapshot_final_frame,
				    snapshot_agc_output_frame, repair_original) != 0) {
		printf("Snapshot frame queue failed\n");
	}

	if (record_stages)
		raw_recording_queue(p_stream0, &vcap_video_frame, snapshot_final_frame,
				snapshot_agc_output_frame, repair_original);

	/* A processed frame no longer depends on the held VCAP buffer. */
	if (raw_capture_ready && liveview_cap_release(p_stream0) != HD_OK)
		return 0;

	if (sample) times[4] = raw_profile_us();
	/* N+1 is fully prepared in the other slot while N was in RAWALL. */
	pthread_mutex_lock(&g_manual_calibration_lock);
	if (correction_epoch != __atomic_load_n(&g_correction_calibration_generation, __ATOMIC_RELAXED) ||
	    raw_input_drain(p_stream0) != HD_OK || liveview_is_stopping(p_stream0)) {
		pthread_mutex_unlock(&g_manual_calibration_lock);
		return 0;
	}
	if (sample) times[5] = raw_profile_us();
	if (agc_enabled) {
		ret = liveview_program_weighted_tone(p_stream0, agc_lut);
		if (ret != HD_OK) {
			pthread_mutex_unlock(&g_manual_calibration_lock);
			printf("AGC ISP tone update failed=%d; dropping frame\n", ret);
			liveview_recover_agc_failure(p_stream0);
			return 0;
		}
	}
	if (raw_input_begin(p_stream0, current_frame) != HD_OK) {
		printf("RAWALL input cannot be tracked; dropping frame\n");
		pthread_mutex_unlock(&g_manual_calibration_lock);
		return 0;
	}
	push_ret = hd_videoproc_push_in_buf(
		p_stream0->proc_path, current_frame, NULL, 0);
	pthread_mutex_unlock(&g_manual_calibration_lock);

	if (push_ret != HD_OK) {
        raw_input_cancel(p_stream0);
		printf("proc_push error=%d !!\r\n\r\n", push_ret);

		return 0;
	}

	if (sample) {
		times[6] = raw_profile_us();
		raw_profile_record(times);
	}
	return 1;

raw_delivered:
	/* The RAW tap and/or point measurement are done. Do not start the ISP. */
	pthread_mutex_unlock(&g_manual_calibration_lock);
	if (liveview_cap_release(p_stream0) != HD_OK) return 0;
	return liveview_idle_preview(p_stream0, rate);

release_vcap_frame:
	if (record_stages) raw_recording_cancel_reservation();
	if (correction_lock_held) {
		pthread_mutex_unlock(&g_manual_calibration_lock);
	}
	if (p_stream0->cap_lease.held) liveview_cap_release(p_stream0);
	return 0;
}

void *raw_pipeline_thread(void *arg)
{
	VIDEO_LIVEVIEW* p_stream0 = (VIDEO_LIVEVIEW *)arg;
	const UINT64 startup_ms = liveview_get_time_ms();
	UINT64 tdc_next_update_ms = p_stream0->startup_tdc_next_ms;
	UINT64 next_shutter_ms = 0;
	VCAP_RATE_LIMIT rate = liveview_vcap_rate_init(g_fps);
	int startup_ffc_pending;
	int waiting_for_outputs = 1;

	/* Early FFC already warmed up VCAP and latched the upstream TDC bank.
	 * Rebuilding that bank here could invalidate the new reference. */
	if (!p_stream0->startup_ffc_done) {
		printf("startup skip %u frame ++\r\n", g_startup_skip_frames);
		skip_vcap_frame(p_stream0, g_startup_skip_frames);
		printf("startup skip %u frame --\r\n", g_startup_skip_frames);
		pthread_mutex_lock(&g_manual_calibration_lock);
		if (!liveview_is_stopping(p_stream0) && !g_manual_calibration_active &&
		    tdc_update_correction_table() == HD_OK) {
			tdc_next_update_ms = liveview_get_time_ms() + (UINT64)tdc_get_interval_sec() * 1000U;
		}
		pthread_mutex_unlock(&g_manual_calibration_lock);
	}

	startup_ffc_pending = !p_stream0->startup_ffc_done && ffc_is_startup_enabled();
	while (!liveview_is_stopping(p_stream0)) {
		const int paused = liveview_prepare_shutter_interval(&next_shutter_ms);
		const int requested = !paused && liveview_ffc_request_pending();
		int force_ffc = 0;
		int due = 0;
		int operation = 0;
		LIVEVIEW_FFC_RAW_CAPTURE *capture = NULL;
		int result;

		/* Explicit requests take priority. Otherwise publish TDC before
		 * deciding whether the shutter must refresh its reference. */
		if (!requested) {
			int refresh = liveview_poll_corrections(&tdc_next_update_ms);
			force_ffc = startup_ffc_pending || refresh;
			due = !paused && (force_ffc ||
				(next_shutter_ms && liveview_get_time_ms() >= next_shutter_ms));
		}

		/* Only the automatic startup calibration can run before the selected
		 * outputs exist. Do not publish even a transfer-draining frame early. */
		const int draining = (requested || due) && raw_recording_transfer_pending();
		if (waiting_for_outputs && (!startup_ffc_pending || !due || draining)) {
			liveview_wait_for_outputs(p_stream0);
			if (liveview_is_stopping(p_stream0)) break;
			waiting_for_outputs = 0;
			printf("RAW warm-up and output wait complete, elapsed=%llu ms\n",
			       (unsigned long long)(liveview_get_time_ms() - startup_ms));
		}
		if (!requested && !due) {
			/* VCAP paces successful frames. Back off only on failure. */
			if (!liveview_process_live_frame(p_stream0, &rate, 1))
				usleep(100);
			continue;
		}

		/* Finish the current PC file without starting another transfer.
		 * Leave explicit requests queued until we can service them. */
		if (draining) {
			liveview_process_live_frame(p_stream0, &rate, 0);
			continue;
		}
		if (requested) {
			operation = liveview_take_ffc_test_request(&capture);
			if (!operation) continue;
		}
		if (raw_input_drain(p_stream0) != HD_OK || liveview_is_stopping(p_stream0))
			break;

		__atomic_store_n(&g_shutter_calibrating, 1, __ATOMIC_RELEASE);
		raw_points_cancel("CALIBRATION_BUSY");
		if (!requested) printf("Automatic shutter calibration started\n");
		result = operation == 2 ?
			liveview_run_shading_calibration(p_stream0, &tdc_next_update_ms) :
			liveview_run_shutter_calibration_cycle(p_stream0, &tdc_next_update_ms,
				requested, force_ffc, capture);
		__atomic_store_n(&g_shutter_calibrating, 0, __ATOMIC_RELEASE);
		rate.next_us = 0;

		if (requested) {
			liveview_finish_ffc_test(result);
		} else {
			printf("Automatic shutter calibration result=%d\n", result);
			if (result < 0) {
				/* Stop may have cancelled the shutter wait during startup. */
				if (liveview_is_stopping(p_stream0)) break;
				raw_recording_stop("shutter calibration failed");
				liveview_request_fault_stop(p_stream0, 0);
				break;
			}
		}
		if (result == 0) startup_ffc_pending = 0;
		if (requested || result == 0) next_shutter_ms = 0;
		usleep(100);
	}

	raw_points_cancel("LIVEVIEW_REQUIRED");
	raw_recording_stop("RAW pipeline stopped");
	liveview_set_ffc_test_worker_active(0);
	return 0;
}
