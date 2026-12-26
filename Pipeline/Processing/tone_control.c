/**
	@brief Thermal camera tone control.

	@file tone_control.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "../Buffer/frame_sync.h"
#include "../Buffer/raw_buffer.h"
#include "../Calibration/calibration_control.h"
#include "tone_control.h"
#include "vendor_gfx.h"

static IQT_TONE_PARAM g_agc_baseline_tone;
static int g_agc_baseline_valid;

HD_RESULT liveview_bypass_initial_isp_tone(void)
{
	IQT_TONE_PARAM verify = {0};
	HD_RESULT ret;
	UINT32 previous_enable;

	if (!agc_histogram_p1_p99_is_enabled() && !agc_weighted_is_enabled()) {
		return HD_OK;
	}

	if (!g_agc_baseline_valid) {
		printf("%s: baseline ISP Tone Curve unavailable\n", agc_mode_name(agc_mode_get()));
		return HD_ERR_NG;
	}

	IQT_TONE_PARAM tone = g_agc_baseline_tone;
	previous_enable = tone.tone.enable;
	if (previous_enable) {
		tone.tone.enable = 0;
		ret = vendor_isp_set_iq(IQT_ITEM_TONE_PARAM, &tone);
		if (ret != HD_OK) {
			printf("%s: disable ISP Tone Curve failed=%d\n",
			       agc_mode_name(agc_mode_get()), ret);
			return ret;
		}

		verify.id = g_thermal_pipeline_id;
		ret = vendor_isp_get_iq(IQT_ITEM_TONE_PARAM, &verify);
		if (ret != HD_OK || verify.tone.enable) {
			printf("%s: verify ISP Tone Curve bypass "
			       "failed, get=%d, enable=%u\n",
			       agc_mode_name(agc_mode_get()),
			       ret,
			       ret == HD_OK ?
				(unsigned int)verify.tone.enable : 1U);
			return ret == HD_OK ? HD_ERR_NG : ret;
		}
	}

	printf("%s: ISP Tone Curve bypassed "
	       "(previous enable=%u, mode=%u, auto_sel=%u)\n",
	       agc_mode_name(agc_mode_get()),
	       previous_enable,
	       (unsigned int)tone.tone.mode,
	       (unsigned int)tone.tone.auto_sel);
	return HD_OK;
}

int liveview_prepare_agc_lut(
	VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *input, int input_patched, HD_VIDEO_FRAME *output,
	const RAW_INPUT_SLOT *slot, HD_VIDEO_FRAME *scaled_input, int capture_raw,
	const AGC_WEIGHTED_PARAMS *params, const AGC_HISTOGRAM_P1_P99_PARAMS *histogram_params,
	const AGC_WEIGHTED_LUT **lut)
{
	const UINT32 output_stride = RAW_SIZE_W * sizeof(uint16_t);
	RAW_CPU_READ read;

	const int use_lut = params || histogram_params;
	if ((use_lut && !stream->agc_weighted_worker) || (!use_lut && capture_raw) ||
	    !slot->va || !slot->pa || !slot->blk ||
	    raw_cpu_open(stream, input, &read, input_patched ? RAW_CPU_AFTER_BPR : RAW_CPU_READ_DMA) != HD_OK)
		return AGC_HISTOGRAM_P1_P99_STATUS_INVALID_ARGUMENT;

	/* A pending export still needs the original correction descriptor.
	 * Temporary VCAP mappings must never escape raw_cpu_read_close(). */
	AGC_ISP_PREVIEW preview = {
		.pixels = (uint16_t *)slot->va,
		.input_q3 = stream->corrected_q3,
		.nr = stream->temporal_nr,
		.nr_worker = stream->nr_worker,
		.spatial_nr_strength = stream->spatial_nr_strength,
		.lend_input = !capture_raw && read.correction && !stream->cap_lease.held
	};
	int status = 0;
	if (use_lut) {
		status = agc_lut_worker_update_frame(stream->agc_weighted_worker, read.data, read.stride,
			params, histogram_params, lut, &preview);
	}
	if (preview.borrowed) {
		/* A new job can start only after the previous worker read ended.
		 * Rotate immediately, even if no LUT is ready or packing fails. */
		RAW_INPUT_SLOT previous = stream->thermal_lut_source;
		stream->thermal_lut_source = *read.correction;
		*read.correction = previous;
	}
	if (status == 0 && use_lut && !*lut)
		status = 1; /* The initial LUT is still being built. */
	if (status == 0 && capture_raw) {
		uint16_t *capture = (uint16_t *)stream->thermal_agc_histogram_p1_p99_out_va;
		if (!capture || !stream->thermal_agc_histogram_p1_p99_out_pa ||
		    !stream->thermal_agc_histogram_p1_p99_out_blk) {
			status = AGC_HISTOGRAM_P1_P99_STATUS_INVALID_ARGUMENT;
		} else {
			status = (stream->corrected_q3 ? agc_weighted_apply_lut_q3 : agc_weighted_apply_lut_u12)(
				read.data, read.stride, capture, output_stride,
				RAW_SIZE_W, RAW_SIZE_H, (*lut)->points);
		}
	}
	if (status == 0) {
		uint16_t *pixels = preview.pixels;
		if (!preview.ready)
			status = agc_pack_preview(read.data, read.stride, RAW_SIZE_W, RAW_SIZE_H,
				use_lut ? &(*lut)->tone : NULL, &preview);
		if (status == 0) {
			status = hd_common_mem_cache_sync(pixels, output_stride * RAW_SIZE_H,
				HD_COMMON_MEM_DMA_TO_DEVICE);
			if (status != HD_OK) {
				printf("AGC RAWALL input cache clean failed=%d\n", status);
				/* A later frame may ask GFX to write this slot. Stop before reuse. */
				liveview_request_fault_stop(stream, 0);
			}
		}
	}
	if (raw_cpu_read_close(stream, &read) != HD_OK)
		return AGC_HISTOGRAM_P1_P99_STATUS_INVALID_ARGUMENT;
	if (status == 0) {
		if (capture_raw)
			raw_cpu_output_frame(output, input, stream->thermal_agc_histogram_p1_p99_out_blk,
				stream->thermal_agc_histogram_p1_p99_out_pa);
		raw_cpu_output_frame(scaled_input, input, slot->blk, slot->pa);
	}
	return status;
}

/* The RAW worker holds g_manual_calibration_lock through programming and submission. */
HD_RESULT liveview_program_weighted_tone(VIDEO_LIVEVIEW *stream, const AGC_WEIGHTED_LUT *lut)
{
    if (!lut || !lut->revision)
        return HD_ERR_NG;
    if (stream->weighted_tone_revision == lut->revision)
        return HD_OK;
    if (stream->weighted_tone_revision &&
        memcmp(stream->weighted_tone.nodes, lut->tone.nodes, sizeof(stream->weighted_tone.nodes)) == 0) {
        stream->weighted_tone = lut->tone;
        stream->weighted_tone_revision = lut->revision;
        return HD_OK;
    }
    if (!g_agc_baseline_valid)
        return HD_ERR_NG;

    _Static_assert(IQ_TONE_LEFT_NUM == AGC_WEIGHTED_TONE_LEFT_NUM &&
        IQ_TONE_RIGHT_NUM == AGC_WEIGHTED_TONE_RIGHT_NUM, "Unsupported ISP tone grid");
    IQT_TONE_PARAM target = g_agc_baseline_tone;
    target.tone.enable = 1;
    target.tone.mode = IQ_OP_TYPE_MANUAL;
    memcpy(target.tone.manual_lut_left, lut->tone.nodes, sizeof(target.tone.manual_lut_left));
    memcpy(target.tone.manual_lut_right, lut->tone.nodes + IQ_TONE_LEFT_NUM - 1U,
        sizeof(target.tone.manual_lut_right));
    HD_RESULT ret = vendor_isp_set_iq(IQT_ITEM_TONE_PARAM, &target);
    stream->weighted_tone_revision = ret == HD_OK ? lut->revision : 0;
    if (stream->weighted_tone_revision)
        stream->weighted_tone = lut->tone;
    return ret;
}

/* RAWALL has drained. Publish the ISP setting, revision and mode together
 * with respect to liveview_read_tone_curve(), including failed switches. */
static HD_RESULT liveview_commit_agc_mode(VIDEO_LIVEVIEW *stream, AGC_MODE mode)
{
    pthread_mutex_lock(&g_manual_calibration_lock);
    IQT_TONE_PARAM target = g_agc_baseline_tone;
    if (mode != AGC_MODE_OFF) target.tone.enable = 0;
    HD_RESULT ret = g_agc_baseline_valid ?
        vendor_isp_set_iq(IQT_ITEM_TONE_PARAM, &target) : HD_ERR_NG;
    stream->weighted_tone_revision = 0;
    if (ret == HD_OK) {
        agc_lut_worker_clear(stream->agc_weighted_worker);
        temporal_nr_reset(stream->temporal_nr);
        agc_mode_set(mode);
    }
    pthread_mutex_unlock(&g_manual_calibration_lock);
    return ret;
}

HD_RESULT liveview_apply_agc_request(VIDEO_LIVEVIEW *stream)
{
    int requested = agc_mode_take_request();
    if (requested < 0) return HD_OK;
    AGC_MODE old_mode = agc_mode_get();
    if (requested == (int)old_mode) return HD_OK;
    if (requested != AGC_MODE_OFF && !stream->agc_weighted_worker) {
        printf("AGC switch unavailable: LUT worker missing\n");
        return HD_OK;
    }
    if (!g_agc_baseline_valid) {
        printf("AGC switch unavailable: baseline ISP tone was not captured\n");
        return HD_OK;
    }
    if (raw_input_drain(stream) != HD_OK || liveview_is_stopping(stream)) return HD_ERR_NG;
    if (liveview_commit_agc_mode(stream, (AGC_MODE)requested) != HD_OK) {
        printf("AGC switch failed: ISP tone update failed; runtime unchanged\n");
        return HD_OK;
    }
    printf("AGC applied: %s\n", agc_mode_name((AGC_MODE)requested));
    return HD_OK;
}

/* Drop the failed frame. Restore tone before publishing runtime AGC Off;
 * if restore fails, retain the current mode and retry on the next frame. */
void liveview_recover_agc_failure(VIDEO_LIVEVIEW *stream)
{
    agc_weighted_worker_reset(stream->agc_weighted_worker);
    temporal_nr_reset(stream->temporal_nr);
    if (raw_input_drain(stream) != HD_OK || liveview_is_stopping(stream)) return;
    if (liveview_commit_agc_mode(stream, AGC_MODE_OFF) != HD_OK) {
        printf("AGC recovery: tone restore failed; drop frame and retry AGC\n");
        return;
    }
    printf("AGC recovery: restored ISP tone, runtime AGC off; failed frame dropped (CFG unchanged)\n");
}

const char *liveview_read_tone_curve(LIVEVIEW_TONE_CURVE *out)
{
    const char *error = "TONE_CURVE_LIVEVIEW_REQUIRED";
    IQT_TONE_PARAM current;
    _Static_assert(IQ_TONE_LEFT_NUM == 65 && IQ_TONE_RIGHT_NUM == 17 &&
        IQ_TONE_INPUT_YV_BLD_NUM == 9, "Unsupported ISP tone readback grid");
    memset(out, 0, sizeof(*out));
    liveview_control_lock();
    if (g_liveview.running && !liveview_is_stopping(&g_liveview.stream[0])) {
        pthread_mutex_lock(&g_manual_calibration_lock);
        memset(&current, 0, sizeof(current));
        current.id = g_thermal_pipeline_id;
        if (vendor_isp_get_iq(IQT_ITEM_TONE_PARAM, &current) == HD_OK) {
            AGC_MODE mode = agc_mode_get();
            out->pipeline_id = current.id;
            out->revision = g_liveview.stream[0].weighted_tone_revision;
            out->normalization_offset_dn = out->revision ?
                g_liveview.stream[0].weighted_tone.input_offset_dn : 0U;
            out->normalization_gain = out->revision ?
                1U << g_liveview.stream[0].weighted_tone.input_gain_shift : 1U;
            out->agc = mode == AGC_MODE_WEIGHTED ? "weighted_mapping" :
                mode == AGC_MODE_HISTOGRAM_P1_P99 ? "percentile_linear" : "off";
            out->enabled = !!current.tone.enable;
            out->mode = current.tone.mode;
            out->manual = current.tone.mode == IQ_OP_TYPE_MANUAL;
            out->auto_select = current.tone.auto_sel;
            memcpy(out->left, current.tone.manual_lut_left, sizeof(out->left));
            memcpy(out->right, current.tone.manual_lut_right, sizeof(out->right));
            memcpy(out->input_yv_blend, current.tone.tone_in_yv_blend_lut,
                sizeof(out->input_yv_blend));
            error = NULL;
        } else {
            error = "TONE_CURVE_READ_FAILED";
        }
        pthread_mutex_unlock(&g_manual_calibration_lock);
    }
    liveview_control_unlock();
    return error;
}

void liveview_capture_baseline_tone(void)
{
	memset(&g_agc_baseline_tone, 0, sizeof(g_agc_baseline_tone));
	g_agc_baseline_tone.id = g_thermal_pipeline_id;
	g_agc_baseline_valid = vendor_isp_get_iq(
		IQT_ITEM_TONE_PARAM, &g_agc_baseline_tone) == HD_OK;
}
