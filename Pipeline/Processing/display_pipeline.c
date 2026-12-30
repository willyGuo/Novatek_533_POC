/**
	@brief Thermal camera display pipeline.

	@file display_pipeline.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "../Buffer/frame_sync.h"
#include "display_pipeline.h"
#include "test_pattern.h"
#include "../../ISP/Pseudo/pseudo.h"
#include "../../ISP/VPE/vpe_mirror.h"
#include "vendor_videoprocess.h"
#include "../Output/output_route.h"

HD_RESULT set_proc_cfg(HD_PATH_ID *p_video_proc_ctrl, HD_DIM* p_max_dim, HD_OUT_ID _out_id)
{
	HD_RESULT ret = HD_OK;
	HD_VIDEOPROC_DEV_CONFIG video_cfg_param = {0};
	HD_VIDEOPROC_CTRL video_ctrl_param = {0};
	HD_VIDEOPROC_LL_CONFIG video_ll_param = {0};
	HD_PATH_ID video_proc_ctrl = 0;
	const UINT32 alg_func = HD_VIDEOPROC_FUNC_3DNR;

	ret = hd_videoproc_open(0, _out_id, &video_proc_ctrl); //open this for device control
	if (ret != HD_OK)
		return ret;
	*p_video_proc_ctrl = video_proc_ctrl;

	if (p_max_dim != NULL ) {
		/* RAWALL queues IQ after CFGEND. RAWCAP executes IQ synchronously at
		 * CFGSTART_IMM, before reading the frame. Dynamic RAW normalization
		 * must use the tone nodes published with that frame's offset/gain. */
		video_cfg_param.pipe = HD_VIDEOPROC_PIPE_RAWCAP;
		video_cfg_param.isp_id = g_thermal_pipeline_id;
		video_cfg_param.ctrl_max.func = alg_func;
		video_cfg_param.in_max.func = 0;
		video_cfg_param.in_max.dim.w = p_max_dim->w;
		video_cfg_param.in_max.dim.h = p_max_dim->h;
		video_cfg_param.in_max.pxlfmt = CAP_OUT_FMT;
		video_cfg_param.in_max.frc = HD_VIDEO_FRC_RATIO(1,1);
		ret = hd_videoproc_set(video_proc_ctrl, HD_VIDEOPROC_PARAM_DEV_CONFIG, &video_cfg_param);
		if (ret != HD_OK) {
			printf("VideoProc RAWCAP configuration failed=%d\n", ret);
			return ret;
		}
		printf("VideoProc pipe: RAWCAP (per-frame synchronous IQ)\n");
	}
	{
		HD_VIDEOPROC_FUNC_CONFIG video_path_param = {0};

		video_path_param.in_func = 0;
		ret = hd_videoproc_set(video_proc_ctrl, HD_VIDEOPROC_PARAM_FUNC_CONFIG, &video_path_param);
		if (ret != HD_OK) return ret;
	}
	{
		VENDOR_VIDEOPROC_THERMAL_INFO thermal_info = {0};

		thermal_info.enable = TRUE;
		ret = vendor_videoproc_set(video_proc_ctrl, VENDOR_VIDEOPROC_PARAM_THERMAL_INFO, (VOID *)&thermal_info);
		if (ret != HD_OK) {
			printf("enable VideoProc thermal mode failed=%d\n", ret);
			return ret;
		} else {
			printf("VideoProc thermal mode enabled\n");
		}
	}

	video_ctrl_param.func = alg_func;
	video_ctrl_param.ref_path_3dnr = HD_VIDEOPROC_0_OUT_0;

	ret = hd_videoproc_set(video_proc_ctrl, HD_VIDEOPROC_PARAM_CTRL, &video_ctrl_param);
	if (ret != HD_OK) return ret;

	video_ll_param.delay_trig_lowlatency = 0;
	ret = hd_videoproc_set(video_proc_ctrl, HD_VIDEOPROC_PARAM_LL_CONFIG, &video_ll_param);
	printf("VideoProc application function flags: 0x%x\n", alg_func);

	return ret;
}

HD_RESULT set_proc_param(HD_PATH_ID video_proc_path, HD_DIM* p_dim,
	HD_VIDEO_PXLFMT pxlfmt, UINT32 depth)
{
	HD_RESULT ret = HD_OK;

	if (p_dim != NULL) {
		HD_VIDEOPROC_OUT video_out_param = {0};
		video_out_param.func = 0;
		video_out_param.dim.w = p_dim->w;
		video_out_param.dim.h = p_dim->h;
		video_out_param.pxlfmt = pxlfmt;
		video_out_param.dir = HD_VIDEO_DIR_NONE;
		video_out_param.frc = HD_VIDEO_FRC_RATIO(1,1);
		video_out_param.depth = depth;
		ret = hd_videoproc_set(video_proc_path, HD_VIDEOPROC_PARAM_OUT, &video_out_param);
		if (ret != HD_OK) {
			return ret;
		}
	}

	{
		HD_VIDEOPROC_CROP  video_in_param = {0};

		/* VCAP already provides the 640x480 active image to VideoProc. */
		video_in_param.mode = HD_CROP_OFF;
		ret = hd_videoproc_set(video_proc_path, HD_VIDEOPROC_PARAM_IN_CROP, &video_in_param);
		if (ret != HD_OK) return ret;
	}

	{
		HD_VIDEOPROC_FUNC_CONFIG video_path_param = {0};

		video_path_param.out_func = 0;
		ret = hd_videoproc_set(video_proc_path, HD_VIDEOPROC_PARAM_FUNC_CONFIG, &video_path_param);
	}
	return ret;
}

/* Shared VideoProc input: applies to all outputs, after RAW capture/correction. */
HD_RESULT liveview_set_proc_input_direction(HD_PATH_ID path)
{
	HD_VIDEOPROC_IN input = {0};
	HD_RESULT ret;

	/* Preserve the configured/automatic input format, dimensions and frame rate. */
	ret = hd_videoproc_get(path, HD_VIDEOPROC_PARAM_IN, &input);
	if (ret != HD_OK) {
		printf("VideoProc input direction get failed: path=0x%x, error=%d\n",
		       (unsigned int)path, ret);
		return ret;
	}
	input.dir = HD_VIDEO_DIR_NONE; /* Mirror is applied by the separate YUV VPE. */
	ret = hd_videoproc_set(path, HD_VIDEOPROC_PARAM_IN, &input);
	if (ret != HD_OK) {
		printf("VideoProc input direction set failed: path=0x%x, dir=0x%x, error=%d\n",
		       (unsigned int)path, (unsigned int)input.dir, ret);
		return ret;
	}
	printf("RAWALL input direction=0x%x; display VPE mirror=%s\n",
	       (unsigned int)input.dir, g_liveview_mirror ? "on" : "off");
	return HD_OK;
}

static HD_RESULT liveview_proc_release(VIDEO_LIVEVIEW *stream)
{
	HD_RESULT ret = frame_lease_release(&stream->proc_lease,
		hd_videoproc_release_out_buf, stream->proc_path);
	if (ret != HD_OK) {
		liveview_request_fault_stop(stream, 0);
		printf("VideoProc release failed=%d; retaining frame\n", ret);
	}
	return ret;
}

static void liveview_jpeg_failure(VIDEO_LIVEVIEW *stream, HD_RESULT ret)
{
	if (!liveview_is_stopping(stream)) {
		printf("videoenc push/completion error=%d; retaining YUV until encoder stop\n", ret);
		liveview_request_fault_stop(stream, 0);
	}
}

static HD_RESULT liveview_release_mirrored_frame(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *frame)
{
	HD_RESULT ret = vpe_mirror_release(frame);
	if (ret != HD_OK) {
		printf("VPE output release failed=%d\n", ret);
		liveview_request_fault_stop(stream, 0);
	}
	return ret;
}

static HD_RESULT liveview_retire_mirrored_jpeg(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME **pending)
{
	if (!*pending) return HD_OK;
	HD_RESULT ret = uvc_output_wait_frame(&stream->uvc_output);
	if (ret != HD_OK) {
		liveview_jpeg_failure(stream, ret);
		return ret;
	}
	ret = liveview_release_mirrored_frame(stream, *pending);
	if (ret == HD_OK) *pending = NULL;
	return ret;
}

void *display_pipeline_thread(void *arg)
{
	VIDEO_LIVEVIEW *stream = (VIDEO_LIVEVIEW *)arg;
	HD_VIDEO_FRAME proc_frame = {0};
	HD_VIDEO_FRAME *pending = NULL;
	const int mirror_enabled = g_liveview_mirror;

	while (!liveview_is_stopping(stream)) {
		HD_RESULT ret = frame_lease_pull(&stream->proc_lease, hd_videoproc_pull_out_buf,
			stream->proc_path, &proc_frame, 100);
		if (ret != HD_OK) {
			if (ret != HD_ERR_UNDERRUN && ret != HD_ERR_TIMEDOUT)
				printf("proc_pull error=%d !!\r\n\r\n", ret);
			/* During a capture pause, retire JPEG without waiting for another frame. */
			if (liveview_retire_mirrored_jpeg(stream, &pending) != HD_OK) break;
			continue;
		}
		raw_input_complete(stream, &proc_frame);
		if (liveview_is_stopping(stream)) break;

		UINT32 host_session;
		ret = uvc_output_host_session(&stream->uvc_output, &host_session);
		if (ret != HD_OK) {
			liveview_jpeg_failure(stream, ret);
			break;
		}
		OUTPUT_TARGETS targets = output_route_targets(output_route_get(), host_session != 0);
		const unsigned mipi_ticket = output_mipi_ticket();
		/* Resolve both destinations before starting any work on the image. */
		HD_VIDEO_FRAME pattern;
		int pattern_id = 0;
		if (mipi_ticket & MIPI_SOURCE_MASK) {
			targets.dsi = 0; /* RAW worker owns LCD0, UVC keeps the preview. */
		} else if (targets.uvc || targets.dsi) {
			pattern_id = display_test_pattern_acquire(&pattern);
			if (pattern_id == DISPLAY_PATTERN_PENDING) {
				targets.dsi = 0;
				pattern_id = 0;
			}
		}
		if (!targets.uvc && !targets.dsi) {
			/* Drain the previous JPEG even if the host stopped or USB is full. */
			if (liveview_proc_release(stream) != HD_OK) break;
			if (liveview_retire_mirrored_jpeg(stream, &pending) != HD_OK) break;
			continue;
		}

		/* Camera timing also paces the test pattern and JPEG submissions. */
		HD_VIDEO_FRAME *mirrored = NULL;
		HD_VIDEO_FRAME *display = &proc_frame;
		int separate_output = 0;
		int color_result = 0;
		if (pattern_id) {
			pattern.timestamp = proc_frame.timestamp;
			pattern.count = proc_frame.count;
			display = &pattern;
			if (liveview_proc_release(stream) != HD_OK) break;
		} else {
			if (mirror_enabled) {
				ret = vpe_mirror_process(&proc_frame, &mirrored, &separate_output);
				if (ret != HD_OK) {
					printf("VPE mirror process failed=%d; stopping display worker\n", ret);
					liveview_request_fault_stop(stream, 0);
					break;
				}
				display = mirrored;
				if (separate_output && liveview_proc_release(stream) != HD_OK) break;
			}
			/* Prepare this frame while JPEG reads the previous mirror slot. */
			color_result = PseudoColor_YUV420(display);
		}
		if (liveview_retire_mirrored_jpeg(stream, &pending) != HD_OK) break;
		if (color_result != 0) {
			printf("PseudoColor YUV processing failed; frame dropped\n");
		} else if (targets.dsi) {
			/* LCD0 reads its own expanded block. JPEG retains the 640x480 source. */
			(void)output_route_push_dsi(display, mipi_ticket, pattern_id);
		}
		if (!color_result && targets.uvc) {
			ret = separate_output ? uvc_output_submit_frame(&stream->uvc_output, display, host_session)
				: uvc_output_push_frame(&stream->uvc_output, display, host_session);
			if (ret != HD_OK) {
				liveview_jpeg_failure(stream, ret);
				break;
			}
			if (separate_output) {
				pending = mirrored;
				continue;
			}
		}
		if (pattern_id) display_test_pattern_complete();
		if (mirrored && liveview_release_mirrored_frame(stream, mirrored) != HD_OK) break;
		if (liveview_proc_release(stream) != HD_OK) break;
	}

	/* Stop stops JPEG and VPE before returning any still-reserved buffers. */
	return NULL;
}
