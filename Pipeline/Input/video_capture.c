/**
	@brief Thermal camera video capture.

	@file video_capture.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "video_capture.h"
#include "vendor_videocapture.h"

HD_RESULT set_cap_cfg(HD_PATH_ID *p_video_cap_ctrl)
{
	HD_RESULT ret = HD_OK;
	HD_VIDEOCAP_DRV_CONFIG cap_cfg = {0};
	HD_PATH_ID video_cap_ctrl = 0;
	HD_VIDEOCAP_CTRL iq_ctl = {0};

	snprintf(cap_cfg.sen_cfg.sen_dev.driver_name, HD_VIDEOCAP_SEN_NAME_LEN-1, "nvt_sen_atto640");
	printf("Using nvt_sen_atto640\n");

	cap_cfg.sen_cfg.sen_dev.if_type = HD_COMMON_VIDEO_IN_P_RAW;
    cap_cfg.sen_cfg.sen_dev.pin_cfg.pinmux.sensor_pinmux =  0;  //use @0 in peri-dev.dtsi

	ret = hd_videocap_open(0, HD_VIDEOCAP_CTRL(g_thermal_pipeline_id), &video_cap_ctrl); //open this for device control

	if (ret != HD_OK) {
		return ret;
	}
	/* Publish the opened handle before any setting can fail, for cleanup. */
	*p_video_cap_ctrl = video_cap_ctrl;
	ret = hd_videocap_set(video_cap_ctrl, HD_VIDEOCAP_PARAM_DRV_CONFIG, &cap_cfg);
	if (ret != HD_OK) return ret;
	iq_ctl.func = VIDEOCAP_ALG_FUNC;

	ret = hd_videocap_set(video_cap_ctrl, HD_VIDEOCAP_PARAM_CTRL, &iq_ctl);

	return ret;
}

HD_RESULT set_cap_param(HD_PATH_ID video_cap_path)
{
	HD_RESULT ret = HD_OK;
	{
		HD_VIDEOCAP_IN video_in_param = {0};

		video_in_param.sen_mode = ATTO640_MODE_60_FPS;
		video_in_param.frc = HD_VIDEO_FRC_RATIO(LIVEVIEW_CAPTURE_FPS, 1);
		video_in_param.out_frame_num = HD_VIDEOCAP_SEN_FRAME_NUM_1;
		ret = hd_videocap_set(video_cap_path, HD_VIDEOCAP_PARAM_IN, &video_in_param);
		if (ret != HD_OK) {
			return ret;
		}
	}
	{
		HD_VIDEOCAP_CROP video_crop_param = {0};

		video_crop_param.mode = HD_CROP_OFF;
		ret = hd_videocap_set(video_cap_path, HD_VIDEOCAP_PARAM_IN_CROP, &video_crop_param);
		if (ret != HD_OK) return ret;
	}
	{
		HD_VIDEOCAP_OUT video_out_param = {0};

		//without setting dim for no scaling, using original sensor out size
		video_out_param.pxlfmt = CAP_OUT_FMT;
		video_out_param.dir = HD_VIDEO_DIR_NONE;
		video_out_param.depth = VCAP_OUTPUT_DEPTH;
		ret = hd_videocap_set(video_cap_path, HD_VIDEOCAP_PARAM_OUT, &video_out_param);
		if (ret != HD_OK) return ret;
	}
	{
		HD_VIDEOCAP_FUNC_CONFIG video_path_param = {0};

		video_path_param.out_func = 0;
		video_path_param.ddr_id = DDR_ID0;
		ret = hd_videocap_set(video_cap_path, HD_VIDEOCAP_PARAM_FUNC_CONFIG, &video_path_param);
	}
	return ret;
}

HD_RESULT liveview_cap_pull(VIDEO_LIVEVIEW *stream,
	HD_VIDEO_FRAME *frame, INT32 wait_ms)
{
	HD_RESULT ret = frame_lease_pull(&stream->cap_lease, hd_videocap_pull_out_buf,
		stream->cap_path, frame, wait_ms);
	if (ret != HD_OK) return ret;
	/* Sample before preview rate limiting, calibration or early VCAP release. */
	if (atto640_input_frame(frame, VCAP_BLOCK_BYTES) != HD_OK) {
		printf("Invalid VCAP frame %ux%u, line offset %u\n",
		       (unsigned)frame->dim.w, (unsigned)frame->dim.h, (unsigned)frame->loff[0]);
		(void)liveview_cap_release(stream);
		liveview_request_fault_stop(stream, 0);
		return HD_ERR_NG;
	}
	return HD_OK;
}

HD_RESULT liveview_cap_release(VIDEO_LIVEVIEW *stream)
{
	HD_RESULT ret = frame_lease_release(&stream->cap_lease,
		hd_videocap_release_out_buf, stream->cap_path);
	if (ret != HD_OK) {
		liveview_request_fault_stop(stream, 0);
		printf("VCAP release failed=%d; retaining frame\n", ret);
	}
	return ret;
}

void skip_vcap_frame(VIDEO_LIVEVIEW *stream, UINT32 skip_cnt)
{
	HD_VIDEO_FRAME frame = {0};
	UINT64 first_failure_ms = 0;

	while (skip_cnt && !liveview_is_stopping(stream)) {
		HD_RESULT ret = liveview_cap_pull(stream, &frame, 100);
		if (ret == HD_OK) {
			if (liveview_cap_release(stream) != HD_OK) return;
			--skip_cnt;
			first_failure_ms = 0;
			continue;
		}
		if (liveview_is_stopping(stream)) return;

		/* Bound a continuous outage, not the configured number of warm-up frames. */
		UINT64 now = liveview_get_time_ms();
		if (!first_failure_ms) first_failure_ms = now;
		if (!now || now - first_failure_ms >= STARTUP_VCAP_STALL_MS) {
			printf("Startup VCAP stalled, pull failed=%d\n", ret);
			liveview_request_fault_stop(stream, 0);
			return;
		}
		usleep(10000); /* HDAL may return immediately on a device error. */
	}
}
