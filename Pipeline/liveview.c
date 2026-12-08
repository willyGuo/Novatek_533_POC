/**
	@brief Sample code of video liveview with thermal sensor.\n

	@file liveview.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/

#include "liveview.h"
#include "frame_lease.h"
#include "command/virtual_com.h"
#include "../ISP/Pseudo/pseudo.h"
#include "../ISP/VPE/vpe_mirror.h"

#include <stdio.h>
#include <unistd.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <limits.h>
#include <time.h>
#if defined(__LINUX)
#include <dirent.h>
#include <errno.h>
#include <sys/stat.h>
#endif
#include "hdal.h"
#include "vendor_videocapture.h"
#include "vendor_videoprocess.h"
#include "../Config/app_config.h"
#include "../Config/config_file.h"
#include "../Config/hardware_config.h"
#include "../Driver/I2C/i2c.h"
#include "vendor_isp.h"
#include "../Correction/BPR/bpr.h"
#include "../Correction/FFC/ffc.h"
#include "../Correction/NUC/nuc.h"
#include "../Correction/TDC/tdc.h"
#include "../Correction/TDC/tdc_files.h"
#include "../Enhancement/AGC/agc_histogram_p1_p99.h"
#include "../Enhancement/AGC/agc_mode.h"
#include "../Enhancement/AGC/agc_weighted.h"
#include "../Enhancement/Denoise/raw_temporal_denoise.h"
#include "../Enhancement/Gamma/gamma.h"
#include "../ISP/videoproc/videoproc_isp.h"
#include "../Driver/GPIO/gpio_control.h"
#include "Output/video_output.h"
#include "vendor_gfx.h"

#define MENU_OPTION_REFRESH (-2)

// platform dependent
#if defined(__LINUX)
#include <pthread.h>			//for pthread API
#else
#include <FreeRTOS_POSIX.h>
#include <FreeRTOS_POSIX/pthread.h> //for pthread API
#include <kwrap/util.h>		//for sleep API
#define sleep(x)    			vos_util_delay_ms(1000*(x))
#define usleep(x)   			vos_util_delay_us(x)
#endif

///////////////////////////////////////////////////////////////////////////////

//header
#define DBGINFO_BUFSIZE()	(0x200)

//RAW
#define VDO_RAW_BUFSIZE(w, h, pxlfmt)   (ALIGN_CEIL_4((w) * HD_VIDEO_PXLFMT_BPP(pxlfmt) / 8) * (h))
//CA for AWB
#define VDO_CA_BUF_SIZE(win_num_w, win_num_h) ALIGN_CEIL_4((win_num_w * win_num_h << 3) << 1)
//LA for AE
#define VDO_LA_BUF_SIZE(win_num_w, win_num_h) ALIGN_CEIL_4((win_num_w * win_num_h << 1) << 1)

//YUV
#define VDO_YUV_BUFSIZE(w, h, pxlfmt)	(ALIGN_CEIL_4((w) * HD_VIDEO_PXLFMT_BPP(pxlfmt) / 8) * (h))
///////////////////////////////////////////////////////////////////////////////

#define SEN_OUT_FMT     HD_VIDEO_PXLFMT_RAW16
#define CAP_OUT_FMT     (HD_VIDEO_PXLFMT_RAW16 | HD_VIDEO_PIX_PACK_LSB)
#define VCAP_SOURCE_FPS 60U
#define CA_WIN_NUM_W    32
#define CA_WIN_NUM_H    32
#define LA_WIN_NUM_W    32
#define LA_WIN_NUM_H    32

#define ATTO_640          0
#define OS05A10         1
#define RESOLUTION_SET  ATTO_640

#define DEFAULT_STARTUP_SKIP_FRAMES   30
#define DEFAULT_RUNTIME_SKIP_FRAMES   0
#define DEFAULT_SHUTTER_CLOSE_WAIT_MS 200
#define SHUTTER_CALIBRATION_PAUSED    1
#define YUV_STATS_WAIT_TIMEOUT_MS     1000U

#define THERMAL_SNAPSHOT_DIR          "/mnt/userdata/thermal_snapshot"
#define DISPLAY_DIAG_DIR              THERMAL_SNAPSHOT_DIR "/display_diag"
#define SNAPSHOT_PREFIX               "snapshot_"
#define DISPLAY_DIAG_PREFIX           "display_diag_"
#define SNAPSHOT_FRAME_BYTES          \
	((size_t)RAW_ACTIVE_W * RAW_ACTIVE_H * sizeof(UINT16))

#define VCAP_OUTPUT_DEPTH 1U
#define RAW_INPUT_SLOT_COUNT 2U
#define FFC_AVERAGE_FRAME_COUNT LIVEVIEW_FFC_RAW_COUNT
#define FFC_AVERAGE_SHIFT       2U
#define FFC_TEST_SAMPLE_COUNT   10U

#if (FFC_AVERAGE_FRAME_COUNT != 4U)
#error "FFC averaging currently supports exactly 4 frames"
#endif

#if (FFC_AVERAGE_SHIFT != 2U)
#error "Four-frame FFC averaging requires shift 2"
#endif

/* Requested ATTO640 active resolution used to select the sensor mode. */
#define SENSOR_MODE_W           640
#define SENSOR_MODE_H           480

/*
 * This port expects the ATTO640 VCAP driver to return the active image. It
 * expects dim=640x480 and loff=1280 bytes, with no dummy columns or
 * rows in the frame handed to this pipeline.
 */
#define RAW_SIZE_W              SENSOR_MODE_W
#define RAW_SIZE_H              SENSOR_MODE_H

#if (RESOLUTION_SET == ATTO_640)
#define VDO_SIZE_W      RAW_SIZE_W
#define VDO_SIZE_H      RAW_SIZE_H
#endif

/* The complete VCAP frame is also the 640x480 active image. */
#define RAW_ACTIVE_X            0
#define RAW_ACTIVE_Y            0
#define RAW_ACTIVE_W            RAW_SIZE_W
#define RAW_ACTIVE_H            RAW_SIZE_H

_Static_assert(RAW_SIZE_W == TDC_RAW_WIDTH && RAW_SIZE_H == TDC_RAW_HEIGHT,
               "TDC table dimensions must match the NT533 RAW frame");

#define VIDEO_OUTPUT_WIDTH       RAW_ACTIVE_W
#define VIDEO_OUTPUT_HEIGHT      RAW_ACTIVE_H
#define RTSP_OUTPUT_BITRATE_BPS  (4U * 1024U * 1024U)

#define VIDEOCAP_ALG_FUNC 0//HD_VIDEOCAP_FUNC_AE | HD_VIDEOCAP_FUNC_AWB

static UINT32 g_fps = 30;
static VIDEO_OUTPUT_MODE g_output_mode = VIDEO_OUTPUT_MODE_UVC;
static int g_liveview_mirror = 1;

static UINT32 g_startup_skip_frames = DEFAULT_STARTUP_SKIP_FRAMES;
/* VCAP frames dropped after each frame successfully submitted to VideoProc. */
static UINT32 g_runtime_skip_frames = DEFAULT_RUNTIME_SKIP_FRAMES;
static UINT32 g_shutter_close_wait_ms = DEFAULT_SHUTTER_CLOSE_WAIT_MS;

static pthread_mutex_t g_raw_copy_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_raw_copy_cond = PTHREAD_COND_INITIALIZER;
static int g_raw_copy_pending, g_raw_copy_done, g_raw_copy_result;
static int g_raw_copy_require_open;
static UINTPTR g_raw_copy_dst_va = 0;
static UINT32 g_raw_copy_size = 0;
static volatile int g_yuv_stats_pending = 0;
static UINT32 g_yuv_diag_id = 0;
static UINT32 g_display_diag_count = 0;
static VIDEO_OUTPUT *g_diagnostic_video_output = NULL;
static int g_proc_input_format_logged = 0;
static UINT64 g_shutter_next_calibration_ms = 0;
static int g_manual_calibration_active = 0;
static int liveview_manual_calibration_busy(void)
{
    return __atomic_load_n(&g_manual_calibration_active, __ATOMIC_ACQUIRE);
}
static unsigned g_weighted_history_generation;
static unsigned g_correction_calibration_generation;
static int g_shutter_reschedule_after_manual_calibration = 0;
static int display_diag_get_next_id(UINT32 *p_diag_id);
///////////////////////////////////////////////////////////////////////////////

static int liveview_prepare_output_directories(void)
{
#if defined(__LINUX)
	const char *directories[] = {
		THERMAL_SNAPSHOT_DIR,
		DISPLAY_DIAG_DIR,
	};
	size_t i;

	for (i = 0; i < sizeof(directories) / sizeof(directories[0]); i++) {
		struct stat path_stat;

		if (mkdir(directories[i], 0775) == 0) {
			continue;
		}
		if (errno == EEXIST && stat(directories[i], &path_stat) == 0 &&
		    S_ISDIR(path_stat.st_mode)) {
			continue;
		}
		printf("create output directory %s fail: %s\n",
		       directories[i], strerror(errno));
		return -1;
	}
#endif

	return 0;
}

static int liveview_request_raw_copy(UINTPTR dst_va, UINT32 size, int require_open)
{
	struct timespec deadline;

	if (dst_va == 0 || size == 0) {
		return -1;
	}

	pthread_mutex_lock(&g_raw_copy_lock);
	if (g_raw_copy_pending) {
		pthread_mutex_unlock(&g_raw_copy_lock);
		printf("raw copy request is busy\n");
		return -1;
	}

	g_raw_copy_dst_va = dst_va;
	g_raw_copy_size = size;
	g_raw_copy_require_open = require_open;
	g_raw_copy_result = -1;
	g_raw_copy_done = 0;
	g_raw_copy_pending = 1;

	clock_gettime(CLOCK_REALTIME, &deadline);
	deadline.tv_sec += 5;
	while (!g_raw_copy_done &&
	       pthread_cond_timedwait(&g_raw_copy_cond, &g_raw_copy_lock, &deadline) == 0) {}
	int result = g_raw_copy_result;
	if (!g_raw_copy_done)
		printf("raw copy request timeout\n");
	g_raw_copy_pending = 0;
	pthread_mutex_unlock(&g_raw_copy_lock);
	return result;
}

static int liveview_copy_next_raw(UINTPTR dst_va, UINT32 size)
{
	return liveview_request_raw_copy(dst_va, size, 0);
}

static int liveview_request_yuv_statistics(void)
{
    if (liveview_prepare_output_directories() != 0) return -1;
	UINT32 wait_count = 0;
	UINT32 diag_id;
	char mjpeg_path[192];
	HD_RESULT encoded_ret = HD_ERR_NG;

	if (!liveview_is_running()) {
		printf("YUV statistics unavailable: Liveview is stopped\n");
		return -1;
	}

	if (g_yuv_stats_pending) {
		printf("YUV statistics request is already pending\n");
	} else {
		if (display_diag_get_next_id(&diag_id) != 0) {
			printf("allocate display diagnostic sequence fail\n");
			return -1;
		}
		g_yuv_diag_id = diag_id;
		g_yuv_stats_pending = 1;
		snprintf(mjpeg_path, sizeof(mjpeg_path),
			 DISPLAY_DIAG_DIR "/display_diag_%04u_uvc_mjpeg_%ux%u.jpg",
			 diag_id, VIDEO_OUTPUT_WIDTH, VIDEO_OUTPUT_HEIGHT);
		if (g_diagnostic_video_output != NULL) {
			encoded_ret = video_output_request_encoded_snapshot(
				g_diagnostic_video_output, mjpeg_path);
		}
		printf("Display diagnostic %04u requested for the next VideoProc "
		       "Y frame; MJPEG=%s\n", diag_id,
		       encoded_ret == HD_OK ? "requested" : "unavailable");
	}

	while (g_yuv_stats_pending && wait_count < YUV_STATS_WAIT_TIMEOUT_MS) {
		usleep(1000);
		wait_count++;
	}
	if (g_yuv_stats_pending) {
		printf("YUV statistics are still pending; waiting for a VideoProc frame\n");
	}

	return 0;
}

static UINT64 liveview_get_time_ms(void)
{
	struct timespec ts;

	if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
		return 0;
	}

	return (UINT64)ts.tv_sec * 1000 + (UINT64)ts.tv_nsec / 1000000;
}



#ifdef RAW_STAGE_TIMING
typedef struct {
	UINT64 total_us;
	UINT32 samples;
} RAW_STAGE_SAMPLE;

typedef struct {
	UINT64 start_us;
	UINT32 pulled, paced, runtime_skipped, submitted, early_release;
	RAW_STAGE_SAMPLE pull_wait, vcap_hold, pre_agc, weighted_read, weighted_calc, staging, rawall_wait;
} RAW_STAGE_STATS;

static UINT64 raw_stage_time_us(void)
{
	struct timespec ts;
	if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
	return (UINT64)ts.tv_sec * 1000000U + (UINT64)ts.tv_nsec / 1000U;
}

static void raw_stage_record(RAW_STAGE_SAMPLE *sample, UINT64 start_us)
{
	UINT64 end_us = raw_stage_time_us();
	if (!start_us || end_us < start_us) return;
	sample->total_us += end_us - start_us;
	++sample->samples;
}

static uint64_t raw_stage_average(const RAW_STAGE_SAMPLE *sample)
{
	return sample->samples ? (uint64_t)(sample->total_us / sample->samples) : 0;
}

#define RAW_STAGE_BEGIN(name) UINT64 name = raw_stage_time_us()
#define RAW_STAGE_RECORD(stream, stage, start) raw_stage_record(&(stream)->raw_stage.stage, (start))
#define RAW_STAGE_COUNT(stream, counter) (++(stream)->raw_stage.counter)
#else
#define RAW_STAGE_BEGIN(name) ((void)0)
#define RAW_STAGE_RECORD(stream, stage, start) ((void)0)
#define RAW_STAGE_COUNT(stream, counter) ((void)0)
#endif

static void liveview_sleep_ms(UINT32 duration_ms)
{
	while (duration_ms >= 500U) {
		usleep(500000U);
		duration_ms -= 500U;
	}
	if (duration_ms > 0) {
		usleep(duration_ms * 1000U);
	}
}

static void liveview_schedule_next_shutter_calibration(void)
{
	UINT32 interval_sec = ffc_get_shutter_interval_sec();

	if (interval_sec == 0) {
		g_shutter_next_calibration_ms = 0;
        return;
	}
	g_shutter_next_calibration_ms =
		liveview_get_time_ms() + (UINT64)interval_sec * 1000;
}

static HD_RESULT mem_init(void)
{
	HD_RESULT              ret;
	HD_COMMON_MEM_INIT_CONFIG mem_cfg = {0};
	UINT32 id;

	// config common pool (cap)
	id = 0;
	mem_cfg.pool_info[id].type = HD_COMMON_MEM_COMMON_POOL;
	//normal
	mem_cfg.pool_info[id].blk_size = DBGINFO_BUFSIZE()
    													+VDO_CA_BUF_SIZE(CA_WIN_NUM_W, CA_WIN_NUM_H)
    													+VDO_LA_BUF_SIZE(LA_WIN_NUM_W, LA_WIN_NUM_H);

	mem_cfg.pool_info[id].blk_size += VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT);
	mem_cfg.pool_info[id].blk_cnt = 2 + 18 + (RAW_INPUT_SLOT_COUNT - 1U);
	// 18 dedicated RAW blocks, plus one extra final RAWALL input for overlap.
	mem_cfg.pool_info[id].ddr_id = DDR_ID0;

	// config common pool (main)
	id++;
	mem_cfg.pool_info[id].type = HD_COMMON_MEM_COMMON_POOL;
	mem_cfg.pool_info[id].blk_size = DBGINFO_BUFSIZE()+VDO_YUV_BUFSIZE(VIDEO_OUTPUT_WIDTH, VIDEO_OUTPUT_HEIGHT, HD_VIDEO_PXLFMT_YUV420);
	mem_cfg.pool_info[id].blk_cnt = 7; /* Includes VPE output/encoder-held buffers. */
	mem_cfg.pool_info[id].ddr_id = DDR_ID0;

	// TDC common pool (main)
	id++;
	mem_cfg.pool_info[id].type = HD_COMMON_MEM_COMMON_POOL;
	mem_cfg.pool_info[id].blk_size = TDC_TABLE_BYTES;
	mem_cfg.pool_info[id].blk_cnt = 5; /* Two coefficient tables, two correction banks and GFX scratch. */
	mem_cfg.pool_info[id].ddr_id = DDR_ID0;

	/* IVE pseudo color: 256-byte Y LUT and tightly packed Y output. */
	id++;
	mem_cfg.pool_info[id].type = HD_COMMON_MEM_COMMON_POOL;
	mem_cfg.pool_info[id].blk_size = 256;
	mem_cfg.pool_info[id].blk_cnt = 1;
	mem_cfg.pool_info[id].ddr_id = DDR_ID0;
	id++;
	mem_cfg.pool_info[id].type = HD_COMMON_MEM_COMMON_POOL;
	mem_cfg.pool_info[id].blk_size = RAW_ACTIVE_W * RAW_ACTIVE_H;
	mem_cfg.pool_info[id].blk_cnt = 1;
	mem_cfg.pool_info[id].ddr_id = DDR_ID0;
	ret = hd_common_mem_init(&mem_cfg);
	return ret;
}

static HD_RESULT mem_exit(void)
{
	HD_RESULT ret = HD_OK;
	hd_common_mem_uninit();
	return ret;
}

///////////////////////////////////////////////////////////////////////////////

static HD_RESULT get_cap_caps(HD_PATH_ID video_cap_ctrl, HD_VIDEOCAP_SYSCAPS *p_video_cap_syscaps)
{
	return hd_videocap_get(video_cap_ctrl, HD_VIDEOCAP_PARAM_SYSCAPS,
		p_video_cap_syscaps);
}

static HD_RESULT set_cap_cfg(HD_PATH_ID *p_video_cap_ctrl)
{
	HD_RESULT ret = HD_OK;
	HD_VIDEOCAP_DRV_CONFIG cap_cfg = {0};
	HD_PATH_ID video_cap_ctrl = 0;
	HD_VIDEOCAP_CTRL iq_ctl = {0};

    #if (RESOLUTION_SET == ATTO_640)
	snprintf(cap_cfg.sen_cfg.sen_dev.driver_name, HD_VIDEOCAP_SEN_NAME_LEN-1, "nvt_sen_atto640");
	printf("Using nvt_sen_atto640\n");
	#elif (RESOLUTION_SET == OS05A10)
	snprintf(cap_cfg.sen_cfg.sen_dev.driver_name, HD_VIDEOCAP_SEN_NAME_LEN-1, "nvt_sen_os05a10");
	printf("Using nvt_sen_os05a10\n");
	#endif

// origin: 	cap_cfg.sen_cfg.sen_dev.if_type = HD_COMMON_VIDEO_IN_TDIO;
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

	*p_video_cap_ctrl = video_cap_ctrl;
	return ret;
}

static HD_RESULT set_cap_param(HD_PATH_ID video_cap_path, HD_DIM *p_dim)
{
	HD_RESULT ret = HD_OK;
	{//select sensor mode, manually or automatically
		HD_VIDEOCAP_IN video_in_param = {0};

		video_in_param.sen_mode = HD_VIDEOCAP_SEN_MODE_AUTO; //auto select sensor mode by the parameter of HD_VIDEOCAP_PARAM_OUT
		video_in_param.frc = HD_VIDEO_FRC_RATIO(VCAP_SOURCE_FPS, 1);
		video_in_param.dim.w = p_dim->w;
		video_in_param.dim.h = p_dim->h;
		video_in_param.pxlfmt = SEN_OUT_FMT;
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

///////////////////////////////////////////////////////////////////////////////

static HD_RESULT set_proc_cfg(HD_PATH_ID *p_video_proc_ctrl, HD_DIM* p_max_dim, HD_OUT_ID _out_id)
{
	HD_RESULT ret = HD_OK;
	HD_VIDEOPROC_DEV_CONFIG video_cfg_param = {0};
	HD_VIDEOPROC_CTRL video_ctrl_param = {0};
	HD_VIDEOPROC_LL_CONFIG video_ll_param = {0};
	HD_PATH_ID video_proc_ctrl = 0;
	UINT32 alg_func = 0;

	ret = hd_videoproc_open(0, _out_id, &video_proc_ctrl); //open this for device control
	if (ret != HD_OK)
		return ret;
	*p_video_proc_ctrl = video_proc_ctrl;

	if (p_max_dim != NULL ) {
		video_cfg_param.pipe = HD_VIDEOPROC_PIPE_RAWALL;
		video_cfg_param.isp_id = g_thermal_pipeline_id;
		video_cfg_param.ctrl_max.func = alg_func;
		video_cfg_param.in_max.func = 0;
		video_cfg_param.in_max.dim.w = p_max_dim->w;
		video_cfg_param.in_max.dim.h = p_max_dim->h;
		video_cfg_param.in_max.pxlfmt = CAP_OUT_FMT;
		video_cfg_param.in_max.frc = HD_VIDEO_FRC_RATIO(1,1);
		ret = hd_videoproc_set(video_proc_ctrl, HD_VIDEOPROC_PARAM_DEV_CONFIG, &video_cfg_param);
		if (ret != HD_OK) {
			return ret;
		}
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

	ret = hd_videoproc_set(video_proc_ctrl, HD_VIDEOPROC_PARAM_CTRL, &video_ctrl_param);
	if (ret != HD_OK) return ret;

	video_ll_param.delay_trig_lowlatency = 0;
	ret = hd_videoproc_set(video_proc_ctrl, HD_VIDEOPROC_PARAM_LL_CONFIG, &video_ll_param);
	printf("VideoProc application function flags: 0x%x\n", alg_func);

	*p_video_proc_ctrl = video_proc_ctrl;

	return ret;
}

static HD_RESULT set_proc_param(HD_PATH_ID video_proc_path, HD_DIM* p_dim,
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
static HD_RESULT liveview_set_proc_input_direction(HD_PATH_ID path)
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

static IQT_TONE_PARAM g_agc_baseline_tone;
static int g_agc_baseline_valid;

static HD_RESULT liveview_bypass_isp_tone_for_cpu_agc(void)
{
	IQT_TONE_PARAM tone = {0};
	IQT_TONE_PARAM verify = {0};
	HD_RESULT ret;
	UINT32 previous_enable;

	if (!agc_histogram_p1_p99_is_enabled() && !agc_weighted_is_enabled()) {
		return HD_OK;
	}

	tone.id = g_thermal_pipeline_id;
	ret = vendor_isp_get_iq(IQT_ITEM_TONE_PARAM, &tone);
	if (ret != HD_OK) {
		printf("%s: get ISP Tone Curve failed=%d\n",
		       agc_mode_name(agc_mode_get()), ret);
		return ret;
	}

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

///////////////////////////////////////////////////////////////////////////////

typedef struct {
	HD_COMMON_MEM_VB_BLK blk;
	UINTPTR pa, va;
	UINT64 timestamp, count;
	int pending;
} RAW_INPUT_SLOT;

typedef struct _VIDEO_LIVEVIEW {

	// (1)
	HD_VIDEOCAP_SYSCAPS cap_syscaps;
	HD_PATH_ID cap_ctrl;
	HD_PATH_ID cap_path;

	HD_DIM  cap_dim;

	// RAW pipeline worker state
#ifdef RAW_STAGE_TIMING
	RAW_STAGE_STATS raw_stage;
#endif
	pthread_t  cap_thread_id;
	UINT32	cap_enter;
	UINT32	cap_exit;
	volatile UINT32 cap_snap;
	pthread_t  proc_thread_id;
	UINT32	proc_enter;
	UINT32	proc_exit;

	// (2)
	HD_DIM  proc_max_dim;
	HD_PATH_ID proc_ctrl;
	HD_PATH_ID proc_path;
	FRAME_LEASE cap_lease, proc_lease;
	RAW_INPUT_SLOT raw_input_slots[RAW_INPUT_SLOT_COUNT];
	UINT32 raw_input_next_slot;
	HD_VIDEO_FRAME vpe_held_input;
	int vpe_input_held;

	// (3) Selected UVC MJPEG or RTSP H.265 output
	VIDEO_OUTPUT video_output;

	HD_COMMON_MEM_VB_BLK thermal_nuc_out_blk;
	UINTPTR thermal_nuc_out_pa;
	UINTPTR thermal_nuc_out_va;

	HD_COMMON_MEM_VB_BLK thermal_mul16_blk;
	UINTPTR thermal_mul16_pa;
	UINTPTR thermal_mul16_va;

	HD_COMMON_MEM_VB_BLK thermal_tdc_out_blk;
	UINTPTR thermal_tdc_out_pa;
	UINTPTR thermal_tdc_out_va;

	HD_COMMON_MEM_VB_BLK thermal_k_frame_blk;
	UINTPTR thermal_k_frame_pa;
	UINTPTR thermal_k_frame_va;

	HD_COMMON_MEM_VB_BLK thermal_b_frame_blk;
	UINTPTR thermal_b_frame_pa;
	UINTPTR thermal_b_frame_va;

	HD_COMMON_MEM_VB_BLK thermal_b_plus_blk;
	UINTPTR thermal_b_plus_pa;
	UINTPTR thermal_b_plus_va;

	HD_COMMON_MEM_VB_BLK thermal_b_minus_blk;
	UINTPTR thermal_b_minus_pa;
	UINTPTR thermal_b_minus_va;

	HD_COMMON_MEM_VB_BLK thermal_nuc_minus_blk;
	UINTPTR thermal_nuc_minus_pa;
	UINTPTR thermal_nuc_minus_va;

	HD_COMMON_MEM_VB_BLK thermal_nuc_plus_blk;
	UINTPTR thermal_nuc_plus_pa;
	UINTPTR thermal_nuc_plus_va;

	HD_COMMON_MEM_VB_BLK thermal_ffc_out_blk;
	UINTPTR thermal_ffc_out_pa;
	UINTPTR thermal_ffc_out_va;
	HD_COMMON_MEM_VB_BLK thermal_ffc_sum_blk;
	UINTPTR thermal_ffc_sum_pa;
	UINTPTR thermal_ffc_sum_va;
	HD_COMMON_MEM_VB_BLK thermal_ffc_zero_blk;		// Tim FFC
	UINTPTR thermal_ffc_zero_pa;
	UINTPTR thermal_ffc_zero_va;

	HD_COMMON_MEM_VB_BLK thermal_ffc_b_plus_blk;
	UINTPTR thermal_ffc_b_plus_pa;
	UINTPTR thermal_ffc_b_plus_va;

	HD_COMMON_MEM_VB_BLK thermal_ffc_b_minus_blk;
	UINTPTR thermal_ffc_b_minus_pa;
	UINTPTR thermal_ffc_b_minus_va;

	HD_COMMON_MEM_VB_BLK thermal_ffc_interval_blk;
	UINTPTR thermal_ffc_interval_pa;
	UINTPTR thermal_ffc_interval_va;

	HD_COMMON_MEM_VB_BLK thermal_agc_histogram_p1_p99_out_blk;
	UINTPTR thermal_agc_histogram_p1_p99_out_pa;
	UINTPTR thermal_agc_histogram_p1_p99_out_va;
	uint32_t *agc_histogram_p1_p99_workspace;
	AGC_HISTOGRAM_P1_P99_STATE agc_histogram_p1_p99_state;
    HD_COMMON_MEM_VB_BLK thermal_dns_out_blk;
    UINTPTR thermal_dns_out_pa, thermal_dns_out_va;
    UINTPTR raw_read_map_va;
    UINT32 raw_read_map_size;
    RAW_TEMPORAL_DENOISE_STATE raw_temporal;
    RAW_TEMPORAL_DENOISE_PARAMS raw_last_params;
    unsigned raw_history_generation, raw_correction_tag, raw_shading_generation, raw_ffc_generation, raw_nuc_generation, raw_tdc_generation;
	AGC_WEIGHTED_WORKSPACE *agc_weighted_workspace;
	unsigned weighted_history_generation;
	UINT32 weighted_frames, weighted_errors;
	UINT32 agc_histogram_p1_p99_frame_count;
	UINT32 agc_histogram_p1_p99_error_count;

} VIDEO_LIVEVIEW;

#ifdef RAW_STAGE_TIMING
static void raw_stage_report(VIDEO_LIVEVIEW *stream)
{
	RAW_STAGE_STATS *stats = &stream->raw_stage;
	UINT64 now_us = raw_stage_time_us();
	if (!now_us) return;
	if (!stats->start_us) {
		*stats = (RAW_STAGE_STATS){ .start_us = now_us };
		return;
	}
	UINT64 elapsed_us = now_us - stats->start_us;
	if (elapsed_us < 3000000U) return;
	printf("RAW_STAGE_US window_ms=%" PRIu64
	       " pull_ok=%u pace_skip=%u runtime_skip=%u weighted=%u rawall_push=%u early_release=%u"
	       " pull_wait=%" PRIu64 " vcap_hold=%" PRIu64 " pre_agc=%" PRIu64 " weighted_read=%" PRIu64
	       " weighted_calc=%" PRIu64 " staging=%" PRIu64 " rawall_wait=%" PRIu64 "\n",
	       (uint64_t)(elapsed_us / 1000U), stats->pulled, stats->paced, stats->runtime_skipped,
	       stats->weighted_calc.samples, stats->submitted, stats->early_release,
	       raw_stage_average(&stats->pull_wait), raw_stage_average(&stats->vcap_hold),
	       raw_stage_average(&stats->pre_agc),
	       raw_stage_average(&stats->weighted_read), raw_stage_average(&stats->weighted_calc),
	       raw_stage_average(&stats->staging), raw_stage_average(&stats->rawall_wait));
	*stats = (RAW_STAGE_STATS){ .start_us = now_us };
}
#endif

typedef struct {
	VIDEO_LIVEVIEW stream[1];
	int initialized;
	int running;
	int result;
	int common_inited;
	int mem_inited;
	int modules_inited;
	int isp_inited;
	int thermal_frame_created;
	int module_open_attempted;
	int cap_thread_created;
	int proc_thread_created;
	int pseudo_started;
	int snapshot_writer_started;
	int proc_bound;
	int cap_started;
	int proc_started;
} LIVEVIEW_CONTEXT;

typedef struct {
	pthread_t thread_id;
	pthread_mutex_t lock;
	pthread_cond_t cond;
	unsigned char *input_buffer;
	unsigned char *corrected_buffer;
	unsigned char *agc_output_buffer;
	unsigned char *dns_buffer;
	UINT32 snapshot_id;
	int final_is_input;
	int has_agc_output;
	int has_dns;
    uint32_t request_id, capture_id, link_session, stage_mask;
    UINT64 timestamp_us;
	int thread_created;
	int exit_requested;
	int pending;
	int busy;
} SNAPSHOT_WRITER;

/* Protected by g_snapshot_writer.lock; job owns input_buffer until written. */
static struct {
	int active, job, type;
	UINT64 started_ms;
	unsigned long long target_frames;
	unsigned long long saved, skipped, sequence;
	char path[160];
    uint32_t request_id, capture_id, link_session;
    UINT64 timestamp_us;
    int event_pending;
    int bpr_capture, bpr_restore;
    UINT64 bpr_ready_ms;
    unsigned bpr_discard_frames;
	const char *reason;
} g_raw_recording;

static LIVEVIEW_CONTEXT g_liveview;
static UINT32 g_snapshot_count = 0;
static SNAPSHOT_WRITER g_snapshot_writer = {
	.lock = PTHREAD_MUTEX_INITIALIZER,
	.cond = PTHREAD_COND_INITIALIZER,
};
static LIVEVIEW_FFC_RAW_CAPTURE *g_ffc_raw_owner; /* Protected by g_snapshot_writer.lock. */
static pthread_mutex_t g_raw_input_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_raw_input_cond = PTHREAD_COND_INITIALIZER;
static pthread_mutex_t g_liveview_lifecycle_lock;
static pthread_once_t g_lifecycle_once=PTHREAD_ONCE_INIT;
static void liveview_init_control_lock(void)
{
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_settype(&attr,PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&g_liveview_lifecycle_lock,&attr);
    pthread_mutexattr_destroy(&attr);
}
void liveview_control_lock(void) { pthread_once(&g_lifecycle_once,liveview_init_control_lock); pthread_mutex_lock(&g_liveview_lifecycle_lock); }
void liveview_control_unlock(void) { pthread_mutex_unlock(&g_liveview_lifecycle_lock); }
static pthread_mutex_t g_liveview_fault_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_shutter_calibration_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_manual_calibration_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_ffc_test_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_ffc_test_cond = PTHREAD_COND_INITIALIZER;
static int g_liveview_shutter_fault = 0;
static int g_liveview_stop_request = 0;
static int g_liveview_fault_stop_worker_active = 0;
static int g_ffc_test_pending = 0;
static int g_ffc_test_running = 0;
static int g_ffc_test_worker_active = 0;
static int g_ffc_test_result = -1;
static int g_ffc_test_kind = 1;
static LIVEVIEW_FFC_RAW_CAPTURE *g_ffc_test_capture;
static int g_ffc_enable_after_test;
static int g_shutter_calibrating;

static void liveview_stop_pipeline(LIVEVIEW_CONTEXT *ctx);
static HD_RESULT raw_input_wait(VIDEO_LIVEVIEW *stream);

static int liveview_request_ffc_operation(int kind, LIVEVIEW_FFC_RAW_CAPTURE *capture)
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
	g_ffc_test_kind = kind;
	g_ffc_test_capture = capture;
	g_ffc_test_pending = 1;
	while (g_ffc_test_pending || g_ffc_test_running) {
		pthread_cond_wait(&g_ffc_test_cond, &g_ffc_test_lock);
	}
	result = g_ffc_test_result;
	if (capture) g_ffc_test_capture = NULL;
	pthread_mutex_unlock(&g_ffc_test_lock);

	return result;
}

static int liveview_request_ffc_test(void)
{
	return liveview_request_ffc_operation(1, NULL);
}

static int liveview_request_shading_calibration(void)
{
	return liveview_request_ffc_operation(2, NULL);
}

static int liveview_take_ffc_test_request(LIVEVIEW_FFC_RAW_CAPTURE **capture)
{
	int requested = 0;

	pthread_mutex_lock(&g_ffc_test_lock);
	*capture = NULL;
	if (g_ffc_test_pending) {
		g_ffc_test_pending = 0;
		g_ffc_test_running = 1;
		requested = g_ffc_test_kind;
		*capture = g_ffc_test_capture;
	}
	pthread_mutex_unlock(&g_ffc_test_lock);

	return requested;
}

static int liveview_ffc_request_pending(void)
{
	int pending;
	pthread_mutex_lock(&g_ffc_test_lock);
	pending = g_ffc_test_pending;
	pthread_mutex_unlock(&g_ffc_test_lock);
	return pending;
}

static void liveview_finish_ffc_test(int result)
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
			g_shutter_reschedule_after_manual_calibration = 1;
			if (!ready)
				printf("FFC enable calibration failed; compensation remains off\n");
			else
				printf(requested ? "FFC calibration complete; compensation applied\n" :
				       "FFC calibration complete; compensation remains off as requested\n");
		}
		g_ffc_enable_after_test = 0;
		g_ffc_test_kind = 1;
		g_ffc_test_pending = 0;
		g_ffc_test_running = 0;
		g_ffc_test_result = result;
		pthread_cond_broadcast(&g_ffc_test_cond);
	}
	pthread_mutex_unlock(&g_ffc_test_lock);
	pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);
}

static void liveview_set_ffc_test_worker_active(int active)
{
	pthread_mutex_lock(&g_ffc_test_lock);
	g_ffc_test_worker_active = active ? 1 : 0;
	if (!g_ffc_test_worker_active &&
	    (g_ffc_test_pending || g_ffc_test_running)) {
		g_ffc_test_pending = 0;
		g_ffc_test_running = 0;
		g_ffc_test_result = -1;
        g_ffc_enable_after_test = 0;
        g_ffc_test_kind = 1;
		pthread_cond_broadcast(&g_ffc_test_cond);
	}
	pthread_mutex_unlock(&g_ffc_test_lock);
}

static void liveview_set_shutter_fault(int fault)
{
	pthread_mutex_lock(&g_liveview_fault_lock);
	g_liveview_shutter_fault = fault ? 1 : 0;
	pthread_mutex_unlock(&g_liveview_fault_lock);
}

static int liveview_stop_is_requested(void)
{
	int requested;

	pthread_mutex_lock(&g_liveview_fault_lock);
	requested = g_liveview_stop_request;
	pthread_mutex_unlock(&g_liveview_fault_lock);
	return requested;
}

static void *liveview_fault_stop_worker(void *arg)
{
	(void)arg;

	printf("Pipeline fault: stopping liveview\n");
	liveview_stop();

	pthread_mutex_lock(&g_liveview_fault_lock);
	g_liveview_stop_request = 0;
	g_liveview_fault_stop_worker_active = 0;
	pthread_mutex_unlock(&g_liveview_fault_lock);
	return 0;
}

static void liveview_request_fault_stop(VIDEO_LIVEVIEW *stream, int shutter_fault)
{
	pthread_t stop_thread_id;
	int ret;
	int create_worker = 0;

	pthread_mutex_lock(&g_liveview_fault_lock);
	if (shutter_fault) g_liveview_shutter_fault = 1;
    g_liveview.result = HD_ERR_NG;
	g_liveview_stop_request = 1;
	if (!g_liveview_fault_stop_worker_active) {
		g_liveview_fault_stop_worker_active = 1;
		create_worker = 1;
	}
	pthread_mutex_unlock(&g_liveview_fault_lock);

	stream->cap_exit = stream->proc_exit = 1;
    pthread_mutex_lock(&g_raw_input_lock);
    pthread_cond_broadcast(&g_raw_input_cond);
    pthread_mutex_unlock(&g_raw_input_lock);

	if (!create_worker) {
		return;
	}

	ret = pthread_create(&stop_thread_id, NULL,
			     liveview_fault_stop_worker, NULL);
	if (ret != 0) {
		printf("create shutter fault stop worker failed=%d\n", ret);
		pthread_mutex_lock(&g_liveview_fault_lock);
		g_liveview_fault_stop_worker_active = 0;
		pthread_mutex_unlock(&g_liveview_fault_lock);
		return;
	}
	pthread_detach(stop_thread_id);
}

static void liveview_request_shutter_fault_stop(VIDEO_LIVEVIEW *stream)
{
	liveview_request_fault_stop(stream, 1);
}

static HD_RESULT liveview_cap_pull(VIDEO_LIVEVIEW *stream,
	HD_VIDEO_FRAME *frame, INT32 wait_ms)
{
	HD_RESULT ret = frame_lease_pull(&stream->cap_lease, hd_videocap_pull_out_buf,
		stream->cap_path, frame, wait_ms);
	return ret;
}

static HD_RESULT liveview_cap_release(VIDEO_LIVEVIEW *stream,
	HD_VIDEO_FRAME *frame)
{
	HD_RESULT ret;
	(void)frame;
	ret = frame_lease_release(&stream->cap_lease,
		hd_videocap_release_out_buf, stream->cap_path);
	if (ret != HD_OK) {
		stream->cap_exit = 1;
		stream->proc_exit = 1;
		frame_lease_report("VCAP release failed; retaining frame", &stream->cap_lease);
		liveview_request_fault_stop(stream, 0);
	}
	return ret;
}

static HD_RESULT liveview_proc_release(VIDEO_LIVEVIEW *stream)
{
	HD_RESULT ret = frame_lease_release(&stream->proc_lease,
		hd_videoproc_release_out_buf, stream->proc_path);
	if (ret != HD_OK) {
		stream->cap_exit = 1;
		stream->proc_exit = 1;
		frame_lease_report("RAWALL release failed; retaining frame", &stream->proc_lease);
		liveview_request_fault_stop(stream, 0);
	}
	return ret;
}


static void liveview_on_shutter_failure(void)
{
	liveview_request_shutter_fault_stop(&g_liveview.stream[0]);
}

static int liveview_bpr_capture_active(void)
{
	int active;
	pthread_mutex_lock(&g_snapshot_writer.lock);
	active = g_raw_recording.bpr_capture;
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	return active;
}

static int liveview_manual_shutter_command(int open)
{
	int ret;

	if (pthread_mutex_trylock(&g_shutter_calibration_lock) != 0) {
		printf("Shutter command blocked: shutter-closed calibration is active\n");
		return -1;
	}
	if (liveview_manual_calibration_busy()) {
		pthread_mutex_unlock(&g_shutter_calibration_lock);
		printf("Shutter command blocked: manual calibration is active\n");
		return -1;
	}

	if (liveview_bpr_capture_active()) {
		pthread_mutex_unlock(&g_shutter_calibration_lock);
		printf("Shutter command blocked: BPR RAW capture is active\n");
		return -1;
	}

	if (open) {
		ret = gpio_shutter_open();
		if (ret == 0) {
			liveview_set_shutter_fault(0);
		}
	} else {
		ret = gpio_shutter_close();
	}

	if (ret == 0) __atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
	pthread_mutex_unlock(&g_shutter_calibration_lock);
	return ret;
}

static int liveview_on_manual_calibration_state(const char *name, int active)
{
	int shutter_calibration_enabled;
	const char *calibration_name = name != NULL ? name : "manual";

	liveview_control_lock();
	if (active && (!g_liveview.running || liveview_remote_capture_busy() || virtual_com_upload_busy())) {
		liveview_control_unlock();
		printf("%s unavailable: Liveview is stopped or busy\n", calibration_name);
		return -1;
	}
	pthread_mutex_lock(&g_shutter_calibration_lock);
	pthread_mutex_lock(&g_manual_calibration_lock);
	/* Final submission uses the same correction lock. Drain the previous
	 * normal frame before handing ISP/shutter ownership to calibration. */
	if (active && raw_input_wait(&g_liveview.stream[0]) != HD_OK) {
		pthread_mutex_unlock(&g_manual_calibration_lock);
		pthread_mutex_unlock(&g_shutter_calibration_lock);
		liveview_control_unlock();
		liveview_request_fault_stop(&g_liveview.stream[0], 0);
		return -1;
	}
	__atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
    __atomic_add_fetch(&g_correction_calibration_generation, 1U, __ATOMIC_RELAXED);
	shutter_calibration_enabled = ffc_is_enabled() && ffc_get_shutter_interval_sec() > 0;
	if (active) {
		g_shutter_reschedule_after_manual_calibration = 0;
		__atomic_store_n(&g_manual_calibration_active, 1, __ATOMIC_RELEASE);
		if (shutter_calibration_enabled) {
			printf("Automatic shutter calibration paused for %s calibration\n",
			       calibration_name);
		}
	} else {
		g_shutter_reschedule_after_manual_calibration = 1;
		__atomic_store_n(&g_manual_calibration_active, 0, __ATOMIC_RELEASE);
		if (shutter_calibration_enabled) {
			printf("Automatic shutter calibration resumed after %s calibration\n",
			       calibration_name);
		}
	}
	pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);
	liveview_control_unlock();
	return 0;
}

static int liveview_prepare_shutter_interval(int *enabled)
{
    int paused;
    pthread_mutex_lock(&g_shutter_calibration_lock);
    int current = ffc_is_enabled() && ffc_get_shutter_interval_sec() > 0;
    if (current != *enabled || g_shutter_reschedule_after_manual_calibration) {
        if (current) liveview_schedule_next_shutter_calibration();
        else g_shutter_next_calibration_ms = 0;
        g_shutter_reschedule_after_manual_calibration = 0;
    }
    *enabled = current;
    pthread_mutex_lock(&g_manual_calibration_lock);
    paused = g_manual_calibration_active || liveview_bpr_capture_active();
    pthread_mutex_unlock(&g_manual_calibration_lock);
    pthread_mutex_unlock(&g_shutter_calibration_lock);
    return paused;
}

typedef struct {
	const uint16_t *data;
	UINT32 stride;
	int temporary;
} RAW_CPU_READ;

/* The RAW worker owns this temporary map. Keep it for retry if unmap fails. */
static HD_RESULT raw_cpu_unmap(VIDEO_LIVEVIEW *stream)
{
	if (!stream->raw_read_map_va) return HD_OK;
	HD_RESULT ret = hd_common_mem_munmap((void *)stream->raw_read_map_va,
		stream->raw_read_map_size);
	if (ret == HD_OK) {
		stream->raw_read_map_va = 0;
		stream->raw_read_map_size = 0;
	}
	return ret;
}

static HD_RESULT raw_cpu_read_open(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame,
	RAW_CPU_READ *read)
{
	const UINT32 row_bytes = RAW_SIZE_W * sizeof(uint16_t);
	if (!stream || !frame || !frame->phy_addr[0] ||
	    frame->dim.w != RAW_SIZE_W || frame->dim.h != RAW_SIZE_H)
		return HD_ERR_NG;

	UINT32 stride = frame->loff[0];
	if (stride < row_bytes) stride *= sizeof(uint16_t);
	UINT32 plane_height = frame->ph[0] ? frame->ph[0] : frame->dim.h;
	if (stride < row_bytes || (stride & 1U) || plane_height < RAW_SIZE_H)
		return HD_ERR_NG;
	*read = (RAW_CPU_READ){ .stride = stride };

	const struct {
		HD_COMMON_MEM_VB_BLK blk;
		UINTPTR pa, va;
		int hardware_written;
	} fixed[] = {
		{stream->thermal_dns_out_blk, stream->thermal_dns_out_pa, stream->thermal_dns_out_va, 0},
		{stream->thermal_agc_histogram_p1_p99_out_blk, stream->thermal_agc_histogram_p1_p99_out_pa,
			stream->thermal_agc_histogram_p1_p99_out_va, 0},
		{stream->thermal_ffc_out_blk, stream->thermal_ffc_out_pa, stream->thermal_ffc_out_va, 1},
		{stream->thermal_nuc_out_blk, stream->thermal_nuc_out_pa, stream->thermal_nuc_out_va, 1},
		{stream->thermal_tdc_out_blk, stream->thermal_tdc_out_pa, stream->thermal_tdc_out_va, 1},
	};
	for (size_t i = 0; i < sizeof(fixed) / sizeof(fixed[0]); ++i) {
		if (!fixed[i].blk || fixed[i].blk != frame->blk) continue;
		if (fixed[i].pa != frame->phy_addr[0] || !fixed[i].va ||
		    stride != row_bytes || plane_height != RAW_SIZE_H)
			return HD_ERR_NG;
		read->data = (const uint16_t *)fixed[i].va;
		if (fixed[i].hardware_written)
			return hd_common_mem_cache_sync((void *)fixed[i].va, row_bytes * RAW_SIZE_H,
				HD_COMMON_MEM_DMA_FROM_DEVICE);
		return HD_OK; /* DNS/AGC output is still owned by the CPU. */
	}

	HD_RESULT ret = raw_cpu_unmap(stream);
	if (ret != HD_OK) return ret;
	UINTPTR map_pa = frame->blk ? hd_common_mem_blk2pa(frame->blk) : 0;
	if (!map_pa) map_pa = frame->phy_addr[0];
	if (frame->phy_addr[0] < map_pa) return HD_ERR_NG;
	UINTPTR offset = frame->phy_addr[0] - map_pa;
	UINT64 plane_size = (UINT64)stride * plane_height;
	if ((offset & 1U) || offset > UINT_MAX || plane_size > UINT_MAX - offset)
		return HD_ERR_NG;
	UINT32 map_size = (UINT32)(plane_size + offset);
	UINTPTR va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, map_pa, map_size);
	if (!va || va == (UINTPTR)-1) return HD_ERR_NG;
	stream->raw_read_map_va = va;
	stream->raw_read_map_size = map_size;
	ret = hd_common_mem_cache_sync((void *)va, map_size, HD_COMMON_MEM_DMA_FROM_DEVICE);
	if (ret != HD_OK) {
		raw_cpu_unmap(stream);
		return ret;
	}
	read->temporary = 1;
	read->data = (const uint16_t *)(va + offset);
	return HD_OK;
}

static HD_RESULT raw_cpu_read_close(VIDEO_LIVEVIEW *stream, const RAW_CPU_READ *read)
{
	return read->temporary ? raw_cpu_unmap(stream) : HD_OK;
}

static int copy_active_raw_frame(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame,
	unsigned char *dst, size_t dst_size)
{
	RAW_CPU_READ read;
	if (!dst || dst_size < SNAPSHOT_FRAME_BYTES || raw_cpu_read_open(stream, frame, &read) != HD_OK)
		return -1;
	const size_t row_bytes = RAW_ACTIVE_W * sizeof(uint16_t);
	const uint8_t *src = (const uint8_t *)read.data +
		RAW_ACTIVE_Y * read.stride + RAW_ACTIVE_X * sizeof(uint16_t);
	for (UINT32 y = 0; y < RAW_ACTIVE_H; ++y)
		memcpy(dst + (size_t)y * row_bytes, src + (size_t)y * read.stride, row_bytes);
	return raw_cpu_read_close(stream, &read) == HD_OK ? 0 : -1;
}


static int save_y8_diagnostic_buffer(const unsigned char *y_buffer,
	size_t y_size, const char *file_path)
{
	FILE *fp = NULL;
	size_t write_size;
	int ret = -1;

	if (y_buffer == NULL || y_size == 0 || file_path == NULL) {
		return -1;
	}

	fp = fopen(file_path, "wb");
	if (fp == NULL) {
		printf("VideoProc Y8 diagnostic open %s fail\n", file_path);
		goto exit;
	}
	write_size = fwrite(y_buffer, 1, y_size, fp);
	if (write_size != y_size || ferror(fp)) {
		printf("VideoProc Y8 diagnostic write %s fail, size=%u expected=%u\n",
		       file_path, (unsigned int)write_size,
		       (unsigned int)y_size);
		goto exit;
	}
	if (fflush(fp) != 0) {
		printf("VideoProc Y8 diagnostic flush %s fail\n", file_path);
		goto exit;
	}
#if defined(__LINUX)
	if (fsync(fileno(fp)) != 0) {
		printf("VideoProc Y8 diagnostic sync %s fail: %s\n",
		       file_path, strerror(errno));
		goto exit;
	}
#endif
	if (fclose(fp) != 0) {
		fp = NULL;
		printf("VideoProc Y8 diagnostic close %s fail\n", file_path);
		goto exit;
	}
	fp = NULL;
	printf("VideoProc Y8 diagnostic saved: %s (%u bytes)\n",
	       file_path, (unsigned int)y_size);
	ret = 0;

exit:
	if (fp != NULL) {
		fclose(fp);
	}
	return ret;
}

static UINT8 yuv_histogram_percentile(const UINT64 histogram[256],
	UINT64 pixel_count, UINT32 percentile)
{
	UINT64 target_index;
	UINT64 cumulative = 0;
	UINT32 value;

	if (pixel_count == 0) {
		return 0;
	}
	target_index = ((pixel_count - 1U) * percentile) / 100U;
	for (value = 0; value < 256U; value++) {
		cumulative += histogram[value];
		if (cumulative > target_index) {
			return (UINT8)value;
		}
	}
	return 255U;
}

static void print_requested_yuv_frame_stats(const HD_VIDEO_FRAME *p_video_frame)
{
	UINTPTR blk_pa;
	UINTPTR map_pa;
	UINTPTR map_va;
	UINTPTR y_va;
	UINT32 data_offset;
	UINT32 stride;
	UINT32 plane_height;
	UINT32 map_size;
	UINT32 width;
	UINT32 height;
	UINT32 x;
	UINT32 y;
	UINT32 value;
	UINT8 min_value = 0xFF;
	UINT8 max_value = 0;
	UINT8 p1;
	UINT8 p50;
	UINT8 p99;
	UINT64 sum = 0;
	UINT64 pixel_count;
	UINT64 histogram[256] = {0};
	UINT64 limited_black_count = 0;
	UINT64 limited_white_count = 0;
	UINT32 unique_count = 0;
	unsigned char *y_buffer = NULL;
	char file_path[192];

	if (!g_yuv_stats_pending) {
		return;
	}
	if (p_video_frame == NULL || p_video_frame->phy_addr[0] == 0) {
		printf("YUV diagnostic: frame or Y-plane address is invalid\n");
		g_yuv_stats_pending = 0;
		return;
	}

	width = p_video_frame->dim.w;
	height = p_video_frame->dim.h;
	stride = p_video_frame->loff[0];
	plane_height = p_video_frame->ph[0] != 0 ?
		p_video_frame->ph[0] : height;
	printf("YUV diagnostic frame: blk=0x%llX, pa=0x%llX, "
	       "fmt=0x%08X, dim=%ux%u, loff=%u, ph=%u\n",
	       (unsigned long long)p_video_frame->blk,
	       (unsigned long long)p_video_frame->phy_addr[0],
	       p_video_frame->pxlfmt, width, height, stride, plane_height);
	if (width == 0 || height == 0 || plane_height < height || stride < width) {
		printf("YUV stats invalid Y plane: %ux%u, stride=%u, ph=%u\n",
		       width, height, stride, plane_height);
		g_yuv_stats_pending = 0;
		return;
	}

	blk_pa = p_video_frame->blk != 0 ?
		hd_common_mem_blk2pa(p_video_frame->blk) : 0;
	if (blk_pa != 0 && p_video_frame->phy_addr[0] >= blk_pa) {
		map_pa = blk_pa;
		data_offset = (UINT32)(p_video_frame->phy_addr[0] - blk_pa);
	} else {
		map_pa = p_video_frame->phy_addr[0];
		data_offset = 0;
	}

	map_size = data_offset + stride * plane_height;
	map_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE,
		map_pa, map_size);
	if (map_va == 0) {
		printf("YUV stats mmap error\n");
		g_yuv_stats_pending = 0;
		return;
	}

	y_buffer = (unsigned char *)malloc((size_t)width * height);
	if (y_buffer == NULL) {
		printf("YUV diagnostic buffer allocation failed; statistics only\n");
	}
	hd_common_mem_flush_cache((void *)map_va, map_size);
	y_va = map_va + data_offset;
	for (y = 0; y < height; y++) {
		const UINT8 *row = (const UINT8 *)(y_va + y * stride);
		if (y_buffer != NULL) {
			memcpy(y_buffer + (size_t)y * width, row, width);
		}

		for (x = 0; x < width; x++) {
			UINT8 y_value = row[x];

			if (y_value < min_value) min_value = y_value;
			if (y_value > max_value) max_value = y_value;
			sum += y_value;
			histogram[y_value]++;
		}
	}
	pixel_count = (UINT64)width * height;
	p1 = yuv_histogram_percentile(histogram, pixel_count, 1U);
	p50 = yuv_histogram_percentile(histogram, pixel_count, 50U);
	p99 = yuv_histogram_percentile(histogram, pixel_count, 99U);
	for (value = 0; value < 256U; value++) {
		if (histogram[value] != 0) {
			unique_count++;
		}
		if (value <= 16U) {
			limited_black_count += histogram[value];
		}
		if (value >= 235U) {
			limited_white_count += histogram[value];
		}
	}
	printf("Y plane stats: min=%u, max=%u, mean=%.4f, pixels=%llu\n",
	       min_value, max_value,
	       (double)sum / (double)pixel_count,
	       (unsigned long long)pixel_count);
	printf("Y plane distribution: P1=%u, P50=%u, P99=%u, unique=%u\n",
	       p1, p50, p99, unique_count);
	printf("Y plane clipping: zero=%llu (%.4f%%), full255=%llu (%.4f%%)\n",
	       (unsigned long long)histogram[0],
	       100.0 * (double)histogram[0] / (double)pixel_count,
	       (unsigned long long)histogram[255],
	       100.0 * (double)histogram[255] / (double)pixel_count);
	printf("Y limited-range risk: Y<=16=%llu (%.4f%%), "
	       "Y>=235=%llu (%.4f%%)\n",
	       (unsigned long long)limited_black_count,
	       100.0 * (double)limited_black_count / (double)pixel_count,
	       (unsigned long long)limited_white_count,
	       100.0 * (double)limited_white_count / (double)pixel_count);

	hd_common_mem_munmap((void *)map_va, map_size);
	if (y_buffer != NULL) {
		snprintf(file_path, sizeof(file_path),
			 DISPLAY_DIAG_DIR "/display_diag_%04u_videoproc_y8_%ux%u.raw",
			 g_yuv_diag_id, width, height);
		save_y8_diagnostic_buffer(y_buffer,
			(size_t)width * height, file_path);
		free(y_buffer);
	}
	g_yuv_stats_pending = 0;
}
static int snapshot_get_next_id(UINT32 *id)
{
    if (!id || g_snapshot_count==UINT_MAX) return -1;
    *id=g_snapshot_count++; return 0;
}

static int display_diag_get_next_id(UINT32 *p_diag_id)
{
	if (p_diag_id == NULL) {
		return -1;
	}

#if defined(__LINUX)
	{
		DIR *dir;
		struct dirent *entry;
		UINT32 max_diag_id = 0;
		int diag_found = 0;
		const size_t prefix_len = sizeof(DISPLAY_DIAG_PREFIX) - 1U;

		dir = opendir(DISPLAY_DIAG_DIR);
		if (dir == NULL) {
			printf("display diagnostic scan %s fail\n",
			       DISPLAY_DIAG_DIR);
			return -1;
		}

		while ((entry = readdir(dir)) != NULL) {
			char *number_end;
			unsigned long long existing_id;

			if (strncmp(entry->d_name, DISPLAY_DIAG_PREFIX,
				    prefix_len) != 0) {
				continue;
			}

			errno = 0;
			existing_id = strtoull(entry->d_name + prefix_len,
					       &number_end, 10);
			if (errno == ERANGE ||
			    number_end == entry->d_name + prefix_len ||
			    *number_end != '_' || existing_id > UINT_MAX) {
				continue;
			}
			if (!diag_found || existing_id > max_diag_id) {
				max_diag_id = (UINT32)existing_id;
				diag_found = 1;
			}
		}
		closedir(dir);

		if (diag_found && max_diag_id == UINT_MAX) {
			printf("display diagnostic sequence is exhausted\n");
			return -1;
		}
		if (diag_found && g_display_diag_count <= max_diag_id) {
			g_display_diag_count = max_diag_id + 1U;
			printf("display diagnostic sequence continues at %u\n",
			       g_display_diag_count);
		}
	}
#endif

	if (g_display_diag_count == UINT_MAX) {
		printf("display diagnostic sequence is exhausted\n");
		return -1;
	}
	*p_diag_id = g_display_diag_count++;
	return 0;
}
static const char *raw_stage_name(int stage)
{
    static const char *names[]={"original","corrected","agc","dns"};
    return stage>=0 && stage<4 ? names[stage] : "unknown";
}
static int snapshot_write_job(UINT32 id,int final_is_input,int has_agc,int has_dns)
{
    unsigned char *buffers[]={g_snapshot_writer.input_buffer,g_snapshot_writer.corrected_buffer,
        g_snapshot_writer.agc_output_buffer,g_snapshot_writer.dns_buffer};
    const int available[]={1,1,has_agc,has_dns};
    const char *tags[]={"input","corrected","agc_output","post_denoise"};
    (void)final_is_input;
    for (int stage=0;stage<4;++stage) {
        if (!(g_snapshot_writer.stage_mask & (1U<<stage)) || !available[stage]) continue;
        char filename[128];
        snprintf(filename,sizeof(filename),"snapshot_%04u_%s_raw16_%ux%u.raw",id,tags[stage],RAW_ACTIVE_W,RAW_ACTIVE_H);
        int allow_retry = g_snapshot_writer.request_id != 0;
        for (;;) {
            int result = virtual_com_raw(g_snapshot_writer.request_id,g_snapshot_writer.capture_id,
                g_snapshot_writer.link_session,"snapshot",raw_stage_name(stage),filename,id,
                g_snapshot_writer.timestamp_us,buffers[stage],SNAPSHOT_FRAME_BYTES,
                RAW_ACTIVE_W,RAW_ACTIVE_H,allow_retry);
            if (!result) break;
            if (result != VCOM_RAW_RETRY || !allow_retry) return -1;

            pthread_mutex_lock(&g_snapshot_writer.lock);
            int exiting = g_snapshot_writer.exit_requested;
            pthread_mutex_unlock(&g_snapshot_writer.lock);
            if (exiting) return -1;

            allow_retry = 0;
            printf("RAW snapshot: resending %s after PC CRC failure\n",filename);
        }
    }
    return 0;
}

static void raw_recording_stop_locked(const char *reason)
{
	if (g_raw_recording.active) {
		g_raw_recording.active = 0;
		g_raw_recording.reason = reason;
        g_raw_recording.event_pending=1;
        pthread_cond_signal(&g_snapshot_writer.cond);
		printf("RAW recording stopped: %s; saved=%llu, skipped=%llu%s\n",
			reason, g_raw_recording.saved, g_raw_recording.skipped,
			g_raw_recording.job ? "; finishing current file" : "");
	}
}

/* Finish before reporting completion so a new capture or file upload can start. */
static void raw_recording_restore_bpr_locked(void)
{
	if (!g_raw_recording.bpr_capture || g_raw_recording.active)
		return;
	if (g_raw_recording.bpr_restore && bpr_set_isp_enabled(1, NULL) != 0)
		g_raw_recording.reason = "Could not restore ISP DPC after BPR capture";
	g_raw_recording.bpr_capture = 0;
	g_raw_recording.bpr_restore = 0;
}

static void raw_recording_check_limit_locked(void)
{
	if (g_raw_recording.active && g_raw_recording.saved >= g_raw_recording.target_frames)
		raw_recording_stop_locked("requested image count reached");
}

static int raw_recording_transfer_pending(void)
{
	int pending;
	pthread_mutex_lock(&g_snapshot_writer.lock);
	pending = g_raw_recording.job;
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	return pending;
}


/* VCAP owner only, before releasing any source buffer. No disk I/O here. */
static void raw_recording_queue(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *input,
	HD_VIDEO_FRAME *corrected, HD_VIDEO_FRAME *agc, HD_VIDEO_FRAME *dns)
{
	HD_VIDEO_FRAME *selected;
	pthread_mutex_lock(&g_snapshot_writer.lock);
	raw_recording_check_limit_locked();
	if (!g_raw_recording.active) goto done;
	if (g_raw_recording.bpr_capture) {
		if (gpio_shutter_get_state() != GPIO_SHUTTER_OPEN) {
			raw_recording_stop_locked("Shutter closed during BPR capture");
			goto done;
		}
		if (g_raw_recording.bpr_discard_frames) {
			g_raw_recording.bpr_discard_frames--;
			goto done;
		}
		if (liveview_get_time_ms() < g_raw_recording.bpr_ready_ms)
			goto done;
	}
	if (g_snapshot_writer.busy) {
		g_raw_recording.skipped++;
		goto done;
	}
	selected = g_raw_recording.type == 0 ? input :
		(g_raw_recording.type == 1 ? corrected :
            (g_raw_recording.type == 2 ? agc : dns));
	if (selected == NULL) {
		if (g_raw_recording.type == 2)
			raw_recording_stop_locked("AGC Output RAW unavailable during recording");
		else if (g_raw_recording.type == 3)
			raw_recording_stop_locked("Post Denoise RAW unavailable during recording");
		else
			raw_recording_stop_locked("selected RAW output unavailable");
		goto done;
	}
	g_snapshot_writer.busy = 1;
	if (copy_active_raw_frame(stream, selected, g_snapshot_writer.input_buffer,
				SNAPSHOT_FRAME_BYTES) != 0) {
		g_snapshot_writer.busy = 0;
		raw_recording_stop_locked("RAW copy failed");
		goto done;
	}
	raw_recording_check_limit_locked();
	if (!g_raw_recording.active) {
		g_snapshot_writer.busy = 0;
		goto done;
	}
	snprintf(g_raw_recording.path, sizeof(g_raw_recording.path),
		"frame_%06llu_t%llums_%s_raw16_%ux%u.raw",
		g_raw_recording.sequence++,
		(unsigned long long)(liveview_get_time_ms() - g_raw_recording.started_ms),
		g_raw_recording.type == 0 ? "original" :
			(g_raw_recording.type == 1 ? "corrected" :
                (g_raw_recording.type == 2 ? "agc_output" : "post_denoise")),
		RAW_ACTIVE_W, RAW_ACTIVE_H);
	g_raw_recording.timestamp_us=selected->timestamp;
	g_raw_recording.job = 1;
	g_snapshot_writer.pending = 1;
	pthread_cond_signal(&g_snapshot_writer.cond);
done:
	pthread_mutex_unlock(&g_snapshot_writer.lock);
}
static void record_event_json(char *out,size_t size)
{
    snprintf(out,size,"{\"event\":\"recording\",\"active\":%s,\"saved\":%llu,\"skipped\":%llu,\"target\":%llu,\"session_id\":%u,\"link_session\":%u,\"reason\":\"%s\"}",
        g_raw_recording.active?"true":"false",g_raw_recording.saved,g_raw_recording.skipped,
        g_raw_recording.target_frames,g_raw_recording.capture_id,g_raw_recording.link_session,g_raw_recording.reason?g_raw_recording.reason:"");
}
static const char *raw_recording_transfer_error(int result)
{
    switch (result) {
        case VCOM_RAW_LINK_LOST: return "Virtual COM connection lost";
        case VCOM_RAW_USB_WRITE_FAILED: return "USB CDC write failed";
        case VCOM_RAW_ACK_TIMEOUT: return "PC save acknowledgement timed out";
        case VCOM_RAW_PC_REJECTED: return "PC rejected the RAW transfer";
        default: return "RAW transfer failed";
    }
}

/* The snapshot writer owns the image buffer until both attempts have finished. */
static int raw_recording_send(uint32_t request_id)
{
    int allow_retry = 1;
    for (;;) {
        int result = virtual_com_raw(request_id,g_raw_recording.capture_id,g_raw_recording.link_session,
            "recording",raw_stage_name(g_raw_recording.type),g_raw_recording.path,
            g_raw_recording.sequence-1U,g_raw_recording.timestamp_us,g_snapshot_writer.input_buffer,
            SNAPSHOT_FRAME_BYTES,RAW_ACTIVE_W,RAW_ACTIVE_H,allow_retry);
        if (result != VCOM_RAW_RETRY) return result;

        pthread_mutex_lock(&g_snapshot_writer.lock);
        int active = g_raw_recording.active && !g_snapshot_writer.exit_requested;
        pthread_mutex_unlock(&g_snapshot_writer.lock);
        if (!active) return result;

        allow_retry = 0;
        printf("RAW recording: resending frame %llu after PC retry request\n",
            g_raw_recording.sequence-1U);
    }
}

static void *snapshot_writer_thread(void *arg)
{
    (void)arg;
    for (;;) {
        UINT32 id,request_id;
        int final_is_input,has_agc,has_dns,recording,ret;
        char event[384];
        pthread_mutex_lock(&g_snapshot_writer.lock);
        while (!g_snapshot_writer.pending && !g_raw_recording.event_pending && !g_snapshot_writer.exit_requested)
            pthread_cond_wait(&g_snapshot_writer.cond,&g_snapshot_writer.lock);
        if (!g_snapshot_writer.pending) {
            if (g_raw_recording.event_pending) {
                raw_recording_restore_bpr_locked();
                record_event_json(event,sizeof(event)); request_id=g_raw_recording.request_id;
                g_raw_recording.event_pending=0;
                pthread_mutex_unlock(&g_snapshot_writer.lock);
                virtual_com_event(request_id,event); continue;
            }
            pthread_mutex_unlock(&g_snapshot_writer.lock); break;
        }
        recording=g_raw_recording.job; id=g_snapshot_writer.snapshot_id;
        request_id=recording?g_raw_recording.request_id:g_snapshot_writer.request_id;
        final_is_input=g_snapshot_writer.final_is_input;
        has_agc=g_snapshot_writer.has_agc_output; has_dns=g_snapshot_writer.has_dns;
        g_snapshot_writer.pending=0;
        pthread_mutex_unlock(&g_snapshot_writer.lock);
        if (recording) ret=raw_recording_send(request_id);
        else ret=snapshot_write_job(id,final_is_input,has_agc,has_dns);
        pthread_mutex_lock(&g_snapshot_writer.lock);
        if (recording) {
            g_raw_recording.job=0;
            if (!ret) ++g_raw_recording.saved;
            else if (ret != VCOM_RAW_RETRY) {
                const char *reason = raw_recording_transfer_error(ret);
                raw_recording_stop_locked(reason);
                /* The in-flight frame can fail after a Stop request. */
                g_raw_recording.reason = reason;
            }
            raw_recording_check_limit_locked();
            raw_recording_restore_bpr_locked();
            record_event_json(event,sizeof(event)); g_raw_recording.event_pending=0;
        } else snprintf(event,sizeof(event),"{\"event\":\"snapshot_complete\",\"ok\":%s,\"session_id\":%u,\"link_session\":%u}",
            ret?"false":"true",g_snapshot_writer.capture_id,g_snapshot_writer.link_session);
        g_snapshot_writer.busy=0;
        pthread_cond_broadcast(&g_snapshot_writer.cond);
        pthread_mutex_unlock(&g_snapshot_writer.lock);
        virtual_com_event(request_id,event);
    }
    return NULL;
}

static int snapshot_writer_start(void)
{
	int ret;

	if (g_snapshot_writer.thread_created) {
		return 0;
	}

	g_snapshot_writer.input_buffer =
		(unsigned char *)malloc(SNAPSHOT_FRAME_BYTES);
	g_snapshot_writer.corrected_buffer =
		(unsigned char *)malloc(SNAPSHOT_FRAME_BYTES);
	g_snapshot_writer.agc_output_buffer =
		(unsigned char *)malloc(SNAPSHOT_FRAME_BYTES);
	g_snapshot_writer.dns_buffer = (unsigned char *)malloc(SNAPSHOT_FRAME_BYTES);
	if (g_snapshot_writer.input_buffer == NULL ||
	    g_snapshot_writer.corrected_buffer == NULL ||
	    g_snapshot_writer.agc_output_buffer == NULL ||
        g_snapshot_writer.dns_buffer == NULL) {
		printf("allocate snapshot writer buffers fail\n");
		free(g_snapshot_writer.dns_buffer);
		free(g_snapshot_writer.agc_output_buffer);
		free(g_snapshot_writer.corrected_buffer);
		free(g_snapshot_writer.input_buffer);
		g_snapshot_writer.dns_buffer = NULL;
		g_snapshot_writer.agc_output_buffer = NULL;
		g_snapshot_writer.corrected_buffer = NULL;
		g_snapshot_writer.input_buffer = NULL;
		return -1;
	}

	g_snapshot_writer.exit_requested = 0;
	g_snapshot_writer.pending = 0;
	g_snapshot_writer.busy = 0;
	g_snapshot_writer.has_agc_output = 0;
	g_snapshot_writer.has_dns = 0;
	ret = pthread_create(&g_snapshot_writer.thread_id, NULL,
			     snapshot_writer_thread, NULL);
	if (ret != 0) {
		printf("create snapshot_writer_thread failed=%d\n", ret);
		free(g_snapshot_writer.dns_buffer);
		free(g_snapshot_writer.agc_output_buffer);
		free(g_snapshot_writer.corrected_buffer);
		free(g_snapshot_writer.input_buffer);
		g_snapshot_writer.dns_buffer = NULL;
		g_snapshot_writer.agc_output_buffer = NULL;
		g_snapshot_writer.corrected_buffer = NULL;
		g_snapshot_writer.input_buffer = NULL;
		return -1;
	}
	g_snapshot_writer.thread_created = 1;
	printf("Snapshot Virtual COM sender ready\n");
	return 0;
}

static void snapshot_writer_stop(void)
{
	int was_busy;

	if (!g_snapshot_writer.thread_created) {
		return;
	}

	pthread_mutex_lock(&g_snapshot_writer.lock);
	was_busy = g_snapshot_writer.busy;
	g_snapshot_writer.exit_requested = 1;
	pthread_cond_signal(&g_snapshot_writer.cond);
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	if (was_busy) {
		printf("Waiting for RAW transfer to finish or cancel...\n");
	}
	pthread_join(g_snapshot_writer.thread_id, NULL);

	pthread_mutex_lock(&g_snapshot_writer.lock);
	g_snapshot_writer.thread_created = 0;
	g_snapshot_writer.exit_requested = 0;
	g_snapshot_writer.pending = 0;
	g_snapshot_writer.busy = 0;
	g_snapshot_writer.has_agc_output = 0;
	g_snapshot_writer.has_dns = 0;
	pthread_mutex_unlock(&g_snapshot_writer.lock);

	free(g_snapshot_writer.dns_buffer);
	free(g_snapshot_writer.agc_output_buffer);
	free(g_snapshot_writer.corrected_buffer);
	free(g_snapshot_writer.input_buffer);
	g_snapshot_writer.dns_buffer = NULL;
	g_snapshot_writer.agc_output_buffer = NULL;
	g_snapshot_writer.corrected_buffer = NULL;
	g_snapshot_writer.input_buffer = NULL;
}


static void snapshot_writer_cancel_request(void)
{
    char event[256];
    snprintf(event,sizeof(event),"{\"event\":\"snapshot_complete\",\"ok\":false,\"session_id\":%u,\"link_session\":%u,\"error\":\"snapshot_copy_failed_or_stage_unavailable\"}",g_snapshot_writer.capture_id,g_snapshot_writer.link_session);
    virtual_com_event(g_snapshot_writer.request_id,event);
	pthread_mutex_lock(&g_snapshot_writer.lock);
	if (!g_snapshot_writer.pending) {
		g_snapshot_writer.busy = 0;
	}
	pthread_mutex_unlock(&g_snapshot_writer.lock);
}

static int queue_pipeline_snapshot(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *p_input_frame,
	HD_VIDEO_FRAME *p_final_frame, int final_is_input,
	HD_VIDEO_FRAME *p_agc_output_frame, int has_agc_output, HD_VIDEO_FRAME *p_dns_frame)
{
	UINT32 snapshot_id;

    if ((g_snapshot_writer.stage_mask==4U && !has_agc_output) ||
        (g_snapshot_writer.stage_mask==8U && !p_dns_frame)) {
        snapshot_writer_cancel_request(); return -1;
    }
	if (snapshot_get_next_id(&snapshot_id) != 0) {
		snapshot_writer_cancel_request();
		return -1;
	}
	if ((g_snapshot_writer.stage_mask&1U) && copy_active_raw_frame(stream, p_input_frame,
				  g_snapshot_writer.input_buffer,
				  SNAPSHOT_FRAME_BYTES) != 0) {
		printf("snapshot input frame copy fail\n");
		snapshot_writer_cancel_request();
		return -1;
	}
	if ((g_snapshot_writer.stage_mask&2U) && copy_active_raw_frame(stream, p_final_frame,
				  g_snapshot_writer.corrected_buffer,
				  SNAPSHOT_FRAME_BYTES) != 0) {
		printf("snapshot corrected frame copy fail\n");
		snapshot_writer_cancel_request();
		return -1;
	}
    if ((g_snapshot_writer.stage_mask&8U) && p_dns_frame && copy_active_raw_frame(stream, p_dns_frame,
            g_snapshot_writer.dns_buffer, SNAPSHOT_FRAME_BYTES) != 0) {
        printf("snapshot DNS frame copy fail\n");
        snapshot_writer_cancel_request();
        return -1;
    }

	if ((g_snapshot_writer.stage_mask&4U) && has_agc_output &&
	    copy_active_raw_frame(stream, p_agc_output_frame,
				  g_snapshot_writer.agc_output_buffer,
				  SNAPSHOT_FRAME_BYTES) != 0) {
		printf("snapshot AGC output frame copy fail\n");
		snapshot_writer_cancel_request();
		return -1;
	}

	pthread_mutex_lock(&g_snapshot_writer.lock);
	if (!g_snapshot_writer.thread_created ||
	    g_snapshot_writer.exit_requested) {
		g_snapshot_writer.busy = 0;
		pthread_mutex_unlock(&g_snapshot_writer.lock);
		printf("snapshot writer stopped before queue\n");
		return -1;
	}
	g_snapshot_writer.snapshot_id = snapshot_id;
    g_snapshot_writer.timestamp_us=p_input_frame->timestamp;
	g_snapshot_writer.final_is_input = final_is_input;
	g_snapshot_writer.has_agc_output = has_agc_output ? 1 : 0;
	g_snapshot_writer.has_dns = p_dns_frame != NULL;
	g_snapshot_writer.pending = 1;
	pthread_cond_signal(&g_snapshot_writer.cond);
	pthread_mutex_unlock(&g_snapshot_writer.lock);

	printf("Snapshot %04u copied; Virtual COM transfer queued, AGC output=%s\n",
	       snapshot_id, has_agc_output ? "yes" : "no");
	return 0;
}

static int copy_videoframe_raw(HD_VIDEO_FRAME *p_video_frame, UINTPTR dst_va, UINT32 dst_size)
{
	UINTPTR blk_pa;
	UINTPTR map_va;
	UINTPTR src_va;
	UINT32 stride;
	UINT32 plane_height;
	UINT32 map_size;
	UINT32 row_bytes = RAW_SIZE_W * sizeof(UINT16);
	UINT32 required_size = row_bytes * RAW_SIZE_H;
	UINT32 y;

	if (p_video_frame == NULL || p_video_frame->blk == 0 ||
	    dst_va == 0 || dst_size < required_size) {
		printf("copy full raw invalid argument\n");
		return -1;
	}
	stride = p_video_frame->loff[0];
	if (stride < p_video_frame->dim.w * sizeof(UINT16)) {
		stride *= sizeof(UINT16);
	}
	if (stride < row_bytes) {
		printf("copy full raw invalid line offset: %u\n", stride);
		return -1;
	}

	blk_pa = hd_common_mem_blk2pa(p_video_frame->blk);
	if (blk_pa == 0 || p_video_frame->phy_addr[0] < blk_pa) {
		printf("copy raw blk2pa error !!\r\n\r\n");
		return -1;
	}

	plane_height = p_video_frame->ph[0] != 0 ?
		p_video_frame->ph[0] : p_video_frame->dim.h;
	if (plane_height < RAW_SIZE_H) {
		printf("copy full raw plane is too short: %u\n", plane_height);
		return -1;
	}
	map_size = (UINT32)(p_video_frame->phy_addr[0] - blk_pa) +
		stride * plane_height;
	map_va = (UINTPTR)hd_common_mem_mmap(
		HD_COMMON_MEM_MEM_TYPE_CACHE, blk_pa, map_size);
	if (map_va == 0) {
		printf("copy raw mmap error !!\r\n\r\n");
		return -1;
	}

	hd_common_mem_flush_cache((void *)map_va, map_size);
	src_va = map_va + (p_video_frame->phy_addr[0] - blk_pa);
	for (y = 0; y < RAW_SIZE_H; y++) {
		memcpy((void *)(dst_va + y * row_bytes),
		       (void *)(src_va + y * stride), row_bytes);
	}
	hd_common_mem_munmap((void *)map_va, map_size);

	return 0;
}

static int liveview_update_ffc_table_from_average(VIDEO_LIVEVIEW *p_stream,
						   UINT32 lineoffset)
{
	UINT32 blk_size;

	if (p_stream->thermal_ffc_out_va == 0 || lineoffset == 0) {
		printf("FFC average buffer is invalid\n");
		return -1;
	}

	blk_size = VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT);
	hd_common_mem_flush_cache((void *)p_stream->thermal_ffc_out_va, blk_size);

	return ffc_update_table_from_raw(p_stream->thermal_ffc_out_va,
					lineoffset,
					RAW_ACTIVE_X,
					RAW_ACTIVE_Y,
					RAW_ACTIVE_W,
					RAW_ACTIVE_H);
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
	    p_stream->thermal_ffc_out_pa == 0 ||
	    p_stream->thermal_ffc_out_va == 0 ||
	    p_stream->thermal_ffc_zero_pa == 0 ||			// Tim FFC
	    p_stream->thermal_ffc_zero_va == 0 ||
	    p_stream->thermal_ffc_b_plus_pa == 0 ||
	    p_stream->thermal_ffc_b_minus_pa == 0 ||
		p_stream->thermal_ffc_interval_pa == 0 ||
	    p_stream->thermal_ffc_sum_pa == 0 ||
	    p_stream->thermal_ffc_sum_va == 0 ||
	    p_stream->thermal_ffc_sum_blk == 0) {
		printf("Run FFC test buffer is invalid\n");
		return -1;
	}

	/*
	 * The four-frame average ends in thermal_ffc_out.  Use the idle
	 * accumulation buffer as a separate GFX output so input and output do
	 * not alias during this diagnostic pass.
	 */
	memset((void *)p_stream->thermal_ffc_sum_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_ffc_sum_va,
				  blk_size);

	average_frame.phy_addr[0] = p_stream->thermal_ffc_out_pa;
	average_frame.blk = p_stream->thermal_ffc_out_blk;
	average_frame.loff[0] = lineoffset;
	average_frame.dim.w = RAW_SIZE_W;
	average_frame.dim.h = RAW_SIZE_H;
	average_frame.ph[0] = RAW_SIZE_H;

	ret = ffc_apply(&average_frame,
			&output_frame,
			p_stream->thermal_ffc_b_plus_pa,
			p_stream->thermal_ffc_b_minus_pa,
			p_stream->thermal_ffc_interval_pa,
			p_stream->thermal_ffc_sum_pa,
			p_stream->thermal_ffc_sum_blk,
			RAW_SIZE_W,
			RAW_SIZE_H);
	if (ret != HD_OK) {
		printf("Run FFC test GFX apply fail=%d\n", ret);
		return -1;
	}

	/* Follow the SDK GFX sample pattern before CPU reads a GFX output VA. */
	hd_common_mem_flush_cache((void *)p_stream->thermal_ffc_sum_va,
				  blk_size);

	return ffc_compare_gfx_samples(
		p_stream->thermal_ffc_out_va,
		// p_stream->thermal_ffc_k_frame_va,
		p_stream->thermal_ffc_sum_va,
		lineoffset,
		RAW_ACTIVE_X,
		RAW_ACTIVE_Y,
		RAW_ACTIVE_W,
		RAW_ACTIVE_H,
		FFC_TEST_SAMPLE_COUNT);
}

static HD_RESULT init_thermal_frame(VIDEO_LIVEVIEW *p_stream)
{
	UINT32 i;
	UINT32 blk_size = VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT);
	size_t histogram_bins;

	// init TDC output frame
	p_stream->thermal_tdc_out_blk = hd_common_mem_get_block(
		HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_tdc_out_blk == 0) {
		printf("get TDC output block fail\n");
		return HD_ERR_NG;
	}

	p_stream->thermal_tdc_out_pa =
		hd_common_mem_blk2pa(p_stream->thermal_tdc_out_blk);
	if (p_stream->thermal_tdc_out_pa == 0) {
		printf("blk2pa TDC output block fail\n");
		return HD_ERR_NG;
	}

	p_stream->thermal_tdc_out_va = (UINTPTR)hd_common_mem_mmap(
		HD_COMMON_MEM_MEM_TYPE_CACHE,
		p_stream->thermal_tdc_out_pa, blk_size);
	if (p_stream->thermal_tdc_out_va == 0) {
		printf("mmap TDC output block fail\n");
		return HD_ERR_NG;
	}
	memset((void *)p_stream->thermal_tdc_out_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_tdc_out_va,
				  blk_size);

	//init k frame
	p_stream->thermal_k_frame_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0); // Get block from mem pool
	if (p_stream->thermal_k_frame_blk == 0) {
		printf("get block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_k_frame_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_k_frame_pa = hd_common_mem_blk2pa(p_stream->thermal_k_frame_blk); // Get physical addr
	if (p_stream->thermal_k_frame_pa == 0) {
		printf("blk2pa fail, thermal_k_frame_pa = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_k_frame_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_k_frame_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_k_frame_pa, blk_size); // Get virtual addr
	if (p_stream->thermal_k_frame_va == 0) {
		printf("Error: mmap pa fail !\r\n");
		return HD_ERR_NG;
	}

	//temporarily set to K=1.0 in Q8 format
	for (i = 0; i < blk_size; i += 4) {
		*(UINT32 *)(p_stream->thermal_k_frame_va + i) =
			(NUC_GAIN_ONE << 16) | NUC_GAIN_ONE;
	}
	hd_common_mem_flush_cache((void *)p_stream->thermal_k_frame_va, blk_size);

	//init b frame
	p_stream->thermal_b_frame_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_b_frame_blk == 0) {
		printf("get b block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_b_frame_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_b_frame_pa = hd_common_mem_blk2pa(p_stream->thermal_b_frame_blk);
	if (p_stream->thermal_b_frame_pa == 0) {
		printf("blk2pa fail, thermal_b_frame_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_b_frame_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_b_frame_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_b_frame_pa, blk_size);
	if (p_stream->thermal_b_frame_va == 0) {
		printf("Error: mmap b pa fail !\r\n");
		return HD_ERR_NG;
	}

	memset((void *)p_stream->thermal_b_frame_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_b_frame_va, blk_size);

	//init b plus frame
	p_stream->thermal_b_plus_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_b_plus_blk == 0) {
		printf("get b block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_b_plus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_b_plus_pa = hd_common_mem_blk2pa(p_stream->thermal_b_plus_blk);
	if (p_stream->thermal_b_plus_pa == 0) {
		printf("blk2pa fail, thermal_b_plus_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_b_plus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_b_plus_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_b_plus_pa, blk_size);
	if (p_stream->thermal_b_plus_va == 0) {
		printf("Error: mmap b pa fail !\r\n");
		return HD_ERR_NG;
	}

	memset((void *)p_stream->thermal_b_plus_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_b_plus_va, blk_size);

	//init b minus frame
	p_stream->thermal_b_minus_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_b_minus_blk == 0) {
		printf("get b minus block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_b_minus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_b_minus_pa = hd_common_mem_blk2pa(p_stream->thermal_b_minus_blk);
	if (p_stream->thermal_b_minus_pa == 0) {
		printf("blk2pa fail, thermal_b_minus_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_b_minus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_b_minus_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_b_minus_pa, blk_size);
	if (p_stream->thermal_b_minus_va == 0) {
		printf("Error: mmap b minus pa fail !\r\n");
		return HD_ERR_NG;
	}

	memset((void *)p_stream->thermal_b_minus_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_b_minus_va, blk_size);

	//init nuc minus
	p_stream->thermal_nuc_minus_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_nuc_minus_blk == 0) {
		printf("get nuc minus block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_nuc_minus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_nuc_minus_pa = hd_common_mem_blk2pa(p_stream->thermal_nuc_minus_blk);
	if (p_stream->thermal_nuc_minus_pa == 0) {
		printf("blk2pa fail, thermal_nuc_minus_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_nuc_minus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_nuc_minus_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_nuc_minus_pa, blk_size);
	if (p_stream->thermal_nuc_minus_va == 0) {
		printf("Error: mmap nuc minus pa fail !\r\n");
		return HD_ERR_NG;
	}

	memset((void *)p_stream->thermal_nuc_minus_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_nuc_minus_va, blk_size);

	//init nuc plus
	p_stream->thermal_nuc_plus_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_nuc_plus_blk == 0) {
		printf("get nuc plus block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_nuc_plus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_nuc_plus_pa = hd_common_mem_blk2pa(p_stream->thermal_nuc_plus_blk);
	if (p_stream->thermal_nuc_plus_pa == 0) {
		printf("blk2pa fail, thermal_nuc_plus_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_nuc_plus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_nuc_plus_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_nuc_plus_pa, blk_size);
	if (p_stream->thermal_nuc_plus_va == 0) {
		printf("Error: mmap nuc plus pa fail !\r\n");
		return HD_ERR_NG;
	}

	memset((void *)p_stream->thermal_nuc_plus_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_nuc_plus_va, blk_size);

	//init nuc out frame
	p_stream->thermal_nuc_out_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0); // Get block from mem pool
	if (p_stream->thermal_nuc_out_blk == 0) {
		printf("get out block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_nuc_out_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_nuc_out_pa = hd_common_mem_blk2pa(p_stream->thermal_nuc_out_blk); // Get physical addr
	if (p_stream->thermal_nuc_out_pa == 0) {
		printf("blk2pa fail, thermal_nuc_out_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_nuc_out_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_nuc_out_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_nuc_out_pa, blk_size); // Get virtual addr
	if (p_stream->thermal_nuc_out_va == 0) {
		printf("Error: mmap out pa fail !\r\n");
		return HD_ERR_NG;
	}
	hd_common_mem_flush_cache((void *)p_stream->thermal_nuc_out_va, blk_size);

	//init mul16 frame
	p_stream->thermal_mul16_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0); // Get block from mem pool
	if (p_stream->thermal_mul16_blk == 0) {
		printf("get mul16 block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_mul16_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_mul16_pa = hd_common_mem_blk2pa(p_stream->thermal_mul16_blk); // Get physical addr
	if (p_stream->thermal_mul16_pa == 0) {
		printf("blk2pa fail, thermal_mul16_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_mul16_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_mul16_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_mul16_pa, blk_size); // Get virtual addr
	if (p_stream->thermal_mul16_va == 0) {
		printf("Error: mmap mul16 pa fail !\r\n");
		return HD_ERR_NG;
	}

	memset((void *)p_stream->thermal_mul16_va, 16, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_mul16_va, blk_size);

	/* RAWALL reads only these final buffers; earlier scratch remains worker-owned. */
	for (i = 0; i < RAW_INPUT_SLOT_COUNT; ++i) {
		RAW_INPUT_SLOT *slot = &p_stream->raw_input_slots[i];
		slot->blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
		if (slot->blk == 0 || slot->blk == HD_COMMON_MEM_VB_INVALID_BLK) {
			slot->blk = 0;
			printf("get RAWALL input slot %u failed\n", i);
			return HD_ERR_NG;
		}
		slot->pa = hd_common_mem_blk2pa(slot->blk);
		if (slot->pa == 0) return HD_ERR_NG;
		slot->va = (UINTPTR)hd_common_mem_mmap(
			HD_COMMON_MEM_MEM_TYPE_CACHE, slot->pa, blk_size);
		if (slot->va == 0 || slot->va == (UINTPTR)-1) {
			slot->va = 0;
			return HD_ERR_NG;
		}
		memset((void *)slot->va, 0, blk_size);
		HD_RESULT cache_ret = hd_common_mem_flush_cache((void *)slot->va, blk_size);
		if (cache_ret != HD_OK) return cache_ret;
	}

	//init ffc b minus frame
	p_stream->thermal_ffc_b_minus_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_ffc_b_minus_blk == 0) {
		printf("get ffc b minus block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_ffc_b_minus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_b_minus_pa = hd_common_mem_blk2pa(p_stream->thermal_ffc_b_minus_blk);
	if (p_stream->thermal_ffc_b_minus_pa == 0) {
		printf("blk2pa fail, thermal_ffc_b_minus_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_ffc_b_minus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_b_minus_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_ffc_b_minus_pa, blk_size);
	if (p_stream->thermal_ffc_b_minus_va == 0) {
		printf("Error: mmap ffc b minus pa fail !\r\n");
		return HD_ERR_NG;
	}

	memset((void *)p_stream->thermal_ffc_b_minus_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_ffc_b_minus_va, blk_size);

	//init ffc b plus frame
	p_stream->thermal_ffc_b_plus_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_ffc_b_plus_blk == 0) {
		printf("get ffc b plus block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_ffc_b_plus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_b_plus_pa = hd_common_mem_blk2pa(p_stream->thermal_ffc_b_plus_blk);
	if (p_stream->thermal_ffc_b_plus_pa == 0) {
		printf("blk2pa fail, thermal_ffc_b_plus_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_ffc_b_plus_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_b_plus_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_ffc_b_plus_pa, blk_size);
	if (p_stream->thermal_ffc_b_plus_va == 0) {
		printf("Error: mmap ffc b plus pa fail !\r\n");
		return HD_ERR_NG;
	}

	memset((void *)p_stream->thermal_ffc_b_plus_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_ffc_b_plus_va, blk_size);

	//init ffc interval frame
	p_stream->thermal_ffc_interval_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_ffc_interval_blk == 0) {
		printf("get ffc interval block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_ffc_interval_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_interval_pa = hd_common_mem_blk2pa(p_stream->thermal_ffc_interval_blk);
	if (p_stream->thermal_ffc_interval_pa == 0) {
		printf("blk2pa fail, thermal_ffc_interval_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_ffc_interval_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_interval_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_ffc_interval_pa, blk_size);
	if (p_stream->thermal_ffc_interval_va == 0) {
		printf("Error: mmap ffc interval pa fail !\r\n");
		return HD_ERR_NG;
	}

	memset((void *)p_stream->thermal_ffc_interval_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_ffc_interval_va, blk_size);

	//init ffc out frame
	p_stream->thermal_ffc_out_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_ffc_out_blk == 0) {
		printf("get ffc out block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_ffc_out_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_out_pa = hd_common_mem_blk2pa(p_stream->thermal_ffc_out_blk);
	if (p_stream->thermal_ffc_out_pa == 0) {
		printf("blk2pa fail, thermal_ffc_out_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_ffc_out_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_out_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_ffc_out_pa, blk_size);
	if (p_stream->thermal_ffc_out_va == 0) {
		printf("Error: mmap ffc out pa fail !\r\n");
		return HD_ERR_NG;
	}
	memset((void *)p_stream->thermal_ffc_out_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_ffc_out_va, blk_size);

	//init ffc accumulation frame
	p_stream->thermal_ffc_sum_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_ffc_sum_blk == 0) {
		printf("get ffc sum block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_ffc_sum_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_sum_pa = hd_common_mem_blk2pa(p_stream->thermal_ffc_sum_blk);
	if (p_stream->thermal_ffc_sum_pa == 0) {
		printf("blk2pa fail, thermal_ffc_sum_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_ffc_sum_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_sum_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_ffc_sum_pa, blk_size);
	if (p_stream->thermal_ffc_sum_va == 0) {
		printf("Error: mmap ffc sum pa fail !\r\n");
		return HD_ERR_NG;
	}
	memset((void *)p_stream->thermal_ffc_sum_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_ffc_sum_va, blk_size);

	// init ffc zero frame	// Tim FFC
	p_stream->thermal_ffc_zero_blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_ffc_zero_blk == 0) {
		printf("get ffc zero block fail (0x%" PRIu64 ")\r\n", (uint64_t)p_stream->thermal_ffc_zero_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_zero_pa = hd_common_mem_blk2pa(p_stream->thermal_ffc_zero_blk);
	if (p_stream->thermal_ffc_zero_pa == 0) {
		printf("blk2pa fail, thermal_ffc_zero_blk = 0x%" PRIu64 "\r\n", (uint64_t)p_stream->thermal_ffc_zero_blk);
		return HD_ERR_NG;
	}

	p_stream->thermal_ffc_zero_va = (UINTPTR)hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, p_stream->thermal_ffc_zero_pa, blk_size);
	if (p_stream->thermal_ffc_zero_va == 0) {
		printf("Error: mmap ffc zero pa fail !\r\n");
		return HD_ERR_NG;
	}
	memset((void *)p_stream->thermal_ffc_zero_va, 0, blk_size);
	hd_common_mem_flush_cache((void *)p_stream->thermal_ffc_zero_va, blk_size);

	// init shared CPU AGC output frame
	p_stream->thermal_agc_histogram_p1_p99_out_blk =
		hd_common_mem_get_block(
			HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_agc_histogram_p1_p99_out_blk == 0) {
		printf("get shared CPU AGC output block fail\n");
		return HD_ERR_NG;
	}

	p_stream->thermal_agc_histogram_p1_p99_out_pa =
		hd_common_mem_blk2pa(
			p_stream->thermal_agc_histogram_p1_p99_out_blk);
	if (p_stream->thermal_agc_histogram_p1_p99_out_pa == 0) {
		printf("blk2pa shared CPU AGC output block fail\n");
		return HD_ERR_NG;
	}

	p_stream->thermal_agc_histogram_p1_p99_out_va =
		(UINTPTR)hd_common_mem_mmap(
			HD_COMMON_MEM_MEM_TYPE_CACHE,
			p_stream->thermal_agc_histogram_p1_p99_out_pa,
			blk_size);
	if (p_stream->thermal_agc_histogram_p1_p99_out_va == 0) {
		printf("mmap shared CPU AGC output block fail\n");
		return HD_ERR_NG;
	}
	memset((void *)p_stream->thermal_agc_histogram_p1_p99_out_va,
	       0, blk_size);
	hd_common_mem_flush_cache(
		(void *)p_stream->thermal_agc_histogram_p1_p99_out_va,
		blk_size);

	// init RAW denoise output frame
	p_stream->thermal_dns_out_blk =
		hd_common_mem_get_block(
			HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (p_stream->thermal_dns_out_blk == 0) {
		printf("get RAW denoise output block fail\n");
		return HD_ERR_NG;
	}

	p_stream->thermal_dns_out_pa =
		hd_common_mem_blk2pa(
			p_stream->thermal_dns_out_blk);
	if (p_stream->thermal_dns_out_pa == 0) {
		printf("blk2pa RAW denoise output block fail\n");
		return HD_ERR_NG;
	}

	p_stream->thermal_dns_out_va =
		(UINTPTR)hd_common_mem_mmap(
			HD_COMMON_MEM_MEM_TYPE_CACHE,
			p_stream->thermal_dns_out_pa,
			blk_size);
	if (p_stream->thermal_dns_out_va == 0) {
		printf("mmap RAW denoise output block fail\n");
		return HD_ERR_NG;
	}
	memset((void *)p_stream->thermal_dns_out_va,
	       0, blk_size);
	hd_common_mem_flush_cache(
		(void *)p_stream->thermal_dns_out_va,
		blk_size);

	histogram_bins = agc_histogram_p1_p99_workspace_bins();
	p_stream->agc_histogram_p1_p99_workspace =
		(uint32_t *)calloc(histogram_bins, sizeof(uint32_t));
	if (p_stream->agc_histogram_p1_p99_workspace == NULL) {
		printf("allocate Histogram P1/P99 AGC workspace fail, bins=%zu\n",
		       histogram_bins);
		return HD_ERR_NG;
	}
	agc_histogram_p1_p99_state_reset(
		&p_stream->agc_histogram_p1_p99_state);
    p_stream->agc_weighted_workspace = calloc(1, sizeof(*p_stream->agc_weighted_workspace));
    if (!p_stream->agc_weighted_workspace) return HD_ERR_NG;
    p_stream->weighted_frames = p_stream->weighted_errors = 0;
    p_stream->weighted_history_generation = __atomic_load_n(&g_weighted_history_generation, __ATOMIC_RELAXED);
	return HD_OK;
}
static HD_RESULT release_thermal_frame_buffer(UINTPTR *p_va,
	HD_COMMON_MEM_VB_BLK *p_blk, UINT32 blk_size, const char *name)
{
	HD_RESULT ret = HD_OK;

	if (*p_va != 0) {
		ret = hd_common_mem_munmap((void *)*p_va, blk_size);
		if (ret != HD_OK) {
			printf("munmap %s error=%d\n", name, ret);
            return ret;
		}
		*p_va = 0;
	}

	if (*p_blk != 0) {
		HD_RESULT release_ret = hd_common_mem_release_block(*p_blk);
		if (release_ret != HD_OK) {
			printf("release %s block error=%d\n", name, release_ret);
			return release_ret;
		}
		*p_blk = 0;
	}

	return ret;
}

static HD_RESULT exit_thermal_frame(VIDEO_LIVEVIEW *p_stream)
{
	HD_RESULT ret = HD_OK;
	HD_RESULT release_ret;
	UINT32 blk_size = VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT);

	for (UINT32 i = 0; i < RAW_INPUT_SLOT_COUNT; ++i) {
		if (p_stream->raw_input_slots[i].pending) {
			printf("RAWALL input still pending; retain thermal buffers\n");
			return HD_ERR_NG;
		}
	}
	ret = raw_cpu_unmap(p_stream);
	if (ret != HD_OK) return ret;

    ffc_bind_runtime(0, 0, 0); /* Worker stopped; release optional shading tables. */

#define RELEASE_THERMAL_BUFFER(va, blk, name) \
	do { \
		release_ret = release_thermal_frame_buffer(&(va), &(blk), blk_size, (name)); \
		if (release_ret != HD_OK) return release_ret; \
	} while (0)

	RELEASE_THERMAL_BUFFER(p_stream->thermal_k_frame_va,
		p_stream->thermal_k_frame_blk, "NUC K");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_b_frame_va,
		p_stream->thermal_b_frame_blk, "NUC B");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_nuc_minus_va,
		p_stream->thermal_nuc_minus_blk, "NUC minus");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_nuc_plus_va,
		p_stream->thermal_nuc_plus_blk, "NUC plus");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_tdc_out_va,
		p_stream->thermal_tdc_out_blk, "TDC output");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_b_plus_va,
		p_stream->thermal_b_plus_blk, "NUC B PLUS");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_b_minus_va,
		p_stream->thermal_b_minus_blk, "NUC B MINUS");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_nuc_out_va,
		p_stream->thermal_nuc_out_blk, "NUC output");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_mul16_va,
		p_stream->thermal_mul16_blk, "MUL16 output");
	for (UINT32 i = 0; i < RAW_INPUT_SLOT_COUNT; ++i) {
		RELEASE_THERMAL_BUFFER(p_stream->raw_input_slots[i].va,
			p_stream->raw_input_slots[i].blk, "RAWALL input");
		p_stream->raw_input_slots[i].pa = 0;
	}
	RELEASE_THERMAL_BUFFER(p_stream->thermal_ffc_b_plus_va,
		p_stream->thermal_ffc_b_plus_blk, "FFC B plus");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_ffc_b_minus_va,
		p_stream->thermal_ffc_b_minus_blk, "FFC B minus");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_ffc_interval_va,
		p_stream->thermal_ffc_interval_blk, "FFC interval");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_ffc_out_va,
		p_stream->thermal_ffc_out_blk, "FFC output");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_ffc_sum_va,
		p_stream->thermal_ffc_sum_blk, "FFC sum");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_ffc_zero_va,		// Tim FFC
		p_stream->thermal_ffc_zero_blk, "FFC zero");
	RELEASE_THERMAL_BUFFER(p_stream->thermal_agc_histogram_p1_p99_out_va,
		p_stream->thermal_agc_histogram_p1_p99_out_blk,
		"shared CPU AGC output");

    RELEASE_THERMAL_BUFFER(p_stream->thermal_dns_out_va,
        p_stream->thermal_dns_out_blk, "RAW denoise output");
    p_stream->thermal_dns_out_pa = 0;
    raw_temporal_denoise_destroy(&p_stream->raw_temporal);
#undef RELEASE_THERMAL_BUFFER

	p_stream->thermal_k_frame_pa = 0;
	p_stream->thermal_b_frame_pa = 0;
	p_stream->thermal_nuc_minus_pa = 0;
	p_stream->thermal_nuc_plus_pa = 0;
	p_stream->thermal_tdc_out_pa = 0;
	p_stream->thermal_b_plus_pa = 0;
	p_stream->thermal_b_minus_pa = 0;
	p_stream->thermal_nuc_out_pa = 0;
	p_stream->thermal_mul16_pa = 0;
	p_stream->thermal_ffc_b_plus_pa = 0;
	p_stream->thermal_ffc_b_minus_pa = 0;
	p_stream->thermal_ffc_out_pa = 0;
	p_stream->thermal_ffc_sum_pa = 0;
	p_stream->thermal_ffc_zero_pa = 0;					// Tim FFC
	p_stream->thermal_agc_histogram_p1_p99_out_pa = 0;
	agc_weighted_workspace_release(p_stream->agc_weighted_workspace);
	free(p_stream->agc_weighted_workspace);
	p_stream->agc_weighted_workspace = NULL;
	free(p_stream->agc_histogram_p1_p99_workspace);
	p_stream->agc_histogram_p1_p99_workspace = NULL;
	p_stream->agc_histogram_p1_p99_frame_count = 0;
	p_stream->agc_histogram_p1_p99_error_count = 0;
	agc_histogram_p1_p99_state_reset(
		&p_stream->agc_histogram_p1_p99_state);

	return ret;
}

static void skip_vcap_frame(VIDEO_LIVEVIEW *p_stream0, UINT32 skip_cnt)
{
	UINT32 i;
	HD_VIDEO_FRAME vcap_video_frame = {0};
	HD_RESULT ret = HD_OK;

	for (i = 0; i < skip_cnt && p_stream0->cap_exit == 0;) {
		ret = liveview_cap_pull(p_stream0, &vcap_video_frame, 100);
		if (ret != HD_OK) {
			if (ret != HD_ERR_UNDERRUN) {
				printf("skip_vcap_frame vcap pull error=%d !!\r\n\r\n", ret);
			}
			continue;
		}
		ret = liveview_cap_release(p_stream0, &vcap_video_frame);
		if (ret != HD_OK) {
			printf("skip_vcap_frame cap_release error=%d !!\r\n\r\n", ret);
		}
		i++;
	}
}

static HD_RESULT init_module(void)
{
	HD_RESULT ret;
	if ((ret = hd_videocap_init()) != HD_OK)
		return ret;
	if ((ret = hd_videoproc_init()) != HD_OK) {
		hd_videocap_uninit();
		return ret;
	}
	if ((ret = video_output_module_init()) != HD_OK) {
		hd_videoproc_uninit();
		hd_videocap_uninit();
		return ret;
	}
	if ((ret = hd_gfx_init()) != HD_OK) {
		video_output_module_uninit();
		hd_videoproc_uninit();
		hd_videocap_uninit();
		return ret;
	}
	return HD_OK;
}

static HD_RESULT open_module(VIDEO_LIVEVIEW *p_stream, HD_DIM* p_proc_max_dim)
{
	HD_RESULT ret;
	// set videocap config
	ret = set_cap_cfg(&p_stream->cap_ctrl);
	if (ret != HD_OK) {
		printf("set cap-cfg fail=%d\n", ret);
		return ret;
	}
	// set videoproc config
	ret = set_proc_cfg(&p_stream->proc_ctrl, p_proc_max_dim, HD_VIDEOPROC_0_CTRL);
	if (ret != HD_OK) {
		printf("set proc-cfg fail=%d\n", ret);
		return ret;
	}
	if ((ret = hd_videocap_open(HD_VIDEOCAP_IN(g_thermal_pipeline_id, 0), HD_VIDEOCAP_OUT(g_thermal_pipeline_id, 0), &p_stream->cap_path)) != HD_OK)
		return ret;
	if ((ret = hd_videoproc_open(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_0, &p_stream->proc_path)) != HD_OK)
		return ret;

	ret = video_output_open(&p_stream->video_output, g_output_mode,
		VIDEO_OUTPUT_WIDTH, VIDEO_OUTPUT_HEIGHT, g_fps,
		RTSP_OUTPUT_BITRATE_BPS, g_thermal_pipeline_id);
	if (ret != HD_OK)
		return ret;

	return HD_OK;
}

static HD_RESULT close_module(VIDEO_LIVEVIEW *p_stream)
{
	HD_RESULT ret = HD_OK;
	HD_RESULT close_ret;

#define CLOSE_PATH(path, close_fn, name) \
	do { \
		if ((path) != 0) { \
			close_ret = close_fn(path); \
			if (close_ret != HD_OK) { \
				printf("close %s fail=%d\n", (name), close_ret); \
				if (ret == HD_OK) ret = close_ret; \
			} \
			if (close_ret == HD_OK) (path) = 0; \
		} \
	} while (0)

	close_ret = video_output_close(&p_stream->video_output);
	if (close_ret != HD_OK) return close_ret;
	CLOSE_PATH(p_stream->cap_path, hd_videocap_close, "videocap");
	CLOSE_PATH(p_stream->proc_path, hd_videoproc_close, "videoproc");
#undef CLOSE_PATH

	return ret;
}

static HD_RESULT exit_module(void)
{
	HD_RESULT ret = HD_OK;
	HD_RESULT uninit_ret;

#define UNINIT_MODULE(uninit_fn, name) \
	do { \
		uninit_ret = uninit_fn(); \
		if (uninit_ret != HD_OK) { \
			printf("uninit %s fail=%d\n", (name), uninit_ret); \
			if (ret == HD_OK) ret = uninit_ret; \
		} \
	} while (0)

	UNINIT_MODULE(hd_gfx_uninit, "gfx");
	UNINIT_MODULE(video_output_module_uninit, "videoenc");
	UNINIT_MODULE(hd_videoproc_uninit, "videoproc");
	UNINIT_MODULE(hd_videocap_uninit, "videocap");

#undef UNINIT_MODULE

	return ret;
}

/* Runtime RAW pipeline helpers. */
static void liveview_update_temperature_tables_if_needed(
	UINT64 *tdc_next_update_ms)
{
	UINT64 now_ms = liveview_get_time_ms();

	/*
	 * Keep active corrections fixed during manual BPR/NUC calibration.
	 * Postpone new requests until one full interval after calibration.
	 */
	pthread_mutex_lock(&g_manual_calibration_lock);
	if (g_manual_calibration_active || tdc_poll_update(now_ms >= *tdc_next_update_ms)) {
		*tdc_next_update_ms =
			now_ms + (UINT64)tdc_get_interval_sec() * 1000U;
	}
	pthread_mutex_unlock(&g_manual_calibration_lock);
}

/* Call under g_manual_calibration_lock, before consuming/publishing FFC. */
static void liveview_sync_ffc_upstream(void)
{
	/* Manual calibration replaces its tables outside this mutex while the
	 * worker bypasses corrections. Read the epoch only after it completes. */
	if (g_manual_calibration_active) return;
	ffc_set_upstream_state(nuc_is_enabled(), tdc_is_active(),
		nuc_correction_generation(), tdc_correction_generation(),
		__atomic_load_n(&g_correction_calibration_generation, __ATOMIC_RELAXED));
}

static int liveview_ffc_needs_refresh(void)
{
	int pending;
	pthread_mutex_lock(&g_manual_calibration_lock);
	liveview_sync_ffc_upstream();
	pending = ffc_is_enabled() && ffc_refresh_is_required();
	pthread_mutex_unlock(&g_manual_calibration_lock);
	return pending;
}

/* Caller holds correction lock so both sets use the same NUC/TDC tables. */
static int liveview_capture_ffc_average(VIDEO_LIVEVIEW *stream,
    int test_mode, UINT16 *packed_average, LIVEVIEW_FFC_RAW_CAPTURE *capture)
{
    const size_t pixels = (size_t)RAW_ACTIVE_W * RAW_ACTIVE_H;
    const UINT32 frames = packed_average ? 32U : FFC_AVERAGE_FRAME_COUNT;
    UINT32 *sum = calloc(pixels, sizeof(*sum));
    UINT16 *sample = malloc(pixels * sizeof(*sample));
    UINT32 frame;
    int result = -1;
    if (!sum || !sample) goto done;
    liveview_sync_ffc_upstream();
    for (frame = 0; frame < frames && !stream->cap_exit; ++frame) {
        HD_VIDEO_FRAME captured = {0}, tdc_frame = {0}, nuc_frame = {0};
        HD_VIDEO_FRAME *current = &captured;
        HD_RESULT status = liveview_cap_pull(stream, &captured, 1000);
        if (status != HD_OK) {
            printf("FFC calibration capture failed: frame=%u error=%d\n", frame + 1U, status);
            goto done;
        }
        if (tdc_is_active()) {
            status = tdc_apply(current, &tdc_frame, stream->thermal_tdc_out_pa,
                stream->thermal_tdc_out_blk, RAW_SIZE_W, RAW_SIZE_H);
            if (status == HD_OK) current = &tdc_frame;
        }
        if (status == HD_OK && nuc_is_enabled()) {
            status = nuc_apply(current, &nuc_frame, stream->thermal_k_frame_pa,
                stream->thermal_b_plus_pa, stream->thermal_b_minus_pa,
                stream->thermal_nuc_minus_pa, stream->thermal_nuc_plus_pa,
                stream->thermal_nuc_out_pa, stream->thermal_nuc_out_blk,
                RAW_SIZE_W, RAW_SIZE_H);
            if (status == HD_OK) current = &nuc_frame;
        }
        /* No FFC, DNS or AGC may affect either calibration set. */
        if (status == HD_OK && copy_active_raw_frame(stream, current,
                (unsigned char *)sample, (UINT32)(pixels * sizeof(*sample))) != 0)
            status = HD_ERR_NG;
        if (status == HD_OK && capture) {
            size_t bytes = capture->frame_bytes;
            unsigned char *original = capture->frames + 2U * frame * bytes;
            if (current == &captured) memcpy(original, sample, bytes);
            else if (copy_active_raw_frame(stream, &captured, original, (UINT32)bytes) != 0)
                status = HD_ERR_NG;
            if (status == HD_OK) memcpy(original + bytes, sample, bytes);
            capture->timestamp_us[frame] = captured.timestamp;
        }
        HD_RESULT released = liveview_cap_release(stream, &captured);
        if (status != HD_OK || released != HD_OK) goto done;
        for (size_t i = 0; i < pixels; ++i) sum[i] += sample[i];
        if (capture) ++capture->count;
    }
    if (frame != frames || stream->cap_exit) goto done;
    for (size_t i = 0; i < pixels; ++i)
        sample[i] = (UINT16)((sum[i] + (packed_average ? frames / 2U : 0U)) / frames);
    if (packed_average) {
        memcpy(packed_average, sample, pixels * sizeof(*sample));
    } else {
        /* Keep the existing GFX diagnostic input separate from its output. */
        memcpy((void *)stream->thermal_ffc_out_va, sample, pixels * sizeof(*sample));
        hd_common_mem_flush_cache((void *)stream->thermal_ffc_out_va,
            (UINT32)(pixels * sizeof(*sample)));
        ffc_set_shading_input_mode(nuc_is_enabled(), tdc_is_active(), 0);
        if (liveview_update_ffc_table_from_average(stream, RAW_SIZE_W * sizeof(UINT16)) != 0)
            goto done;
        if (test_mode && liveview_run_ffc_gfx_test(stream, RAW_SIZE_W * sizeof(UINT16)) != 0)
            goto done;
    }
    result = 0;
done:
    free(sample);
    free(sum);
    return result;
}

static int liveview_shading_discard_frames(VIDEO_LIVEVIEW *stream)
{
	UINT32 i;
	HD_VIDEO_FRAME frame = {0};
	HD_RESULT ret;
	for (i = 0; i < 64U && !stream->cap_exit; ++i) {
		ret = liveview_cap_pull(stream, &frame, 0);
		if (ret == HD_ERR_UNDERRUN) break;
		if (ret != HD_OK || liveview_cap_release(stream, &frame) != HD_OK) return -1;
	}
	if (i == 64U || stream->cap_exit) return -1;
	for (i = 0; i < 4U && !stream->cap_exit; ++i) {
		ret = liveview_cap_pull(stream, &frame, 1000);
		if (ret != HD_OK || liveview_cap_release(stream, &frame) != HD_OK) return -1;
	}
	return stream->cap_exit ? -1 : 0;
}

static int liveview_run_shading_calibration(VIDEO_LIVEVIEW *stream,
	UINT64 *tdc_next)
{
	UINT16 *open_raw = NULL, *shutter_raw = NULL;
	size_t bytes = (size_t)RAW_ACTIVE_W * RAW_ACTIVE_H * sizeof(UINT16);
	int result = -1;
	int shutter_touched = 0;

	pthread_mutex_lock(&g_shutter_calibration_lock);
	/* Refresh once, before taking exclusive ownership of correction tables. */
	liveview_update_temperature_tables_if_needed(tdc_next);
	pthread_mutex_lock(&g_manual_calibration_lock);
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
	open_raw = malloc(bytes);
	shutter_raw = malloc(bytes);
	if (!open_raw || !shutter_raw) goto done;
	/* Update once, then keep exactly the same upstream tables for both sets. */
	if (!nuc_is_enabled()) goto done;
	shutter_touched = 1;
	if (gpio_shutter_open() != 0) goto done;
	liveview_sleep_ms(g_shutter_close_wait_ms);
	if (liveview_shading_discard_frames(stream) != 0) goto done;
	printf("Shading: capture uniform blackbody, 32 frames (NUC on, FFC bypassed)\n");
	if (liveview_capture_ffc_average(stream, 0, open_raw, NULL) != 0)
		goto done;
	if (gpio_shutter_close() != 0) goto done;
	liveview_sleep_ms(g_shutter_close_wait_ms);
	if (liveview_shading_discard_frames(stream) != 0) goto done;
	printf("Shading: capture closed shutter, 32 frames (same NUC/TDC)\n");
	if (liveview_capture_ffc_average(stream, 0, shutter_raw, NULL) != 0)
		goto done;
	/* Reopen successfully before publishing a new calibration. */
	if (gpio_shutter_open() != 0) goto done;
	shutter_touched = 0;
	liveview_sleep_ms(g_shutter_close_wait_ms);
	if (liveview_shading_discard_frames(stream) != 0) goto done;
	if (stream->cap_exit || ffc_shading_calibrate(open_raw, shutter_raw,
	        tdc_is_active()) != 0) goto done;
	/* Establish a fresh base from the SAME shutter set; compensation is merged
	 * by FFC, with unity K, on every later startup/manual/periodic update. */
	ffc_set_shading_input_mode(nuc_is_enabled(), tdc_is_active(),
	    0);
	if (ffc_update_table_from_raw((UINTPTR)shutter_raw, RAW_ACTIVE_W * sizeof(UINT16),
	        0, 0, RAW_ACTIVE_W, RAW_ACTIVE_H) != 0) goto done;
	if (stream->agc_weighted_workspace)
		agc_weighted_state_reset(stream->agc_weighted_workspace);
	printf("Shading calibration complete. Enable ffc_shading_enable in Shutter / FFC setting.\n");
	result = 0;
done:
    /* Includes parameter changes after a failed acquisition. */
    __atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
	if (shutter_touched) {
		if (gpio_shutter_open() != 0) result = -1;
		else {
			liveview_sleep_ms(g_shutter_close_wait_ms);
			if (liveview_shading_discard_frames(stream) != 0) result = -1;
		}
	}
	free(open_raw);
	free(shutter_raw);
	pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);
	return result;
}

static int liveview_run_shutter_calibration_cycle(
	VIDEO_LIVEVIEW *p_stream0,
	UINT64 *tdc_next_update_ms,
	int test_mode, int force_ffc, LIVEVIEW_FFC_RAW_CAPTURE *capture)
{
	int calibration_ok = 1;
	int shutter_result = 0;

	pthread_mutex_lock(&g_shutter_calibration_lock);
    liveview_update_temperature_tables_if_needed(tdc_next_update_ms);
	pthread_mutex_lock(&g_manual_calibration_lock);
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

	liveview_sleep_ms(g_shutter_close_wait_ms);
    if (liveview_shading_discard_frames(p_stream0) != 0) {
        printf("Shutter calibration failed to discard frames after closing\n");
        calibration_ok = 0;
    }

	if (calibration_ok && (test_mode || force_ffc || ffc_is_enabled())) {
		if (liveview_capture_ffc_average(p_stream0, test_mode, NULL, capture) != 0) {
			printf("Shutter calibration failed to update FFC table\n");
			calibration_ok = 0;
		}
	}

	if (gpio_shutter_open() != 0) {
		printf("Shutter calibration open shutter fail\n");
		shutter_result = -1;
	}

    if (shutter_result == 0) {
        if (capture) capture->shutter_reopened = 1;
        liveview_sleep_ms(g_shutter_close_wait_ms);
        if (liveview_shading_discard_frames(p_stream0) != 0) {
            printf("Shutter calibration failed to discard frames after reopening\n");
            calibration_ok = 0;
        }
    }
    pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);
	if (!calibration_ok) {
		return -1;
	}
	if (calibration_ok) __atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
	return shutter_result;
}

static void raw_cpu_output_frame(HD_VIDEO_FRAME *out, const HD_VIDEO_FRAME *in,
	HD_COMMON_MEM_VB_BLK blk, UINTPTR pa)
{
	*out = *in;
	out->phy_addr[0] = pa;
	out->blk = blk;
	out->loff[0] = RAW_SIZE_W * sizeof(uint16_t);
	out->ph[0] = RAW_SIZE_H;
}

static int liveview_apply_agc_histogram_p1_p99(
	VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *input, HD_VIDEO_FRAME *output,
	uint16_t *p1_result, uint16_t *p99_result)
{
	const UINT32 output_stride = RAW_SIZE_W * sizeof(uint16_t);
	RAW_CPU_READ read;

	if (!stream || !output || !stream->thermal_agc_histogram_p1_p99_out_pa ||
	    !stream->thermal_agc_histogram_p1_p99_out_va ||
	    !stream->thermal_agc_histogram_p1_p99_out_blk ||
	    !stream->agc_histogram_p1_p99_workspace ||
	    raw_cpu_read_open(stream, input, &read) != HD_OK)
		return AGC_HISTOGRAM_P1_P99_STATUS_INVALID_ARGUMENT;

	int status = agc_histogram_p1_p99_apply_u14(read.data, read.stride,
		(uint16_t *)stream->thermal_agc_histogram_p1_p99_out_va, output_stride,
		RAW_SIZE_W, RAW_SIZE_H, stream->agc_histogram_p1_p99_workspace,
		agc_histogram_p1_p99_workspace_bins(), &stream->agc_histogram_p1_p99_state,
		p1_result, p99_result);
	if (raw_cpu_read_close(stream, &read) != HD_OK)
		return AGC_HISTOGRAM_P1_P99_STATUS_INVALID_ARGUMENT;
	if (status >= AGC_HISTOGRAM_P1_P99_STATUS_OK)
		raw_cpu_output_frame(output, input, stream->thermal_agc_histogram_p1_p99_out_blk,
			stream->thermal_agc_histogram_p1_p99_out_pa);
	return status;
}

static int liveview_apply_agc_weighted(
	VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *input, HD_VIDEO_FRAME *output)
{
	const UINT32 output_stride = RAW_SIZE_W * sizeof(uint16_t);
	RAW_CPU_READ read;
	AGC_WEIGHTED_PARAMS params;

	RAW_STAGE_BEGIN(weighted_read_start);
	if (!stream || !output || !stream->thermal_agc_histogram_p1_p99_out_pa ||
	    !stream->thermal_agc_histogram_p1_p99_out_va ||
	    !stream->thermal_agc_histogram_p1_p99_out_blk || !stream->agc_weighted_workspace ||
	    raw_cpu_read_open(stream, input, &read) != HD_OK)
		return AGC_HISTOGRAM_P1_P99_STATUS_INVALID_ARGUMENT;
	RAW_STAGE_RECORD(stream, weighted_read, weighted_read_start);

	agc_weighted_get_params(&params);
	unsigned generation = __atomic_load_n(&g_weighted_history_generation, __ATOMIC_RELAXED);
	if (generation != stream->weighted_history_generation) {
		agc_weighted_state_reset(stream->agc_weighted_workspace);
		stream->weighted_history_generation = generation;
	}
	RAW_STAGE_BEGIN(weighted_calc_start);
	int status = agc_weighted_apply_u12(read.data, read.stride,
		(uint16_t *)stream->thermal_agc_histogram_p1_p99_out_va, output_stride,
		RAW_SIZE_W, RAW_SIZE_H, stream->agc_weighted_workspace, &params);
	RAW_STAGE_RECORD(stream, weighted_calc, weighted_calc_start);
	if (raw_cpu_read_close(stream, &read) != HD_OK)
		return AGC_HISTOGRAM_P1_P99_STATUS_INVALID_ARGUMENT;
	if (status == 0)
		raw_cpu_output_frame(output, input, stream->thermal_agc_histogram_p1_p99_out_blk,
			stream->thermal_agc_histogram_p1_p99_out_pa);
	return status;
}

static int liveview_apply_raw_denoise(
	VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *input, HD_VIDEO_FRAME *output,
	const RAW_TEMPORAL_DENOISE_PARAMS *params)
{
	const UINT32 output_stride = RAW_SIZE_W * sizeof(uint16_t);
	RAW_CPU_READ read;

	if (!stream || !output || !stream->thermal_dns_out_pa ||
	    !stream->thermal_dns_out_va || !stream->thermal_dns_out_blk ||
	    raw_cpu_read_open(stream, input, &read) != HD_OK)
		return RAW_TEMPORAL_ERROR_LAYOUT;

	int status = raw_temporal_denoise_process_to(&stream->raw_temporal, read.data, read.stride,
		(uint16_t *)stream->thermal_dns_out_va, output_stride, RAW_SIZE_W, RAW_SIZE_H,
		input->timestamp ? input->timestamp : liveview_get_time_ms() * 1000ULL, params);
	if (raw_cpu_read_close(stream, &read) != HD_OK) return RAW_TEMPORAL_ERROR_LAYOUT;
	if (status > 0)
		raw_cpu_output_frame(output, input, stream->thermal_dns_out_blk, stream->thermal_dns_out_pa);
	return status;
}

/* Protected by g_raw_input_lock. Only the RAW worker prepares/submits slots.
 * Prepare N+1 while RAWALL reads N, then drain N immediately before pushing
 * N+1. At most one input is submitted, so no extra SDK queue depth is assumed. */
static int raw_input_pending_locked(const VIDEO_LIVEVIEW *stream)
{
    for (UINT32 i = 0; i < RAW_INPUT_SLOT_COUNT; ++i)
        if (stream->raw_input_slots[i].pending) return 1;
    return 0;
}

static HD_RESULT raw_input_prepare(VIDEO_LIVEVIEW *stream, UINT32 *index)
{
    HD_RESULT ret = HD_ERR_NG;
    pthread_mutex_lock(&g_raw_input_lock);
    if (!stream->cap_exit && !stream->raw_input_slots[stream->raw_input_next_slot].pending) {
        *index = stream->raw_input_next_slot;
        ret = HD_OK;
    }
    pthread_mutex_unlock(&g_raw_input_lock);
    return ret;
}

static HD_RESULT raw_input_begin(VIDEO_LIVEVIEW *stream, UINT32 index,
    const HD_VIDEO_FRAME *input)
{
    HD_RESULT ret = HD_ERR_NG;
    pthread_mutex_lock(&g_raw_input_lock);
    if (index < RAW_INPUT_SLOT_COUNT && !stream->cap_exit &&
        !raw_input_pending_locked(stream) && (input->timestamp || input->count)) {
        RAW_INPUT_SLOT *slot = &stream->raw_input_slots[index];
        slot->timestamp = input->timestamp;
        slot->count = input->count;
        slot->pending = 1;
        stream->raw_input_next_slot = (index + 1U) % RAW_INPUT_SLOT_COUNT;
        ret = HD_OK;
    }
    pthread_mutex_unlock(&g_raw_input_lock);
    return ret;
}

/* Only a rejected push may cancel a single slot before hardware completion. */
static void raw_input_cancel(VIDEO_LIVEVIEW *stream, UINT32 index)
{
    pthread_mutex_lock(&g_raw_input_lock);
    if (index < RAW_INPUT_SLOT_COUNT) stream->raw_input_slots[index].pending = 0;
    pthread_cond_broadcast(&g_raw_input_cond);
    pthread_mutex_unlock(&g_raw_input_lock);
}

/* Both workers joined and RAWALL stopped successfully before this is called. */
static void raw_input_reset_after_stop(VIDEO_LIVEVIEW *stream)
{
    pthread_mutex_lock(&g_raw_input_lock);
    for (UINT32 i = 0; i < RAW_INPUT_SLOT_COUNT; ++i)
        stream->raw_input_slots[i].pending = 0;
    stream->raw_input_next_slot = 0;
    pthread_cond_broadcast(&g_raw_input_cond);
    pthread_mutex_unlock(&g_raw_input_lock);
}

static void raw_input_complete(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *output)
{
    pthread_mutex_lock(&g_raw_input_lock);
    for (UINT32 i = 0; i < RAW_INPUT_SLOT_COUNT; ++i) {
        RAW_INPUT_SLOT *slot = &stream->raw_input_slots[i];
        if (slot->pending &&
            ((slot->timestamp && output->timestamp == slot->timestamp) ||
            (!slot->timestamp && slot->count && output->count == slot->count))) {
            slot->pending = 0;
            pthread_cond_broadcast(&g_raw_input_cond);
            break;
        }
    }
    pthread_mutex_unlock(&g_raw_input_lock);
}

static HD_RESULT raw_input_wait(VIDEO_LIVEVIEW *stream)
{
    struct timespec deadline;
    int wait_ret = 0, incomplete;
    if (clock_gettime(CLOCK_REALTIME, &deadline) != 0) return HD_ERR_NG;
    deadline.tv_nsec += 500000000L;
    if (deadline.tv_nsec >= 1000000000L) { deadline.tv_sec++; deadline.tv_nsec -= 1000000000L; }
    pthread_mutex_lock(&g_raw_input_lock);
    while (raw_input_pending_locked(stream) && !stream->cap_exit && wait_ret == 0)
        wait_ret = pthread_cond_timedwait(&g_raw_input_cond, &g_raw_input_lock, &deadline);
    incomplete = raw_input_pending_locked(stream);
    pthread_mutex_unlock(&g_raw_input_lock);
    return incomplete ? HD_ERR_NG : HD_OK;
}

static HD_RESULT raw_input_drain(VIDEO_LIVEVIEW *stream)
{
    HD_RESULT ret = raw_input_wait(stream);
    if (ret != HD_OK && !stream->cap_exit) {
        printf("RAWALL completion not confirmed; retaining RAW input buffers and stopping\n");
        liveview_request_fault_stop(stream, 0);
    }
    return ret;
}

/* Only the RAW worker changes active AGC and ISP tone state. */
static HD_RESULT liveview_apply_agc_request(VIDEO_LIVEVIEW *stream)
{
    int requested = agc_mode_take_request();
    AGC_MODE old_mode = agc_mode_get();
    IQT_TONE_PARAM target;
    if (requested < 0 || requested == (int)old_mode) return HD_OK;
    if ((requested == AGC_MODE_WEIGHTED_CPU && !stream->agc_weighted_workspace) ||
        (requested == AGC_MODE_HISTOGRAM_P1_P99_CPU && !stream->agc_histogram_p1_p99_workspace)) {
        printf("AGC switch unavailable: workspace missing\n");
        return HD_OK;
    }
    if (!g_agc_baseline_valid) {
        printf("AGC switch unavailable: baseline ISP tone was not captured\n");
        return HD_OK;
    }
    target = g_agc_baseline_tone;
    if (requested == AGC_MODE_HISTOGRAM_P1_P99_CPU || requested == AGC_MODE_WEIGHTED_CPU) target.tone.enable = 0;
    if (raw_input_drain(stream) != HD_OK || stream->cap_exit) return HD_ERR_NG;
    if (vendor_isp_set_iq(IQT_ITEM_TONE_PARAM, &target) != HD_OK) {
        printf("AGC switch failed: ISP tone update failed; runtime unchanged\n");
        return HD_OK;
    }
    agc_histogram_p1_p99_state_reset(
        &stream->agc_histogram_p1_p99_state);
    agc_weighted_state_reset(stream->agc_weighted_workspace);
    agc_mode_set((AGC_MODE)requested);
    printf("AGC applied: %s\n", agc_mode_name((AGC_MODE)requested));
    return HD_OK;
}

/* Drop the failed frame. Restore tone before publishing runtime AGC Off;
 * if restore fails, retain the CPU mode/tone pair and retry on the next frame. */
static void liveview_recover_agc_failure(VIDEO_LIVEVIEW *stream)
{
    agc_histogram_p1_p99_state_reset(&stream->agc_histogram_p1_p99_state);
    agc_weighted_state_reset(stream->agc_weighted_workspace);
    if (raw_input_drain(stream) != HD_OK || stream->cap_exit) return;
    if (!g_agc_baseline_valid ||
        vendor_isp_set_iq(IQT_ITEM_TONE_PARAM, &g_agc_baseline_tone) != HD_OK) {
        printf("AGC recovery: tone restore failed; drop frame and retry CPU AGC\n");
        return;
    }
    agc_mode_set(AGC_MODE_OFF);
    printf("AGC recovery: restored ISP tone, runtime AGC off; failed frame dropped (CFG unchanged)\n");
}

typedef struct {
	UINT64 next_us;
	UINT64 previous_us;
	UINT32 period_us;
	UINT32 runtime_skip_frames;
	UINT32 runtime_skip_remaining;
	int capture_clock;
} VCAP_RATE_LIMIT;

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

static int liveview_runtime_skip(VCAP_RATE_LIMIT *limit, int bypass_skip)
{
	if (bypass_skip || !limit->runtime_skip_remaining) return 0;
	--limit->runtime_skip_remaining;
	return 1;
}

static void liveview_process_live_frame(VIDEO_LIVEVIEW *p_stream0, int record_frame,
	VCAP_RATE_LIMIT *rate_limit)
{
	HD_VIDEO_FRAME vcap_video_frame = {0};
	HD_VIDEO_FRAME tdc_video_frame = {0};
	HD_VIDEO_FRAME nuc_video_frame = {0};
	HD_VIDEO_FRAME ffc_video_frame = {0};
	HD_VIDEO_FRAME dns_video_frame = {0};
	HD_VIDEO_FRAME *snapshot_dns_frame = NULL;
	HD_VIDEO_FRAME agc_histogram_p1_p99_video_frame = {0};
	HD_VIDEO_FRAME mul16_video_frame = {0};
	HD_VIDEO_FRAME *current_frame = &vcap_video_frame;
	HD_VIDEO_FRAME *snapshot_final_frame = NULL;
	HD_VIDEO_FRAME *snapshot_agc_output_frame = NULL;
	int current_frame_is_vcap = 1;
	int snapshot_requested = 0;
	int snapshot_final_is_input = 0;
	int snapshot_has_agc_output = 0;
	int raw_copy_handled = 0;
	int correction_lock_held = 0;
	int agc_status;
	uint16_t agc_p1 = 0;
	uint16_t agc_p99 = 0;
	UINT64 agc_start_ms;
	UINT64 agc_end_ms;
	UINT64 agc_elapsed_ms;
	HD_RESULT ret;
	HD_RESULT push_ret;
	UINT32 raw_slot_index;
	RAW_INPUT_SLOT *raw_slot;
	unsigned correction_epoch;

	RAW_STAGE_BEGIN(pull_start);
	ret = liveview_cap_pull(p_stream0, &vcap_video_frame, 100);
	RAW_STAGE_RECORD(p_stream0, pull_wait, pull_start);
	if (ret != HD_OK) {
		if (ret != HD_ERR_UNDERRUN) {
			printf("cap_pull error=%d !!\r\n\r\n", ret);
		}
		return;
	}
	RAW_STAGE_COUNT(p_stream0, pulled);
	RAW_STAGE_BEGIN(vcap_hold_start);
	if (liveview_apply_agc_request(p_stream0) != HD_OK) goto release_vcap_frame;
	if (raw_input_prepare(p_stream0, &raw_slot_index) != HD_OK) goto release_vcap_frame;
	raw_slot = &p_stream0->raw_input_slots[raw_slot_index];

	pthread_mutex_lock(&g_raw_copy_lock);
	if (g_raw_copy_pending && !g_raw_copy_done) {
		g_raw_copy_result = g_raw_copy_require_open && gpio_shutter_get_state() != GPIO_SHUTTER_OPEN
			? -1 : copy_videoframe_raw(&vcap_video_frame,
					    g_raw_copy_dst_va,
					    g_raw_copy_size);
		g_raw_copy_done = 1;
		pthread_cond_signal(&g_raw_copy_cond);
		raw_copy_handled = 1;
	}
	pthread_mutex_unlock(&g_raw_copy_lock);

	const UINT32 runtime_skip_frames = liveview_get_runtime_skip_frames();
	if (rate_limit->runtime_skip_frames != runtime_skip_frames) {
		rate_limit->runtime_skip_frames = runtime_skip_frames;
		rate_limit->runtime_skip_remaining = 0;
	}
	const int bypass_skip = raw_copy_handled ||
		((rate_limit->period_us || runtime_skip_frames) &&
		 (liveview_manual_calibration_busy() || liveview_bpr_capture_active()));
	if (liveview_vcap_rate_skip(rate_limit, &vcap_video_frame, bypass_skip)) {
		RAW_STAGE_COUNT(p_stream0, paced);
		goto release_vcap_frame;
	}
	/* Runtime skip counts only frames accepted by the FPS selector. */
	if (liveview_runtime_skip(rate_limit, bypass_skip)) {
		RAW_STAGE_COUNT(p_stream0, runtime_skipped);
		goto release_vcap_frame;
	}

	RAW_STAGE_BEGIN(pre_agc_start);
	/*
	 * A calibration callback first waits for any in-flight correction here,
	 * then marks manual calibration active. While active, keep pulling VCAP
	 * frames for calibration RAW requests but bypass TDC/NUC/FFC so none of
	 * them reads a table buffer that calibration may be replacing.
	 */
	pthread_mutex_lock(&g_manual_calibration_lock);
	correction_lock_held = 1;
	correction_epoch = __atomic_load_n(&g_correction_calibration_generation, __ATOMIC_RELAXED);

	/* Corrections: VCAP -> optional TDC -> optional NUC -> optional FFC. */
	if (!g_manual_calibration_active && tdc_is_active()) {
		ret = tdc_apply(current_frame,
				&tdc_video_frame,
				p_stream0->thermal_tdc_out_pa,
				p_stream0->thermal_tdc_out_blk,
				RAW_SIZE_W,
				RAW_SIZE_H);
		if (ret != HD_OK) {
			printf("TDC correction error=%d !!\r\n\r\n", ret);
			goto release_vcap_frame;
		}

		current_frame = &tdc_video_frame;
		current_frame_is_vcap = 0;
	}

	if (!g_manual_calibration_active && nuc_is_enabled()) {
		ret = nuc_apply(current_frame,
				&nuc_video_frame,
				p_stream0->thermal_k_frame_pa,
				p_stream0->thermal_b_plus_pa,
				p_stream0->thermal_b_minus_pa,
				p_stream0->thermal_nuc_minus_pa,
				p_stream0->thermal_nuc_plus_pa,
				p_stream0->thermal_nuc_out_pa,
				p_stream0->thermal_nuc_out_blk,
				RAW_SIZE_W,
				RAW_SIZE_H);
		if (ret != HD_OK) {
			printf("nuc correction error=%d !!\r\n\r\n", ret);
			goto release_vcap_frame;
		}

		current_frame = &nuc_video_frame;
		current_frame_is_vcap = 0;
	}

    liveview_sync_ffc_upstream();
    ffc_set_shading_input_mode(nuc_is_enabled(), tdc_is_active(), 0);
	if (!g_manual_calibration_active &&
	    ffc_is_enabled() && ffc_table_is_ready()) {
		ret = ffc_apply(current_frame,
				&ffc_video_frame,
				p_stream0->thermal_ffc_b_plus_pa,
				p_stream0->thermal_ffc_b_minus_pa,
				p_stream0->thermal_ffc_interval_pa,
				p_stream0->thermal_ffc_out_pa,
				p_stream0->thermal_ffc_out_blk,
				RAW_SIZE_W,
				RAW_SIZE_H);
		if (ret != HD_OK) {
			printf("ffc correction error=%d !!\r\n\r\n", ret);
			goto release_vcap_frame;
		}

		current_frame = &ffc_video_frame;
		current_frame_is_vcap = 0;
	}

    /* Corrected RAW remains pre-DNS; DNS always writes a separate frame. */
    snapshot_final_frame = current_frame;
    snapshot_final_is_input = current_frame_is_vcap;
    {
        RAW_TEMPORAL_DENOISE_PARAMS params;
        unsigned generation = __atomic_load_n(&g_weighted_history_generation, __ATOMIC_RELAXED);
        unsigned tag = (unsigned)tdc_is_active() |
            ((unsigned)nuc_is_enabled() << 1) |
            ((unsigned)(ffc_is_enabled() && ffc_table_is_ready()) << 2) |
            ((unsigned)bpr_is_enabled() << 3) |
            ((unsigned)g_manual_calibration_active << 4);
        raw_temporal_denoise_get_params(&params);
        if (generation != p_stream0->raw_history_generation ||
            tag != p_stream0->raw_correction_tag ||
            ffc_shading_generation() != p_stream0->raw_shading_generation ||
            ffc_table_generation() != p_stream0->raw_ffc_generation ||
            nuc_correction_generation() != p_stream0->raw_nuc_generation ||
            tdc_correction_generation() != p_stream0->raw_tdc_generation ||
            memcmp(&params, &p_stream0->raw_last_params, sizeof(params))) {
            raw_temporal_denoise_reset(&p_stream0->raw_temporal);
            agc_weighted_state_reset(p_stream0->agc_weighted_workspace);
            agc_histogram_p1_p99_state_reset(&p_stream0->agc_histogram_p1_p99_state);
            p_stream0->raw_history_generation = generation;
            p_stream0->raw_correction_tag = tag;
            p_stream0->raw_shading_generation = ffc_shading_generation();
            p_stream0->raw_ffc_generation = ffc_table_generation();
            p_stream0->raw_nuc_generation = nuc_correction_generation();
            p_stream0->raw_tdc_generation = tdc_correction_generation();
            p_stream0->raw_last_params = params;
        }
        if (raw_temporal_denoise_enabled(&params) && !g_manual_calibration_active) {
            int dns_status = liveview_apply_raw_denoise(p_stream0, current_frame,
                &dns_video_frame, &params);
            if (dns_status <= 0) {
                printf("RAW denoise failed=%d; dropping frame\n", dns_status);
                raw_temporal_denoise_reset(&p_stream0->raw_temporal);
                goto release_vcap_frame;
            }
            if (dns_status == 2) {
                agc_weighted_state_reset(p_stream0->agc_weighted_workspace);
                agc_histogram_p1_p99_state_reset(&p_stream0->agc_histogram_p1_p99_state);
            }
            current_frame = snapshot_dns_frame = &dns_video_frame;
            current_frame_is_vcap = 0;
        } else {
            raw_temporal_denoise_reset(&p_stream0->raw_temporal);
        }
    }
    pthread_mutex_unlock(&g_manual_calibration_lock);
    correction_lock_held = 0;
	RAW_STAGE_RECORD(p_stream0, pre_agc, pre_agc_start);

	const int weighted_enabled = agc_weighted_is_enabled();
	/* Weighted can read the independent corrected/denoised RAW after the
	 * capture lease is returned. Keep the original for pending RAW jobs. */
	if (weighted_enabled && !current_frame_is_vcap &&
	    p_stream0->video_output.mode == VIDEO_OUTPUT_MODE_UVC) {
		pthread_mutex_lock(&g_snapshot_writer.lock);
		int keep_original = __atomic_load_n(&p_stream0->cap_snap, __ATOMIC_ACQUIRE) ||
			(record_frame && g_raw_recording.active);
		pthread_mutex_unlock(&g_snapshot_writer.lock);
		if (!keep_original) {
			ret = liveview_cap_release(p_stream0, &vcap_video_frame);
			if (ret != HD_OK) return;
			RAW_STAGE_RECORD(p_stream0, vcap_hold, vcap_hold_start);
			RAW_STAGE_COUNT(p_stream0, early_release);
		}
	}

	/*
	 * Display enhancement runs after the correction snapshot point.  A
	 * pending request retains both the pre-AGC frame and, when available,
	 * the selected CPU AGC output before either one is submitted to VideoProc.
	 */
	if (agc_histogram_p1_p99_is_enabled()) {
		agc_start_ms = liveview_get_time_ms();
		agc_status = liveview_apply_agc_histogram_p1_p99(
			p_stream0,
			current_frame,
			&agc_histogram_p1_p99_video_frame,
			&agc_p1,
			&agc_p99);
		agc_end_ms = liveview_get_time_ms();
		agc_elapsed_ms = agc_end_ms >= agc_start_ms ?
			agc_end_ms - agc_start_ms : 0;

		if (agc_status >= AGC_HISTOGRAM_P1_P99_STATUS_OK) {
			p_stream0->agc_histogram_p1_p99_frame_count++;
			if (p_stream0->agc_histogram_p1_p99_frame_count == 1U) {
				printf("Histogram P1/P99 AGC (CPU): frame=%u, "
				       "P1=%u, P99=%u, AGC RAW12 output=0..4095, "
				       "%s, elapsed=%" PRIu64 " ms\n",
				       p_stream0->agc_histogram_p1_p99_frame_count,
				       (unsigned int)agc_p1,
				       (unsigned int)agc_p99,
				       agc_status == AGC_HISTOGRAM_P1_P99_STATUS_FLAT_RANGE ?
					"flat-range copy" : "linear stretch",
				       (uint64_t)agc_elapsed_ms);
			}

			current_frame = &agc_histogram_p1_p99_video_frame;
			current_frame_is_vcap = 0;

			snapshot_agc_output_frame = current_frame;
			snapshot_has_agc_output = 1;

		} else {
			p_stream0->agc_histogram_p1_p99_error_count++;
			if (p_stream0->agc_histogram_p1_p99_error_count == 1U) {
				printf("Histogram P1/P99 AGC (CPU) failed; dropping frame: "
				       "error=%d, count=%u\n",
				       agc_status,
				       p_stream0->agc_histogram_p1_p99_error_count);
			}
			liveview_recover_agc_failure(p_stream0);
			goto release_vcap_frame;
		}
	}

    if (weighted_enabled) {
        agc_status = liveview_apply_agc_weighted(p_stream0, current_frame,
            &agc_histogram_p1_p99_video_frame);
        if (agc_status == 0) {
            ++p_stream0->weighted_frames;
            current_frame = &agc_histogram_p1_p99_video_frame;
            current_frame_is_vcap = 0;
            snapshot_agc_output_frame = current_frame;
            snapshot_has_agc_output = 1;
            if (p_stream0->weighted_frames == 1)
                printf("Weighted Mapping RAW12 active: 1024 bins, redistribution on\n");
        } else {
            if (++p_stream0->weighted_errors == 1)
                printf("Weighted Mapping failed; dropping frame: error=%d\n", agc_status);
            liveview_recover_agc_failure(p_stream0);
            goto release_vcap_frame;
        }
    }

	RAW_STAGE_BEGIN(staging_start);
	{
		UINTPTR cpu_output_va = 0;
		if (current_frame == snapshot_agc_output_frame)
			cpu_output_va = p_stream0->thermal_agc_histogram_p1_p99_out_va;
		else if (current_frame == snapshot_dns_frame)
			cpu_output_va = p_stream0->thermal_dns_out_va;
		/* DNS followed by CPU AGC never crosses a hardware boundary. Clean
		 * only the CPU-written buffer selected as input to the final GFX pass. */
		if (cpu_output_va) {
			ret = hd_common_mem_cache_sync((void *)cpu_output_va,
				RAW_SIZE_W * RAW_SIZE_H * sizeof(uint16_t), HD_COMMON_MEM_DMA_TO_DEVICE);
			if (ret != HD_OK) {
				printf("RAW display input cache clean failed=%d\n", ret);
				if (current_frame == snapshot_agc_output_frame)
					liveview_recover_agc_failure(p_stream0);
				else
					raw_temporal_denoise_reset(&p_stream0->raw_temporal);
				goto release_vcap_frame;
			}
		}
		VENDOR_GFX_GRPH_TRIGGER_PARAM param_mul = {0};
		param_mul.command = VENDOR_GFX_GRPH_CMD_MULTIPLY_DIV;
		param_mul.format = VENDOR_GFX_GRPH_FORMAT_16BITS;
		param_mul.property[0].en = 1;
		param_mul.property[0].id = VENDOR_GFX_GRPH_PROPERTY_ID_NORMAL;
		param_mul.property[0].data.property = VENDOR_GFX_GRPH_MULT_PROPTY(FALSE, 0, 0, 0);

		param_mul.images[0].img_id = VENDOR_GFX_GRPH_IMG_ID_A;
		param_mul.images[0].dram_addr = current_frame->phy_addr[0];
		param_mul.images[0].lineoffset = current_frame->loff[0];
		if (param_mul.images[0].lineoffset < RAW_SIZE_W * 2) {
			param_mul.images[0].lineoffset *= sizeof(UINT16);
		}
		param_mul.images[0].width = RAW_SIZE_W * 2;
		param_mul.images[0].height = RAW_SIZE_H;

		param_mul.images[1].img_id = VENDOR_GFX_GRPH_IMG_ID_B;
		param_mul.images[1].dram_addr = p_stream0->thermal_mul16_pa;
		param_mul.images[1].lineoffset = RAW_SIZE_W;

		param_mul.images[2].img_id = VENDOR_GFX_GRPH_IMG_ID_C;
		param_mul.images[2].dram_addr = raw_slot->pa;
		param_mul.images[2].lineoffset = RAW_SIZE_W * 2;

		ret = vendor_gfx_grph_trigger(0, &param_mul);
		if (ret != HD_OK) {
			printf("AGC display scale failed=%d\n", ret);
			goto release_vcap_frame;
		}
		memcpy(&mul16_video_frame, current_frame, sizeof(mul16_video_frame));
		mul16_video_frame.phy_addr[0] = raw_slot->pa;
		mul16_video_frame.blk = raw_slot->blk;
		mul16_video_frame.loff[0] = RAW_SIZE_W * sizeof(UINT16);
		mul16_video_frame.ph[0] = RAW_SIZE_H;
		current_frame = &mul16_video_frame;
		current_frame_is_vcap = 0;
	}

	/* Defer a newly requested RAW capture if this frame was released early. */
	if (p_stream0->cap_lease.held &&
	    __atomic_exchange_n(&p_stream0->cap_snap, 0U, __ATOMIC_ACQ_REL)) {
		snapshot_requested = 1;
	}
	if (snapshot_requested &&
	    queue_pipeline_snapshot(p_stream0, &vcap_video_frame,
				    snapshot_final_frame,
				    snapshot_final_is_input,
				    snapshot_agc_output_frame,
				    snapshot_has_agc_output, snapshot_dns_frame) != 0) {
		printf("Snapshot frame queue failed\n");
	}

	if (record_frame && p_stream0->cap_lease.held)
		raw_recording_queue(p_stream0, &vcap_video_frame, snapshot_final_frame,
				snapshot_agc_output_frame, snapshot_dns_frame);

	/* A processed frame no longer depends on the held VCAP buffer. */
	if (!current_frame_is_vcap && p_stream0->cap_lease.held) {
		ret = liveview_cap_release(p_stream0, &vcap_video_frame);
		if (ret != HD_OK) {
			printf("cap_release error=%d !!\r\n\r\n", ret);

			return;
		}
		RAW_STAGE_RECORD(p_stream0, vcap_hold, vcap_hold_start);
	}

	RAW_STAGE_RECORD(p_stream0, staging, staging_start);
	if (!g_proc_input_format_logged) {
		printf("VideoProc input format: frame=0x%08X, configured=0x%08X\n",
		       current_frame->pxlfmt, CAP_OUT_FMT);
		g_proc_input_format_logged = 1;
	}

	/* N+1 is fully prepared in the other slot while N was in RAWALL. */
	RAW_STAGE_BEGIN(rawall_wait_start);
	pthread_mutex_lock(&g_manual_calibration_lock);
	if (correction_epoch != __atomic_load_n(&g_correction_calibration_generation, __ATOMIC_RELAXED) ||
	    raw_input_drain(p_stream0) != HD_OK || p_stream0->cap_exit) {
		pthread_mutex_unlock(&g_manual_calibration_lock);
		return;
	}
	RAW_STAGE_RECORD(p_stream0, rawall_wait, rawall_wait_start);
	if (raw_input_begin(p_stream0, raw_slot_index, current_frame) != HD_OK) {
		printf("RAWALL input cannot be tracked; dropping frame\n");
		pthread_mutex_unlock(&g_manual_calibration_lock);
		return;
	}
	push_ret = hd_videoproc_push_in_buf(
		p_stream0->proc_path, current_frame, NULL, 0);
	pthread_mutex_unlock(&g_manual_calibration_lock);

	/* Direct VCAP routing must push before releasing the source buffer. */
	if (current_frame_is_vcap) {
		ret = liveview_cap_release(p_stream0, &vcap_video_frame);
		if (ret != HD_OK) {
			printf("cap_release error=%d !!\r\n\r\n", ret);
			return;
		}
		RAW_STAGE_RECORD(p_stream0, vcap_hold, vcap_hold_start);
	}

	if (push_ret != HD_OK) {
        raw_input_cancel(p_stream0, raw_slot_index);
		printf("proc_push error=%d !!\r\n\r\n", push_ret);

		return;
	}

	RAW_STAGE_COUNT(p_stream0, submitted);
	if (!bypass_skip) {
		rate_limit->runtime_skip_remaining = runtime_skip_frames;
	}
	return;

release_vcap_frame:
	if (correction_lock_held) {
		pthread_mutex_unlock(&g_manual_calibration_lock);
	}
	ret = liveview_cap_release(p_stream0, &vcap_video_frame);
	if (ret != HD_OK) {
		printf("cap_release error=%d !!\r\n\r\n", ret);
	}
}

static void *raw_pipeline_thread(void *arg)
{
	VIDEO_LIVEVIEW* p_stream0 = (VIDEO_LIVEVIEW *)arg;
	UINT64 tdc_next_update_ms = 0;
	int shutter_calibration_enabled;
	int shutter_calibration_result;
	int shutter_calibration_paused;
    int ffc_operation;
    int startup_ffc_pending, refresh_ffc_pending;

	//------ wait flow_start ------
	while (p_stream0->cap_enter == 0 && p_stream0->cap_exit == 0) usleep(100);
	if (p_stream0->cap_exit) {
		liveview_set_ffc_test_worker_active(0);
		return 0;
	}
	VCAP_RATE_LIMIT rate_limit = {0};
	if (g_fps < VCAP_SOURCE_FPS) {
		rate_limit.period_us = 1000000U / g_fps;
		printf("VCAP APP pacing enabled: source %u fps -> target %u fps\n",
		       VCAP_SOURCE_FPS, g_fps);
	}

	// Skip unstable frames once when the liveview pipeline starts.
	printf("startup skip %u frame ++\r\n", g_startup_skip_frames);
	skip_vcap_frame(p_stream0, g_startup_skip_frames);
	printf("startup skip %u frame --\r\n", g_startup_skip_frames);

	/* Prepare TDC before the first FFC reference and before streaming RAW. */
	pthread_mutex_lock(&g_manual_calibration_lock);
	if (!p_stream0->cap_exit && !g_manual_calibration_active &&
	    tdc_update_correction_table() == HD_OK) {
		tdc_next_update_ms = liveview_get_time_ms() + (UINT64)tdc_get_interval_sec() * 1000U;
	}
	pthread_mutex_unlock(&g_manual_calibration_lock);

	shutter_calibration_enabled = ffc_is_enabled() && ffc_get_shutter_interval_sec() > 0;
	g_shutter_next_calibration_ms = 0;
	g_shutter_reschedule_after_manual_calibration = 0;
    startup_ffc_pending = ffc_is_startup_enabled();
	if (!startup_ffc_pending && shutter_calibration_enabled) {
		liveview_schedule_next_shutter_calibration();
	}

	while (p_stream0->cap_exit == 0) {
		shutter_calibration_paused =
			liveview_prepare_shutter_interval(
				&shutter_calibration_enabled);

		if (!shutter_calibration_paused && liveview_ffc_request_pending()) {
			if (raw_recording_transfer_pending()) {
				liveview_process_live_frame(p_stream0, 0, &rate_limit);
				continue;
			}
			LIVEVIEW_FFC_RAW_CAPTURE *ffc_capture;
			ffc_operation = liveview_take_ffc_test_request(&ffc_capture);
			if (!ffc_operation) continue;
			if (raw_input_drain(p_stream0) != HD_OK || p_stream0->cap_exit) break;
			__atomic_store_n(&g_shutter_calibrating, 1, __ATOMIC_RELEASE);
			shutter_calibration_result = ffc_operation == 2 ?
                liveview_run_shading_calibration(p_stream0, &tdc_next_update_ms) :
				liveview_run_shutter_calibration_cycle(
					p_stream0,
					&tdc_next_update_ms,
					1, 0, ffc_capture);
			__atomic_store_n(&g_shutter_calibrating, 0, __ATOMIC_RELEASE);
			liveview_finish_ffc_test(shutter_calibration_result);
            if (shutter_calibration_result == 0) startup_ffc_pending = 0;
			if (shutter_calibration_enabled) {
				liveview_schedule_next_shutter_calibration();
			}
			usleep(100);
			continue;
		}

		liveview_update_temperature_tables_if_needed(
			&tdc_next_update_ms);

        refresh_ffc_pending = liveview_ffc_needs_refresh();
        if (!shutter_calibration_paused &&
            (startup_ffc_pending || refresh_ffc_pending ||
            (shutter_calibration_enabled && liveview_get_time_ms() >= g_shutter_next_calibration_ms))) {
			/* Complete the current PC file before switching the shutter. Keep
			 * serving preview frames without starting another RAW transfer. */
			if (raw_recording_transfer_pending()) {
				liveview_process_live_frame(p_stream0, 0, &rate_limit);
				continue;
			}
			if (raw_input_drain(p_stream0) != HD_OK || p_stream0->cap_exit) break;
			__atomic_store_n(&g_shutter_calibrating, 1, __ATOMIC_RELEASE);
			printf("Automatic shutter calibration started\n");
			shutter_calibration_result =
				liveview_run_shutter_calibration_cycle(
					p_stream0,
					&tdc_next_update_ms,
					0, startup_ffc_pending || refresh_ffc_pending, NULL);
			__atomic_store_n(&g_shutter_calibrating, 0, __ATOMIC_RELEASE);
			printf("Automatic shutter calibration result=%d\n", shutter_calibration_result);
			if (shutter_calibration_result < 0) {
				pthread_mutex_lock(&g_snapshot_writer.lock);
				raw_recording_stop_locked("shutter calibration failed");
				pthread_mutex_unlock(&g_snapshot_writer.lock);
				g_shutter_next_calibration_ms = 0;
                liveview_request_fault_stop(p_stream0, 0);
				break;
			}

			if (shutter_calibration_result == 0) {
                startup_ffc_pending = 0;
				liveview_schedule_next_shutter_calibration();
			}
			usleep(100);
			continue;
		}

		liveview_process_live_frame(p_stream0, 1, &rate_limit);
#ifdef RAW_STAGE_TIMING
		raw_stage_report(p_stream0);
#endif
		usleep(100);
	}

	pthread_mutex_lock(&g_snapshot_writer.lock);
	raw_recording_stop_locked("RAW pipeline stopped");
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	liveview_set_ffc_test_worker_active(0);
	return 0;
}

static void *yuv_statistics_thread(void *arg)
{
	VIDEO_LIVEVIEW *p_stream0 = (VIDEO_LIVEVIEW *)arg;
	HD_VIDEO_FRAME proc_frame = {0};
	HD_RESULT ret;

	while (p_stream0->proc_enter == 0 && p_stream0->proc_exit == 0) {
		usleep(100);
	}
	while (p_stream0->proc_exit == 0) {
		ret = frame_lease_pull(&p_stream0->proc_lease, hd_videoproc_pull_out_buf,
            p_stream0->proc_path, &proc_frame, 100);
		if (ret == HD_OK) {
            raw_input_complete(p_stream0, &proc_frame);
			HD_VIDEO_FRAME mirrored = {0};
			HD_VIDEO_FRAME *display = &proc_frame;
			int have_mirror = 0;
			int display_ok = 1;

			/* Inspect OUT_0 before display processing; no extra output path. */
			print_requested_yuv_frame_stats(&proc_frame);
			if (g_liveview_mirror) {
				ret = vpe_mirror_process(&proc_frame, &mirrored);
				if (ret != HD_OK) {
					printf("VPE mirror process failed=%d; stopping display worker\n", ret);
					if (vpe_mirror_input_pending()) {
						p_stream0->vpe_held_input = proc_frame;
						p_stream0->vpe_input_held = 1;
					} else {
						liveview_proc_release(p_stream0);
					}
					liveview_request_fault_stop(p_stream0, 0);
					break;
				}
				display = &mirrored;
				have_mirror = 1;
			}

			if (display_ok && PseudoColor_YUV420(display) != 0) {
				printf("PseudoColor YUV processing failed; frame dropped\n");
				display_ok = 0;
			}
			if (display_ok) {
				ret = video_output_push_frame(&p_stream0->video_output, display);
				if (ret != HD_OK) {
                    if (!p_stream0->proc_exit) {
                        printf("videoenc push/completion error=%d; retaining YUV until encoder stop\n", ret);
                        liveview_request_fault_stop(p_stream0, 0);
                    }
                    /* Stop first stops the encoder, then releases held RAWALL
                     * and (when enabled) VPE output references. */
                    break;
                }
			}
			if (have_mirror) {
				ret = vpe_mirror_release(&mirrored);
				if (ret != HD_OK) {
                    printf("VPE output release failed=%d\n", ret);
                    liveview_request_fault_stop(p_stream0, 0);
                }
			}
			ret = liveview_proc_release(p_stream0);
			if (ret != HD_OK) printf("proc_release error=%d\n", ret);
		} else if (ret != HD_ERR_UNDERRUN && ret != HD_ERR_TIMEDOUT) {
			printf("proc_pull error=%d !!\r\n\r\n", ret);
		}
	}

	return 0;
}

static void liveview_apply_startup_gsk(void)
{
	uint16_t previous, actual;
	int requested = app_config_startup_gsk();

	if (RESOLUTION_SET != ATTO_640 || requested < 0)
		return;
	if (atto_gsk_read(&previous) != 0) {
		printf("Startup GSK 0x%04X skipped: current value could not be read\n", (unsigned int)requested);
		return;
	}
	if (atto_gsk_write((uint16_t)requested) == 0) {
		printf("Startup GSK applied: 0x%04X\n", (unsigned int)requested);
		return;
	}
	if (atto_gsk_write(previous) == 0) {
		printf("Startup GSK 0x%04X failed; restored 0x%04X\n",
		       (unsigned int)requested, (unsigned int)previous);
	} else if (atto_gsk_read(&actual) == 0) {
		printf("Startup GSK 0x%04X failed; restore of 0x%04X failed, readback 0x%04X\n",
		       (unsigned int)requested, (unsigned int)previous, (unsigned int)actual);
	} else {
		printf("Startup GSK 0x%04X failed; restore of 0x%04X could not be verified\n",
		       (unsigned int)requested, (unsigned int)previous);
	}
}

static int liveview_start_pipeline(LIVEVIEW_CONTEXT *ctx)
{
	HD_RESULT ret = HD_OK;
	VIDEO_LIVEVIEW *stream = ctx->stream;
	HD_DIM main_dim;
	ISPT_C_GAIN cgain = {0};
	IQT_CFG_INFO cfg_info = {0};
	int isp_cfg_loaded = 0;
	NUC_IMAGE_LAYOUT nuc_layout = {
		.raw_width = RAW_SIZE_W,
		.raw_height = RAW_SIZE_H,
		.active_x = RAW_ACTIVE_X,
		.active_y = RAW_ACTIVE_Y,
		.active_width = RAW_ACTIVE_W,
		.active_height = RAW_ACTIVE_H,
	};

	memset(stream, 0, sizeof(ctx->stream));
	ctx->result = 0;

	// init hdal
	ret = hd_common_init(0);
	if (ret != HD_OK) {
		printf("common fail=%d\n", ret);
		goto exit;
	}
	ctx->common_inited = 1;

	// init memory
	ret = mem_init();
	if (ret != HD_OK) {
		printf("mem fail=%d\n", ret);
		goto exit;
	}
	ctx->mem_inited = 1;

	// init all modules
	ret = init_module();
	if (ret != HD_OK) {
		printf("init fail=%d\n", ret);
		goto exit;
	}
	ctx->modules_inited = 1;

	ret = vendor_isp_init();
	if (ret != HD_OK) {
		printf("vendor_isp_init failed=%d\n", ret);
		goto exit;
	}
	ctx->isp_inited = 1;

	cgain.id = g_thermal_pipeline_id;
	cgain.gain[0] = 256;
	cgain.gain[1] = 256;
	cgain.gain[2] = 256;
	ret = vendor_isp_set_common(ISPT_ITEM_C_GAIN, &cgain);
	if (ret != HD_OK) {
		printf("ISP C gain initialization failed=%d\n", ret);
		goto exit;
	}

	gamma_reset();
#ifdef THERMAL_ISP_CONFIG_LEGACY_PATH
	int copied_isp_cfg = config_file_copy_if_missing(THERMAL_ISP_CONFIG_LEGACY_PATH,
	                                               THERMAL_ISP_CONFIG_PATH);
	if (copied_isp_cfg < 0)
		printf("ISP CFG migration failed: %s -> %s\n",
		       THERMAL_ISP_CONFIG_LEGACY_PATH, THERMAL_ISP_CONFIG_PATH);
	else if (copied_isp_cfg > 0)
		printf("ISP CFG copied to %s\n", THERMAL_ISP_CONFIG_PATH);
#endif
	cfg_info.id = g_thermal_pipeline_id;
	strncpy(cfg_info.path, THERMAL_ISP_CONFIG_PATH, CFG_NAME_LENGTH);
	ret = vendor_isp_set_iq(IQT_ITEM_RLD_CONFIG, &cfg_info);
	if (ret != HD_OK) {
		printf("ISP IQ reload failed=%d, path=%s\n", ret, cfg_info.path);
		ret = HD_OK;
	} else {
		printf("ISP IQ reload ok: %s\n", cfg_info.path);
		isp_cfg_loaded = 1;
	}

	ret = bpr_load_table();
	if (ret != 0) {
		printf("load BPR table from SD failed=%d; keep ISP cfg table\n", ret);
		ret = HD_OK;
	}

	if (isp_cfg_loaded) {
		ret = gamma_init_from_isp();
		if (ret != HD_OK) {
			printf("init Gamma from ISP failed=%d, keep ISP cfg Gamma\n",
			       ret);
			ret = HD_OK;
		}
	} else {
		printf("Gamma control unavailable because ISP cfg was not loaded: %s\n",
		       THERMAL_ISP_CONFIG_PATH);
	}

	if (gpio_shutter_open() != 0) {
		printf("open shutter before liveview start failed\n");
		liveview_set_shutter_fault(1);
		ret = HD_ERR_NG;
		goto exit;
	}
	liveview_set_shutter_fault(0);

	/* ##### Just a hard code to modify PAD driving, please use nvt-gpio.dtsi for your own project! #####
	For example
	&top {
		sgpio6 {pad_config = <PAD_DS_SGPIO(6) PAD_DS_L1 PAD_SGPIO(6) PAD_PULLUP>;};
	};
	*/
	// system("mem w 0x2f0030160 0x01100011");

	ctx->thermal_frame_created = 1;
	ret = init_thermal_frame(&stream[0]);
	if (ret != HD_OK) {
		printf("init thermal frame failed\n");
		goto exit;
	}
	nuc_bind_runtime(stream[0].thermal_k_frame_va,
			 stream[0].thermal_b_frame_va,
			 stream[0].thermal_b_plus_va,
			 stream[0].thermal_b_minus_va,
			 VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT),
			 &nuc_layout);
	nuc_bind_capture_callback(liveview_copy_next_raw);
	nuc_bind_calibration_state_callback(
		liveview_on_manual_calibration_state);
	bpr_bind_calibration_state_callback(
		liveview_on_manual_calibration_state);
	nuc_init_table();
	ffc_bind_runtime(stream[0].thermal_ffc_b_plus_va,
					 stream[0].thermal_ffc_b_minus_va,
			 VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT));
	ffc_init_table();
	// init TDC memory
	ret = init_thermal_TDC_mem();
	if (ret != HD_OK) {
		printf("init thermal mem failed\n");
		goto exit;
	}

	ret = app_config_load();
	if (ret != 0) {
		printf("apply CFG settings failed; check the messages above\n");
	}
	// open video_liveview modules (main)
	stream[0].proc_max_dim.w = VDO_SIZE_W; //assign by user
	stream[0].proc_max_dim.h = VDO_SIZE_H; //assign by user
	ctx->module_open_attempted = 1;
	ret = open_module(&stream[0], &stream[0].proc_max_dim);
	if (ret != HD_OK) {
		printf("open fail=%d\n", ret);
		goto exit;
	}
	g_diagnostic_video_output = &stream[0].video_output;

	// get videocap capability
	ret = get_cap_caps(stream[0].cap_ctrl, &stream[0].cap_syscaps);
	if (ret != HD_OK) {
		printf("get cap-caps fail=%d\n", ret);
		goto exit;
	}

	// set videocap parameter
	stream[0].cap_dim.w = SENSOR_MODE_W;
	stream[0].cap_dim.h = SENSOR_MODE_H;
	ret = set_cap_param(stream[0].cap_path, &stream[0].cap_dim);
	if (ret != HD_OK) {
		printf("set cap fail=%d\n", ret);
		goto exit;
	}

	// VideoProc output is fixed because there is no VideoOut to provide a size.
	main_dim.w = RAW_ACTIVE_W;
	main_dim.h = RAW_ACTIVE_H;
	ret = set_proc_param(stream[0].proc_path, &main_dim,
		HD_VIDEO_PXLFMT_YUV420, 1);
	if (ret != HD_OK) {
		printf("set proc fail=%d\n", ret);
		goto exit;
	}

	/*
	 * A CPU AGC already stretches RAW12 before VideoProc. Bypass Tone Curve so
	 * the stretched frame is not remapped again.
	 * Save the configured tone before AGC overrides it so runtime OFF can
	 * restore it without restarting Liveview.
	 */
	memset(&g_agc_baseline_tone, 0, sizeof(g_agc_baseline_tone));
	g_agc_baseline_tone.id = g_thermal_pipeline_id;
	g_agc_baseline_valid = vendor_isp_get_iq(
		IQT_ITEM_TONE_PARAM, &g_agc_baseline_tone) == HD_OK;
	agc_mode_begin_session();
	ret = liveview_bypass_isp_tone_for_cpu_agc();
	if (ret != HD_OK) {
		printf("%s: Tone Curve bypass unavailable; "
		       "disable CPU AGC for this Liveview run\n",
		       agc_mode_name(agc_mode_get()));
		agc_mode_set(AGC_MODE_OFF);
		ret = HD_OK;
	}

	ret = liveview_set_proc_input_direction(stream[0].proc_path);
	if (ret != HD_OK) {
		goto exit;
	}


	ret = snapshot_writer_start();
	if (ret != 0) {
		printf("start snapshot background writer failed\n");
		goto exit;
	}
	ctx->snapshot_writer_started = 1;

	// create raw_pipeline_thread (VCAP -> TDC -> NUC -> FFC -> RAW snapshot -> selected AGC -> VideoProc)
	ret = pthread_create(&stream[0].cap_thread_id, NULL, raw_pipeline_thread, (void *)stream);
	if (ret != 0) {
		printf("create raw_pipeline_thread failed");
		goto exit;
	}
	ctx->cap_thread_created = 1;
	liveview_set_ffc_test_worker_active(1);
	ret = pthread_create(&stream[0].proc_thread_id, NULL,
		yuv_statistics_thread, (void *)stream);
	if (ret != 0) {
		printf("create yuv_statistics_thread failed\n");
		goto exit;
	}
	ctx->proc_thread_created = 1;

	if (g_liveview_mirror) {
		ret = vpe_mirror_start(RAW_ACTIVE_W, RAW_ACTIVE_H,
			DBGINFO_BUFSIZE() + VDO_YUV_BUFSIZE(RAW_ACTIVE_W,
				RAW_ACTIVE_H, HD_VIDEO_PXLFMT_YUV420));
		if (ret != HD_OK) goto exit;
	}
	ret = Pseudo_Init(RAW_ACTIVE_W * RAW_ACTIVE_H);
	if (ret != HD_OK) {
		printf("Pseudo init failed=%d\n", ret);
		goto exit;
	}
	ctx->pseudo_started = 1;
	printf("Pseudo color mode=%d (%s)\n", pseudo_get_mode(),
	       pseudo_mode_name(pseudo_get_mode()));

	// start video_liveview modules (main)
	ret = hd_videocap_start(stream[0].cap_path);
	if (ret != HD_OK) {
		printf("videocap start failed=%d\n", ret);
		goto exit;
	}
	ctx->cap_started = 1;

	/* Sensor mode initialization sets GSK. Override it before RAW processing and startup FFC. */
	liveview_apply_startup_gsk();

	ret = hd_videoproc_start(stream[0].proc_path);
	if (ret != HD_OK) {
		printf("videoproc start failed=%d\n", ret);
		goto exit;
	}
	ctx->proc_started = 1;

	// wait thermal stable
	sleep(2);
	ret = video_output_start(&stream[0].video_output);
	if (ret != HD_OK) {
		printf("%s output start failed=%d\n",
			video_output_mode_name(g_output_mode), ret);
		goto exit;
	}

	// start raw_pipeline_thread
	stream[0].cap_enter = 1;
	stream[0].proc_enter = 1;

	ctx->running = 1;
	printf("Thermal %s liveview started.\n",
		video_output_mode_name(g_output_mode));
	return 0;

exit:
	ctx->result = ret;
	liveview_stop_pipeline(ctx);
	return -1;
}

static void liveview_stop_pipeline(LIVEVIEW_CONTEXT *ctx)
{
	VIDEO_LIVEVIEW *stream = ctx->stream;
	HD_RESULT ret;

	nuc_calibration_cancel();
	pthread_mutex_lock(&g_snapshot_writer.lock);
	raw_recording_stop_locked("Liveview stopped");
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	g_diagnostic_video_output = NULL;
	ctx->running = 0; /* Retained resources block Start until cleanup succeeds. */
	/* Wake threads that may still be waiting for the pipeline to start. */
	stream[0].cap_exit = 1;
	stream[0].proc_exit = 1;
    pthread_mutex_lock(&g_raw_input_lock);
    pthread_cond_broadcast(&g_raw_input_cond);
    pthread_mutex_unlock(&g_raw_input_lock);
	video_output_request_stop(&stream[0].video_output);

	if (ctx->cap_thread_created) {
		pthread_join(stream[0].cap_thread_id, NULL);
		ctx->cap_thread_created = 0;
		stream[0].cap_thread_id = 0;
	}
	liveview_finish_ffc_test(-1);
	if (ctx->proc_thread_created) {
		pthread_join(stream[0].proc_thread_id, NULL);
		ctx->proc_thread_created = 0;
		stream[0].proc_thread_id = 0;
	}
    ret = video_output_stop(&stream[0].video_output);
    if (ret != HD_OK) { printf("video output stop failed=%d; retry Stop\n", ret); return; }
	ret = vpe_mirror_stop();
	if (ret != HD_OK) {
		printf("VPE cleanup failed=%d; retain buffers, retry Liveview Stop\n", ret);
		return;
	}
	if (stream[0].vpe_input_held) {
		ret = frame_lease_release(&stream[0].proc_lease, hd_videoproc_release_out_buf,
            stream[0].proc_path);
		if (ret != HD_OK) {
			printf("VPE retained source release failed=%d\n", ret);
			return;
		}
		stream[0].vpe_input_held = 0;
	}
    ret = frame_lease_release(&stream[0].proc_lease, hd_videoproc_release_out_buf, stream[0].proc_path);
    if (ret != HD_OK) { printf("RAWALL frame retained; retry Stop\n"); return; }
    ret = frame_lease_release(&stream[0].cap_lease, hd_videocap_release_out_buf, stream[0].cap_path);
    if (ret != HD_OK) { printf("VCAP frame retained; retry Stop\n"); return; }
	if (ctx->pseudo_started) {
		ret = Pseudo_Uninit();
		if (ret != HD_OK) printf("Pseudo uninit failed=%d\n", ret);
		ctx->pseudo_started = 0;
	}
	if (ctx->snapshot_writer_started) {
		snapshot_writer_stop();
		ctx->snapshot_writer_started = 0;
	}


	if (ctx->cap_started) {
		ret = hd_videocap_stop(stream[0].cap_path);
		if (ret != HD_OK) { printf("videocap stop failed=%d; retry Stop\n", ret); return; }
		ctx->cap_started = 0;
	}
	if (ctx->proc_started) {
		ret = hd_videoproc_stop(stream[0].proc_path);
		if (ret != HD_OK) { printf("videoproc stop failed=%d; retry Stop\n", ret); return; }
		ctx->proc_started = 0;
	}
	/* A timeout/Stop wakeup alone never makes a RAW input safe to reuse. */
	raw_input_reset_after_stop(&stream[0]);

	if (ctx->proc_bound) {
		ret = hd_videoproc_unbind(HD_VIDEOPROC_0_OUT_0);
		if (ret != HD_OK) { printf("video output unbind failed=%d; retry Stop\n", ret); return; }
		ctx->proc_bound = 0;
	}
	if (ctx->module_open_attempted) {
		ret = close_module(&stream[0]);
		if (ret != HD_OK) { printf("close module failed=%d; retry Stop\n", ret); return; }
		ctx->module_open_attempted = 0;
	}

	nuc_bind_capture_callback(NULL);
	nuc_bind_calibration_state_callback(NULL);
	bpr_bind_calibration_state_callback(NULL);
	nuc_bind_runtime(0, 0, 0, 0, 0, NULL);
	ffc_bind_runtime(0, 0, 0);
	pthread_mutex_lock(&g_raw_copy_lock);
	if (g_raw_copy_pending && !g_raw_copy_done) {
		g_raw_copy_result = -1;
		g_raw_copy_done = 1;
		pthread_cond_signal(&g_raw_copy_cond);
	}
	pthread_mutex_unlock(&g_raw_copy_lock);
	g_raw_copy_done = 0;
	g_yuv_stats_pending = 0;
	g_proc_input_format_logged = 0;
	pthread_mutex_lock(&g_shutter_calibration_lock);
	pthread_mutex_lock(&g_manual_calibration_lock);
	g_shutter_next_calibration_ms = 0;
	__atomic_store_n(&g_manual_calibration_active, 0, __ATOMIC_RELEASE);
	g_shutter_reschedule_after_manual_calibration = 0;
	pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);

	if (ctx->thermal_frame_created) {
		ret = exit_thermal_frame(&stream[0]);
		if (ret != HD_OK) { printf("exit thermal frame failed=%d; retry Stop\n", ret); return; }
		ctx->thermal_frame_created = 0;
	}
	ret = exit_TDC_mem();
	if (ret != HD_OK) {
		printf("exit TDC mem failed=%d; retry Stop\n", ret);
		return;
	}

	if (ctx->modules_inited) {
		ret = exit_module();
		if (ret != HD_OK) printf("exit module failed=%d\n", ret);
		ctx->modules_inited = 0;
	}

	if (ctx->isp_inited) {
		ret = vendor_isp_uninit();
		if (ret != HD_OK) printf("vendor_isp_uninit failed=%d\n", ret);
		ctx->isp_inited = 0;
	}

	if (ctx->mem_inited) {
		ret = mem_exit();
		if (ret != HD_OK) printf("mem exit failed=%d\n", ret);
		ctx->mem_inited = 0;
	}

	if (ctx->common_inited) {
		ret = hd_common_uninit();
		if (ret != HD_OK) printf("common uninit failed=%d\n", ret);
		ctx->common_inited = 0;
	}

	memset(stream, 0, sizeof(ctx->stream));
	ctx->running = 0;
}

int liveview_init(void)
{
    pthread_once(&g_lifecycle_once,liveview_init_control_lock);
	if (g_liveview.initialized) {
		return 0;
	}

	g_liveview.running = 0;
	g_liveview.result = 0;
	g_liveview.initialized = 1;
	ffc_bind_test_callback(liveview_request_ffc_test);
    ffc_bind_shading_callback(liveview_request_shading_calibration);
	gpio_shutter_set_failure_callback(
		liveview_on_shutter_failure);
	pthread_mutex_lock(&g_liveview_fault_lock);
	g_liveview_shutter_fault = 0;
	g_liveview_stop_request = 0;
	g_liveview_fault_stop_worker_active = 0;
	pthread_mutex_unlock(&g_liveview_fault_lock);
	return 0;
}

int liveview_start(void)
{
	int ret;

	pthread_mutex_lock(&g_liveview_lifecycle_lock);
	if (!g_liveview.initialized) {
		ret = -1;
		goto exit;
	}

	if (liveview_stop_is_requested()) {
		printf("Liveview stop is pending\n");
		ret = -1;
		goto exit;
	}

	if (g_liveview.running) {
		ret = 0;
		goto exit;
	}

	if (g_liveview.mem_inited) {
		printf("Previous pipeline cleanup incomplete; retry Stop first\n");
		ret = -1;
		goto exit;
	}
	ret = liveview_start_pipeline(&g_liveview);

exit:
	pthread_mutex_unlock(&g_liveview_lifecycle_lock);
	return ret;
}

void liveview_stop(void)
{
	pthread_mutex_lock(&g_liveview_lifecycle_lock);
	if (!g_liveview.initialized) {
		goto exit;
	}

	liveview_stop_pipeline(&g_liveview);

exit:
	pthread_mutex_unlock(&g_liveview_lifecycle_lock);
}

int liveview_restart(void)
{
	int ret;

	pthread_mutex_lock(&g_liveview_lifecycle_lock);
	if (!g_liveview.initialized || liveview_stop_is_requested()) {
		ret = -1;
		goto exit;
	}

	liveview_stop_pipeline(&g_liveview);
	if (g_liveview.mem_inited) {
		printf("Previous pipeline cleanup incomplete; retry Stop first\n");
		ret = -1;
		goto exit;
	}
	ret = liveview_start_pipeline(&g_liveview);

exit:
	pthread_mutex_unlock(&g_liveview_lifecycle_lock);
	return ret;
}

int liveview_is_running(void)
{
	return g_liveview.running;
}

int liveview_reload_uploaded_table(int is_bpr)
{
	if (!g_liveview.running)
		return 1;

	/* Wait for FFC and frame correction before replacing their input tables. */
	pthread_mutex_lock(&g_shutter_calibration_lock);
	pthread_mutex_lock(&g_manual_calibration_lock);
	int ret = is_bpr ? bpr_load_table() : nuc_reload_table();
	if (ret == 0) {
		if (is_bpr)
			__atomic_add_fetch(&g_correction_calibration_generation, 1U, __ATOMIC_RELAXED);
		__atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
	}
	pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);
	return ret == 0 ? 0 : -1;
}

int liveview_tdc_can_load_tables(void)
{
	return g_liveview.running && !g_liveview.stream[0].cap_exit;
}

int liveview_tdc_status(char *out, size_t capacity)
{
	liveview_control_lock();
	float sensor_reference, lens_reference;
	unsigned active_components;
	int reference_pending = tdc_get_correction_status(&sensor_reference, &lens_reference, &active_components);
	if (!liveview_tdc_can_load_tables())
		active_components = 0;
	int n = snprintf(out, capacity,
		"{\"ok\":true,\"tdc_active\":%s,\"sensor_active\":%s,\"lens_active\":%s,\"sensor_table_loaded\":%s,"
		"\"lens_table_loaded\":%s,\"interval_sec\":%u,"
		"\"sensor_reference_temperature_c\":%.1f,\"lens_reference_temperature_c\":%.1f,"
		"\"reference_update_pending\":%s}",
		active_components ? "true" : "false",
		active_components & TDC_COMPONENT_SENSOR ? "true" : "false",
		active_components & TDC_COMPONENT_LENS ? "true" : "false",
		tdc_table_loaded(1) ? "true" : "false",
		tdc_table_loaded(0) ? "true" : "false", tdc_get_interval_sec(),
		sensor_reference, lens_reference, reference_pending ? "true" : "false");
	liveview_control_unlock();
	return n < 0 || (size_t)n >= capacity ? -1 : 0;
}

const char *liveview_run_tdc_diagnostic(TDC_DIAGNOSTIC *result)
{
	liveview_control_lock();
	const char *error = "TDC_DIAGNOSTIC_LIVEVIEW_REQUIRED";
	if (g_liveview.running && !g_liveview.stream[0].cap_exit) {
		pthread_mutex_lock(&g_shutter_calibration_lock);
		pthread_mutex_lock(&g_manual_calibration_lock);
		error = liveview_manual_calibration_busy() ? "TDC_BUSY" : tdc_run_diagnostic(result);
		pthread_mutex_unlock(&g_manual_calibration_lock);
		pthread_mutex_unlock(&g_shutter_calibration_lock);
	}
	liveview_control_unlock();
	return error;
}

const char *liveview_install_tdc_table(const char *temporary, int sensor_table)
{
	/* FILE END owns the lifecycle lock. Serialize with shutter and RAW correction. */
	tdc_pause_updates();
	pthread_mutex_lock(&g_shutter_calibration_lock);
	pthread_mutex_lock(&g_manual_calibration_lock);
	const char *error = liveview_manual_calibration_busy() ? "TDC_BUSY" :
		tdc_install_table(temporary, sensor_table, liveview_tdc_can_load_tables());
	pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);
	tdc_resume_updates();
	return error;
}

int liveview_reload_tdc_tables(void)
{
	liveview_control_lock();
	int result = -1;
	if (liveview_tdc_can_load_tables() &&
	    !liveview_remote_capture_busy() && !virtual_com_upload_busy()) {
		tdc_pause_updates();
		pthread_mutex_lock(&g_shutter_calibration_lock);
		pthread_mutex_lock(&g_manual_calibration_lock);
		result = tdc_reload_tables();
		pthread_mutex_unlock(&g_manual_calibration_lock);
		pthread_mutex_unlock(&g_shutter_calibration_lock);
		tdc_resume_updates();
	}
	liveview_control_unlock();
	return result;
}

static int liveview_set_correction_enabled(int is_bpr, int enabled)
{
	int ret = 1;

	/* Serialize with Start/Stop and with the RAW correction/calibration work. */
	pthread_mutex_lock(&g_liveview_lifecycle_lock);
	if (g_liveview.running) {
		pthread_mutex_lock(&g_manual_calibration_lock);
		if (is_bpr) {
			pthread_mutex_lock(&g_snapshot_writer.lock);
			ret = g_raw_recording.bpr_capture ? -1 : bpr_set_enabled(enabled);
			pthread_mutex_unlock(&g_snapshot_writer.lock);
		} else {
			nuc_set_enabled(enabled);
			ret = nuc_is_enabled() == !!enabled ? 0 : -1;
		}
		pthread_mutex_unlock(&g_manual_calibration_lock);
	}
	pthread_mutex_unlock(&g_liveview_lifecycle_lock);
	return ret;
}

int liveview_set_bpr_enabled(int enabled)
{
	return liveview_set_correction_enabled(1, enabled);
}

int liveview_set_nuc_enabled(int enabled)
{
	return liveview_set_correction_enabled(0, enabled);
}

int liveview_set_ffc_enabled(int enabled)
{
	int ret = 1;
	pthread_mutex_lock(&g_liveview_lifecycle_lock);
	if (g_liveview.running) {
		pthread_mutex_lock(&g_shutter_calibration_lock);
		pthread_mutex_lock(&g_manual_calibration_lock);
		pthread_mutex_lock(&g_ffc_test_lock);
		if (!enabled) {
			if (g_ffc_enable_after_test)
				g_ffc_enable_after_test = -1; /* Keep ownership, cancel auto-apply. */
			ffc_set_enabled(0);
			g_shutter_reschedule_after_manual_calibration = 1;
			ret = 0;
		} else if (g_ffc_enable_after_test) {
			g_ffc_enable_after_test = 1;
			ret = 2;
		} else if (ffc_table_is_ready()) {
			ffc_set_enabled(enabled);
			g_shutter_reschedule_after_manual_calibration = 1;
			ret = 0;
		} else if (g_ffc_test_worker_active && !g_ffc_test_capture) {
			ffc_set_enabled(0);
			g_ffc_enable_after_test = 1;
			if (!g_ffc_test_pending && !g_ffc_test_running) {
				g_ffc_test_result = -1;
				g_ffc_test_kind = 1;
				g_ffc_test_pending = 1;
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
	pthread_mutex_unlock(&g_liveview_lifecycle_lock);
	return ret;
}

int liveview_apply_shutter_close_wait_ms(unsigned int wait_ms)
{
	int ret = 1;
	if (wait_ms == 0 || wait_ms > INT_MAX) return -1;
	pthread_mutex_lock(&g_liveview_lifecycle_lock);
	if (g_liveview.running) {
		pthread_mutex_lock(&g_shutter_calibration_lock);
		liveview_set_shutter_close_wait_ms(wait_ms);
		pthread_mutex_unlock(&g_shutter_calibration_lock);
		ret = 0;
	}
	pthread_mutex_unlock(&g_liveview_lifecycle_lock);
	return ret;
}

int liveview_set_shutter_interval_sec(unsigned int interval_sec)
{
	int ret = 1;
	if (interval_sec > INT_MAX) return -1;
	pthread_mutex_lock(&g_liveview_lifecycle_lock);
	if (g_liveview.running) {
		pthread_mutex_lock(&g_shutter_calibration_lock);
		ffc_set_shutter_interval_sec(interval_sec);
		g_shutter_reschedule_after_manual_calibration = 1;
		if (interval_sec == 0)
			g_shutter_next_calibration_ms = 0;
		pthread_mutex_unlock(&g_shutter_calibration_lock);
		ret = 0;
	}
	pthread_mutex_unlock(&g_liveview_lifecycle_lock);
	return ret;
}

int liveview_get_result(void)
{
	return g_liveview.result;
}

int liveview_get_shutter_fault(void)
{
	int fault;

	pthread_mutex_lock(&g_liveview_fault_lock);
	fault = g_liveview_shutter_fault;
	pthread_mutex_unlock(&g_liveview_fault_lock);
	return fault;
}
/* Both callers hold the lifecycle and capture locks. Check the runtime mode,
 * since a stored AGC preference does not guarantee that the mode is active. */
static int raw_capture_start_check_locked(int stage)
{
	if (!virtual_com_ready() || !g_liveview.running || g_liveview.stream[0].cap_exit ||
	    !g_snapshot_writer.thread_created || g_snapshot_writer.exit_requested)
		return LIVEVIEW_RAW_START_UNAVAILABLE;
	if (virtual_com_upload_busy() || liveview_manual_calibration_busy() ||
	    g_snapshot_writer.busy || g_raw_recording.active || g_raw_recording.job ||
	    g_raw_recording.bpr_capture || g_ffc_raw_owner)
		return LIVEVIEW_RAW_START_BUSY;
	if (stage == 2 && agc_mode_get() == AGC_MODE_OFF)
		return LIVEVIEW_RAW_START_AGC_DISABLED;
	if (stage == 3) {
		RAW_TEMPORAL_DENOISE_PARAMS params;
		raw_temporal_denoise_get_params(&params);
		if (!raw_temporal_denoise_enabled(&params))
			return LIVEVIEW_RAW_START_DENOISE_DISABLED;
	}
	return LIVEVIEW_RAW_START_OK;
}
int liveview_remote_snapshot(int stage,uint32_t request_id)
{
    if (stage < -1 || stage > 3) return LIVEVIEW_RAW_START_INVALID;
    liveview_control_lock();
    pthread_mutex_lock(&g_snapshot_writer.lock);
    int ret = raw_capture_start_check_locked(stage);
    if (ret == LIVEVIEW_RAW_START_OK) {
        g_snapshot_writer.busy=1;
        g_snapshot_writer.request_id=request_id;
        g_snapshot_writer.capture_id=virtual_com_capture_id();
        g_snapshot_writer.link_session=virtual_com_session();
        g_snapshot_writer.stage_mask=stage<0?15U:1U<<(unsigned)stage;
        __atomic_store_n(&g_liveview.stream[0].cap_snap,1U,__ATOMIC_RELEASE);
    }
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    liveview_control_unlock(); return ret;
}
static int liveview_request_snapshot(void) { return liveview_remote_snapshot(-1,0); }

/* Applied from CFG before pipeline start; menu changes only pending CFG. */
void liveview_set_mirror(int enabled)
{
	g_liveview_mirror = enabled ? 1 : 0;
}

int liveview_get_mirror(void)
{
	return g_liveview_mirror;
}

int liveview_set_fps(unsigned int fps)
{
	if (fps == 0) {
		printf("FPS must be greater than 0\n");
		return -1;
	}

	g_fps = fps;
	return 0;
}

unsigned int liveview_get_fps(void)
{
	return g_fps;
}

int liveview_set_output_mode(unsigned int mode)
{
	if (!video_output_mode_is_valid(mode)) {
		printf("Output mode must be 0 (UVC) or 1 (RTSP)\n");
		return -1;
	}

	g_output_mode = (VIDEO_OUTPUT_MODE)mode;
	printf("Video output mode=%s\n",
		video_output_mode_name(g_output_mode));
	return 0;
}

unsigned int liveview_get_output_mode(void)
{
	return (unsigned int)g_output_mode;
}

void liveview_set_startup_skip_frames(unsigned int frame_count)
{
	g_startup_skip_frames = frame_count;
}

unsigned int liveview_get_startup_skip_frames(void)
{
	return g_startup_skip_frames;
}

void liveview_set_runtime_skip_frames(unsigned int frame_count)
{
	__atomic_store_n(&g_runtime_skip_frames, frame_count, __ATOMIC_RELAXED);
}

unsigned int liveview_get_runtime_skip_frames(void)
{
	return __atomic_load_n(&g_runtime_skip_frames, __ATOMIC_RELAXED);
}

void liveview_set_shutter_close_wait_ms(unsigned int wait_ms)
{
	if (wait_ms == 0) {
		printf("Shutter close wait time must be greater than 0 ms\n");
		return;
	}

	g_shutter_close_wait_ms = wait_ms;
	printf("Shutter close wait time=%u ms\n", g_shutter_close_wait_ms);
}

unsigned int liveview_get_shutter_close_wait_ms(void)
{
	return g_shutter_close_wait_ms;
}

static int liveview_read_option(void)
{
	char buf[32];
	char *end;
	unsigned long value;

	printf(">> ");
	if (fgets(buf, sizeof(buf), stdin) == 0) {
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

static int liveview_control_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
		printf("----------------------------------------\n");
		printf("Liveview control\n");
		printf("1. Start\n");
		printf("2. Stop\n");
		printf("3. Restart\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("runtime: Liveview=%s\n",
		       liveview_is_running() ? "running" : "stopped");

		option = liveview_read_option();
		switch (option) {
		case 1:
			ret = liveview_start();
			printf("Liveview start %s\n", ret == 0 ? "ok" : "fail");
			break;

		case 2:
			liveview_stop();
			ret = 0;
			printf("Liveview stopped\n");
			break;

		case 3:
			ret = liveview_restart();
			printf("Liveview restart %s\n", ret == 0 ? "ok" : "fail");
			break;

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

	return ret;
}

static int liveview_shutter_control_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
		printf("----------------------------------------\n");
		printf("Shutter control\n");
		printf("1. Open\n");
		printf("2. Close\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");

		option = liveview_read_option();
		switch (option) {
		case 1:
			ret = liveview_manual_shutter_command(1);
			printf("Shutter open %s\n", ret == 0 ? "ok" : "fail");
			break;

		case 2:
			ret = liveview_manual_shutter_command(0);
			printf("Shutter close %s\n", ret == 0 ? "ok" : "fail");
			break;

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

	return ret;
}

static int raw_recording_is_busy(void)
{
	int busy;
	pthread_mutex_lock(&g_snapshot_writer.lock);
	raw_recording_check_limit_locked();
	busy = g_raw_recording.active || g_raw_recording.job;
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	return busy;
}

static void raw_recording_print_status(void)
{
	UINT64 elapsed;
	pthread_mutex_lock(&g_snapshot_writer.lock);
	raw_recording_check_limit_locked();
	elapsed = g_raw_recording.started_ms ? liveview_get_time_ms() - g_raw_recording.started_ms : 0;
	printf("RAW Recording: %s, saved=%llu/%llu, skipped=%llu",
		g_raw_recording.active ? "Recording" : (g_raw_recording.job ? "Stopping" : "Stopped"),
		g_raw_recording.saved, g_raw_recording.target_frames, g_raw_recording.skipped);
	if (g_raw_recording.active) printf(", elapsed=%llu s", (unsigned long long)(elapsed / 1000));
	printf("\n");
	if (!g_raw_recording.active && g_raw_recording.reason)
		printf("Last stop: %s\n", g_raw_recording.reason);
	if ("PC Virtual COM"[0]) printf("Output: %s\n", "PC Virtual COM");
	pthread_mutex_unlock(&g_snapshot_writer.lock);
}
static int liveview_record_start(int stage,unsigned frames,uint32_t request_id,int bpr_capture)
{
    if (stage < 0 || stage > 3 || !frames || frames > 1000000U) return LIVEVIEW_RAW_START_INVALID;
    liveview_control_lock();
    if (bpr_capture && pthread_mutex_trylock(&g_shutter_calibration_lock) != 0) {
        liveview_control_unlock();
        return LIVEVIEW_RAW_START_BUSY;
    }
    pthread_mutex_lock(&g_snapshot_writer.lock);
    int ret = raw_capture_start_check_locked(stage);
    if (ret == LIVEVIEW_RAW_START_OK && bpr_capture) {
        int was_enabled = 0;
        if (gpio_shutter_get_state() != GPIO_SHUTTER_OPEN)
            ret = LIVEVIEW_RAW_START_SHUTTER_CLOSED;
        else if (bpr_set_isp_enabled(0, &was_enabled) != 0)
            ret = LIVEVIEW_RAW_START_DPC_BYPASS_FAILED;
        else {
            g_raw_recording.bpr_capture = 1;
            g_raw_recording.bpr_restore = was_enabled;
            /* Allow the IQ change to reach VCAP and drain queued frames. */
            g_raw_recording.bpr_ready_ms = liveview_get_time_ms() + (was_enabled ? 100 : 0);
            g_raw_recording.bpr_discard_frames = was_enabled ? VCAP_OUTPUT_DEPTH + 1U : 0;
        }
    }
    if (ret == LIVEVIEW_RAW_START_OK) {
        g_raw_recording.type=stage; g_raw_recording.request_id=request_id;
        g_raw_recording.capture_id=virtual_com_capture_id();
        g_raw_recording.link_session=virtual_com_session();
        g_raw_recording.started_ms=liveview_get_time_ms(); g_raw_recording.target_frames=frames;
        g_raw_recording.saved=g_raw_recording.skipped=g_raw_recording.sequence=0;
        g_raw_recording.reason=NULL; g_raw_recording.active=1; g_raw_recording.event_pending=0;
    }
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    if (bpr_capture) pthread_mutex_unlock(&g_shutter_calibration_lock);
    liveview_control_unlock();
    return ret;
}
int liveview_remote_record_start(int stage,unsigned frames,uint32_t request_id)
{
    return liveview_record_start(stage,frames,request_id,0);
}
int liveview_remote_bpr_record_start(unsigned frames,uint32_t request_id)
{
    return liveview_record_start(0,frames,request_id,1);
}
void liveview_remote_bpr_cancel(void)
{
    pthread_mutex_lock(&g_snapshot_writer.lock);
    if (g_raw_recording.bpr_capture)
        raw_recording_stop_locked("Virtual COM connection lost");
    pthread_mutex_unlock(&g_snapshot_writer.lock);
}
void liveview_remote_record_stop(void)
{
    pthread_mutex_lock(&g_snapshot_writer.lock);
    raw_recording_stop_locked("user requested stop");
    pthread_mutex_unlock(&g_snapshot_writer.lock);
}
int liveview_remote_capture_busy(void)
{
    int busy;
    pthread_mutex_lock(&g_snapshot_writer.lock);
    busy=g_snapshot_writer.busy || g_raw_recording.active || g_raw_recording.job ||
        g_raw_recording.bpr_capture || g_ffc_raw_owner;
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    return busy || liveview_manual_calibration_busy();
}
int liveview_remote_status(char *out,size_t capacity)
{
    liveview_control_lock(); pthread_mutex_lock(&g_snapshot_writer.lock);
    GPIO_SHUTTER_STATE shutter_state = gpio_shutter_get_state();
    const char *shutter = shutter_state == GPIO_SHUTTER_OPEN ? "open" :
        shutter_state == GPIO_SHUTTER_CLOSED ? "closed" : "unknown";
    int n=snprintf(out,capacity,"{\"ok\":true,\"liveview\":%s,\"fps\":%u,\"output_mode\":%u,\"liveview_mirror\":%d,\"pseudo_color_mode\":%d,\"agc\":\"%s\",\"gamma\":%s,\"ffc\":%s,\"ffc_ready\":%s,\"capture_busy\":%s,"
        "\"nuc_active\":%s,\"nuc_table_loaded\":%s,\"nuc_phase\":%d,"
        "\"recording\":%s,\"shutter\":\"%s\",\"shutter_calibrating\":%s,\"saved\":%llu,\"skipped\":%llu,\"target\":%llu,\"reason\":\"%s\"}",
        g_liveview.running?"true":"false",g_fps,(unsigned)g_output_mode,g_liveview_mirror,pseudo_get_mode(),agc_mode_name(agc_mode_get()),gamma_is_enabled()?"true":"false",ffc_is_enabled()?"true":"false",
        ffc_table_is_ready()?"true":"false",(g_snapshot_writer.busy || g_ffc_raw_owner)?"true":"false",
        g_liveview.running && nuc_is_enabled() && !liveview_manual_calibration_busy()?"true":"false",
        g_liveview.running && nuc_table_is_loaded()?"true":"false",nuc_calibration_phase(),
        g_raw_recording.active?"true":"false",shutter,
        __atomic_load_n(&g_shutter_calibrating, __ATOMIC_ACQUIRE)?"true":"false",
        g_raw_recording.saved,g_raw_recording.skipped,g_raw_recording.target_frames,
        g_raw_recording.reason ? g_raw_recording.reason : "");
    pthread_mutex_unlock(&g_snapshot_writer.lock); liveview_control_unlock();
    return n<0 || (size_t)n>=capacity ? -1 : 0;
}

const char *liveview_remote_nuc(LIVEVIEW_NUC_ACTION action, void *raw)
{
    const char *error = NULL;
    liveview_control_lock();
    if (action == LIVEVIEW_NUC_CANCEL) {
        nuc_calibration_cancel();
    } else if (!g_liveview.running || g_liveview.stream[0].cap_exit) {
        error = "NUC_LIVEVIEW_REQUIRED";
    } else if (action == LIVEVIEW_NUC_START) {
        if (liveview_remote_capture_busy() || virtual_com_upload_busy() ||
            liveview_ffc_request_pending() || __atomic_load_n(&g_shutter_calibrating, __ATOMIC_ACQUIRE)) {
            error = "NUC_BUSY";
        } else {
            error = nuc_calibration_begin();
            if (!error) {
                if (gpio_shutter_open() != 0) {
                    nuc_calibration_cancel();
                    error = "NUC_SHUTTER_FAILED";
                } else {
                    liveview_sleep_ms(g_shutter_close_wait_ms);
                }
            }
        }
    } else if (action == LIVEVIEW_NUC_LOW || action == LIVEVIEW_NUC_HIGH) {
        error = nuc_calibration_capture(action == LIVEVIEW_NUC_HIGH, raw);
    } else {
        error = nuc_calibration_finish_point(action == LIVEVIEW_NUC_FINISH_HIGH);
    }
    liveview_control_unlock();
    return error;
}

const char *liveview_remote_tdc_capture(void *raw, float *sensor, float *lens)
{
	const char *error = NULL;
	liveview_control_lock();
	if (!g_liveview.running || g_liveview.stream[0].cap_exit)
		error = "TDC_LIVEVIEW_REQUIRED";
	else if (liveview_remote_capture_busy() || virtual_com_upload_busy() ||
	         liveview_ffc_request_pending() || __atomic_load_n(&g_shutter_calibrating, __ATOMIC_ACQUIRE))
		error = "TDC_BUSY";
	else if (gpio_shutter_get_state() != GPIO_SHUTTER_OPEN)
		error = "TDC_SHUTTER_CLOSED";
	else if (tdc_read_temperatures(sensor, lens) != 0)
		error = "TDC_TEMPERATURE_READ_FAILED";
	else if (liveview_request_raw_copy((UINTPTR)raw, TDC_RAW_BYTES, 1) != 0)
		error = "TDC_RAW_CAPTURE_FAILED";
	liveview_control_unlock();
	return error;
}

int liveview_remote_ffc(int shading)
{
    if (liveview_remote_capture_busy()) return -1;
    return shading?liveview_request_shading_calibration():liveview_request_ffc_test();
}
int liveview_remote_ffc_raw(LIVEVIEW_FFC_RAW_CAPTURE *capture)
{
    pthread_mutex_lock(&g_snapshot_writer.lock);
    int ready = raw_capture_start_check_locked(-1) == LIVEVIEW_RAW_START_OK;
    if (ready) g_ffc_raw_owner = capture;
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    if (!ready) return -1;
    capture->frame_bytes = SNAPSHOT_FRAME_BYTES;
    capture->width = RAW_ACTIVE_W;
    capture->height = RAW_ACTIVE_H;
    capture->frames = malloc(2U * LIVEVIEW_FFC_RAW_COUNT * capture->frame_bytes);
    if (!capture->frames) return -1;
    return liveview_request_ffc_operation(1, capture);
}
void liveview_release_ffc_raw(LIVEVIEW_FFC_RAW_CAPTURE *capture)
{
    free(capture->frames);
    capture->frames = NULL;
    pthread_mutex_lock(&g_snapshot_writer.lock);
    if (g_ffc_raw_owner == capture) g_ffc_raw_owner = NULL;
    pthread_mutex_unlock(&g_snapshot_writer.lock);
}
int liveview_remote_shutter(int open)
{
    int ret;
    liveview_control_lock(); ret=g_liveview.running ? liveview_manual_shutter_command(open) : -1;
    liveview_control_unlock(); return ret;
}
int liveview_remote_gamma(int enabled)
{
    int ret;
    liveview_control_lock();
    ret=g_liveview.running ? gamma_set_enabled(enabled) : -1;
    liveview_control_unlock(); return ret;
}

int liveview_read_gsk(uint16_t *value)
{
    int result = -1;

    liveview_control_lock();
    if (RESOLUTION_SET == ATTO_640)
        result = atto_gsk_read(value);
    liveview_control_unlock();
    return result;
}

int liveview_write_gsk(uint16_t value)
{
    int result = -1;

    liveview_control_lock();
    if (RESOLUTION_SET == ATTO_640 && !liveview_manual_calibration_busy())
        result = atto_gsk_write(value);
    liveview_control_unlock();
    return result;
}
static void raw_recording_toggle(int type,int frames)
{
    if (raw_recording_is_busy()) {
        liveview_remote_record_stop();
        return;
    }
    int result = liveview_remote_record_start(type,(unsigned)frames,0);
    if (result == LIVEVIEW_RAW_START_AGC_DISABLED)
        printf("AGC Output RAW unavailable: enable Histogram AGC or Weighted Mapping AGC\n");
    else if (result == LIVEVIEW_RAW_START_DENOISE_DISABLED)
        printf("Post Denoise RAW unavailable: enable RAW denoise\n");
    else if (result != LIVEVIEW_RAW_START_OK)
        printf("RAW recording unavailable: connect Toolkit Virtual COM and check the selected stage\n");
}

static int liveview_raw_type_menu_run(int selected_raw_type)
{
	int option;

	for (;;) {
		printf("----------------------------------------\n");
		printf("Select RAW type\n");
		printf("1. Original RAW\n");
		printf("2. Corrected RAW\n");
		printf("3. AGC output RAW\n");
		printf("4. DNS RAW (after denoise, before AGC)\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		option = liveview_read_option();
		if (option >= 1 && option <= 4) {
			return option - 1;
		}
		if (option == 0 || option == -1) {
			return selected_raw_type;
		}
		if (option != MENU_OPTION_REFRESH) {
			printf("Invalid option\n");
		}
	}
}

static int liveview_raw_recording_menu_run(void)
{
	static int selected_raw_type = 0;
	static int recording_frame_count = 30;
	static const char * const raw_type_names[] = {
		"Original RAW", "Corrected RAW", "AGC output RAW", "DNS RAW"
	};
	int option;

	for (;;) {
		printf("----------------------------------------\n");
		printf("Recording RAW\n");
		printf("1. Select RAW type\n");
		printf("2. Set recording image count\n");
		printf("3. Start / Stop recording\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("Selected: %s\n", raw_type_names[selected_raw_type]);
		printf("Target: %d images\n", recording_frame_count);
		raw_recording_print_status();
		printf("Transfer selected RAW to Toolkit PC only; frames may be skipped. Counts advance after PC saves and acknowledges.\n");
		printf("AGC output RAW requires CPU AGC. DNS RAW requires at least one RAW denoise filter.\n");

		option = liveview_read_option();
		switch (option) {
		case 1:
			if (raw_recording_is_busy()) {
				printf("Stop recording before changing RAW type\n");
				break;
			}
			selected_raw_type = liveview_raw_type_menu_run(selected_raw_type);
			break;
		case 2:
			if (raw_recording_is_busy()) {
				printf("Stop recording before changing image count\n");
				break;
			}
			printf("Enter recording image count (positive integer, q to cancel)\n");
			option = liveview_read_option();
			if (option > 0) {
				recording_frame_count = option;
			} else if (option != -1) {
				printf("Image count unchanged: enter a positive integer\n");
			}
			break;
		case 3:
			raw_recording_toggle(selected_raw_type, recording_frame_count);
			break;
		case 0:
		case -1:
			return 0;
		case MENU_OPTION_REFRESH:
			break;
		default:
			printf("Invalid option\n");
			break;
		}
	}
}

int liveview_menu_run(void)
{
	int option;
	int running = 1;
	int ret = 0;

	while (running) {
		printf("----------------------------------------\n");
		printf("Liveview menu\n");
		printf("1. Status\n");
		printf("2. Liveview control\n");
		printf("3. Shutter control\n");
		printf("4. Snapshot RAW\n");
		printf("5. Recording RAW\n");
		printf("6. Show current YUV statistics\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("Settings: CFG Setting -> Liveview setting\n");
		raw_recording_print_status();

		option = liveview_read_option();
		switch (option) {
		case 1:
			printf("Liveview: %s, output=%s, result=%d, shutter_fault=%s, fps=%u, startup_skip=%u, runtime_skip=%u\n",
			       liveview_is_running() ? "running" : "stopped",
			       video_output_mode_name(g_output_mode),
			       liveview_get_result(),
			       liveview_get_shutter_fault() ? "yes" : "no", g_fps,
			       g_startup_skip_frames, liveview_get_runtime_skip_frames());
			break;

		case 2:
			ret = liveview_control_menu_run();
			break;

		case 3:
			ret = liveview_shutter_control_menu_run();
			break;

		case 4:
			ret = liveview_request_snapshot();
			printf("Snapshot request %s\n", ret == 0 ? "ok" : "fail");
			break;

		case 5:
			ret = liveview_raw_recording_menu_run();
			break;

		case 6:
			ret = liveview_request_yuv_statistics();
			break;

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

	return ret;
}

void liveview_deinit(void)
{
	pthread_mutex_lock(&g_liveview_lifecycle_lock);
	if (!g_liveview.initialized) {
		goto exit;
	}

	liveview_stop_pipeline(&g_liveview);
	ffc_bind_test_callback(NULL);
    ffc_bind_shading_callback(NULL);
	gpio_shutter_set_failure_callback(NULL);
	g_liveview.initialized = 0;

exit:
	pthread_mutex_unlock(&g_liveview_lifecycle_lock);
}

