/**
	@brief Sample code of video liveview with thermal sensor.\n

	@file liveview.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/

#include "liveview.h"
#include "menu.h"
#include "frame_lease.h"
#include "vtemp_capture.h"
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
#include "hdal.h"
#include "vendor_videocapture.h"
#include "vendor_videoprocess.h"
#include "../Config/app_config.h"
#include "../Config/config_file.h"
#include "../Config/hardware_config.h"
#include "../Driver/I2C/i2c.h"
#include "vendor_isp.h"
#include "../Correction/BPR/bpr_table.h"
#include "../Correction/FFC/ffc.h"
#include "../Correction/NUC/nuc.h"
#include "../Correction/TDC/tdc.h"
#include "../Correction/TDC/tdc_files.h"
#include "../Enhancement/AGC/agc_histogram_p1_p99.h"
#include "../Enhancement/AGC/agc_mode.h"
#include "../Enhancement/AGC/agc_weighted.h"
#include "../Enhancement/Gamma/gamma.h"
#include "../ISP/videoproc/videoproc_isp.h"
#include "../Driver/GPIO/gpio_control.h"
#include "UVC/uvc_output.h"
#include "vendor_gfx.h"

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

#define CAP_OUT_FMT     (HD_VIDEO_PXLFMT_RAW16 | HD_VIDEO_PIX_PACK_LSB)
/* HDAL uses zero-based indices. Both output rates use CTL_SEN_MODE_2. */
#define ATTO640_MODE_60_FPS 1U
#define CA_WIN_NUM_W    32
#define CA_WIN_NUM_H    32
#define LA_WIN_NUM_W    32
#define LA_WIN_NUM_H    32

#define DEFAULT_STARTUP_SKIP_FRAMES   30
#define STARTUP_VCAP_STALL_MS         2000U
#define DEFAULT_SHUTTER_CLOSE_WAIT_MS 200
#define SHUTTER_CALIBRATION_PAUSED    1
#define SNAPSHOT_FRAME_BYTES          \
	((size_t)RAW_ACTIVE_W * RAW_ACTIVE_H * sizeof(UINT16))

#define VCAP_OUTPUT_DEPTH 3U
#define RAW_INPUT_SLOT_COUNT 2U
#define THERMAL_BUFFER_COUNT 14U
#define FFC_AVERAGE_FRAME_COUNT LIVEVIEW_FFC_RAW_COUNT
#define FFC_TEST_SAMPLE_COUNT   10U

#if (FFC_AVERAGE_FRAME_COUNT != 4U)
#error "FFC averaging currently supports exactly 4 frames"
#endif

/* Active image size stays fixed even when VCAP also receives VTEMP_D. */
#define SENSOR_MODE_W           640
#define SENSOR_MODE_H           480

_Static_assert(SENSOR_MODE_W == VTEMP_ACTIVE_WIDTH, "Incorrect VTEMP_D tail offset");
#define RAW_SIZE_W              SENSOR_MODE_W
#define RAW_SIZE_H              SENSOR_MODE_H
#define RAW_SCALE_PLANE_BYTES   (RAW_SIZE_W * RAW_SIZE_H)

#define VDO_SIZE_W      RAW_SIZE_W
#define VDO_SIZE_H      RAW_SIZE_H

/* Active columns begin at the left edge of each VCAP row. */
#define RAW_ACTIVE_X            0
#define RAW_ACTIVE_Y            0
#define RAW_ACTIVE_W            RAW_SIZE_W
#define RAW_ACTIVE_H            RAW_SIZE_H

_Static_assert(RAW_SIZE_W == TDC_RAW_WIDTH && RAW_SIZE_H == TDC_RAW_HEIGHT,
               "TDC table dimensions must match the NT533 RAW frame");

#define VIDEOCAP_ALG_FUNC 0//HD_VIDEOCAP_FUNC_AE | HD_VIDEOCAP_FUNC_AWB

static UINT32 g_fps = LIVEVIEW_MIN_UVC_FPS;
static int g_liveview_mirror = 1;

static UINT32 g_startup_skip_frames = DEFAULT_STARTUP_SKIP_FRAMES;
static UINT32 g_shutter_close_wait_ms = DEFAULT_SHUTTER_CLOSE_WAIT_MS;

static pthread_mutex_t g_raw_copy_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_raw_copy_cond = PTHREAD_COND_INITIALIZER;
static int g_raw_copy_pending, g_raw_copy_done, g_raw_copy_result;
typedef enum { RAW_COPY_NUC, RAW_COPY_TDC } RAW_COPY_SOURCE;
static RAW_COPY_SOURCE g_raw_copy_source;
static UINTPTR g_raw_copy_dst_va = 0;
static UINT32 g_raw_copy_size = 0;
static int g_manual_calibration_active = 0;
static int liveview_manual_calibration_busy(void)
{
    return __atomic_load_n(&g_manual_calibration_active, __ATOMIC_ACQUIRE);
}
static unsigned g_weighted_history_generation;
static unsigned g_correction_calibration_generation;
static int g_shutter_reschedule = 0;
///////////////////////////////////////////////////////////////////////////////

static int liveview_request_raw_copy(UINTPTR dst_va, UINT32 size, RAW_COPY_SOURCE source)
{
	struct timespec deadline;

	if (dst_va == 0 || size == 0) {
		return -1;
	}

	pthread_mutex_lock(&g_raw_copy_lock);
	if (__atomic_load_n(&g_raw_copy_pending, __ATOMIC_RELAXED)) {
		pthread_mutex_unlock(&g_raw_copy_lock);
		printf("raw copy request is busy\n");
		return -1;
	}

	g_raw_copy_dst_va = dst_va;
	g_raw_copy_size = size;
	g_raw_copy_source = source;
	g_raw_copy_result = -1;
	g_raw_copy_done = 0;
	__atomic_store_n(&g_raw_copy_pending, 1, __ATOMIC_RELEASE);

	clock_gettime(CLOCK_REALTIME, &deadline);
	deadline.tv_sec += 5;
	while (!g_raw_copy_done &&
	       pthread_cond_timedwait(&g_raw_copy_cond, &g_raw_copy_lock, &deadline) == 0) {}
	int result = g_raw_copy_result;
	if (!g_raw_copy_done)
		printf("raw copy request timeout\n");
	__atomic_store_n(&g_raw_copy_pending, 0, __ATOMIC_RELEASE);
	pthread_mutex_unlock(&g_raw_copy_lock);
	return result;
}

static int liveview_copy_next_raw(UINTPTR dst_va, UINT32 size)
{
	return liveview_request_raw_copy(dst_va, size, RAW_COPY_NUC);
}

static UINT64 liveview_get_time_ms(void)
{
	struct timespec ts;
	if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
	return (UINT64)ts.tv_sec * 1000U + (UINT64)ts.tv_nsec / 1000000U;
}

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

static HD_COMMON_MEM_POOL_INFO common_pool(UINT32 bytes, UINT32 count)
{
	return (HD_COMMON_MEM_POOL_INFO){
		.type = HD_COMMON_MEM_COMMON_POOL, .ddr_id = DDR_ID0,
		.blk_size = bytes, .blk_cnt = count
	};
}

#define VCAP_BLOCK_BYTES (DBGINFO_BUFSIZE() \
	+ VDO_CA_BUF_SIZE(CA_WIN_NUM_W, CA_WIN_NUM_H) \
	+ VDO_LA_BUF_SIZE(LA_WIN_NUM_W, LA_WIN_NUM_H) \
	+ VDO_RAW_BUFSIZE(VTEMP_POOL_WIDTH, RAW_SIZE_H, CAP_OUT_FMT))

static HD_RESULT mem_init(void)
{
	const UINT32 raw_bytes = VCAP_BLOCK_BYTES;
	const UINT32 yuv_bytes = DBGINFO_BUFSIZE()
		+ VDO_YUV_BUFSIZE(RAW_ACTIVE_W, RAW_ACTIVE_H, HD_VIDEO_PXLFMT_YUV420);

	HD_COMMON_MEM_INIT_CONFIG mem_cfg = { .pool_info = {
		/* Match the parallel capture sample: two capture blocks plus the output queue. */
		common_pool(raw_bytes, 2U + VCAP_OUTPUT_DEPTH + THERMAL_BUFFER_COUNT + RAW_INPUT_SLOT_COUNT),
		/* CFG loads later. Always reserve both mirror slots, including on restart. */
		common_pool(yuv_bytes, 6U + VPE_MIRROR_BUFFER_COUNT),
		/* Two TDC coefficient tables, two correction banks and GFX scratch. */
		common_pool(TDC_TABLE_BYTES, 5),
		/* IVE pseudo color: 256-byte Y LUT and tightly packed Y output. */
		common_pool(256, 1),
		common_pool(RAW_ACTIVE_W * RAW_ACTIVE_H, 1)
	} };
	return hd_common_mem_init(&mem_cfg);
}

static HD_RESULT mem_exit(void)
{
	return hd_common_mem_uninit();
}

///////////////////////////////////////////////////////////////////////////////

static HD_RESULT set_cap_cfg(HD_PATH_ID *p_video_cap_ctrl)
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

static HD_RESULT set_cap_param(HD_PATH_ID video_cap_path)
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

///////////////////////////////////////////////////////////////////////////////

static HD_RESULT set_proc_cfg(HD_PATH_ID *p_video_proc_ctrl, HD_DIM* p_max_dim, HD_OUT_ID _out_id)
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

static HD_RESULT liveview_bypass_initial_isp_tone(void)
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

///////////////////////////////////////////////////////////////////////////////

typedef struct {
	HD_COMMON_MEM_VB_BLK blk;
	UINTPTR pa, va;
} RAW_INPUT_SLOT;

typedef struct _VIDEO_LIVEVIEW {

	// (1)
	HD_PATH_ID cap_ctrl;
	HD_PATH_ID cap_path;


	// RAW pipeline worker state
	pthread_t  cap_thread_id;
	pthread_t  proc_thread_id;
	int stop_requested;
	volatile UINT32 cap_snap; /* Published RAW stage mask, or zero when idle. */

	// (2)
	HD_DIM  proc_max_dim;
	HD_PATH_ID proc_ctrl;
	HD_PATH_ID proc_path;
	FRAME_LEASE cap_lease, proc_lease;
	RAW_INPUT_SLOT raw_input_slots[RAW_INPUT_SLOT_COUNT];
	/* Only the RAW worker advances the staging slot. Completion identity
	 * belongs to the one submitted frame and is protected by g_raw_input_lock. */
	UINT32 raw_input_next_slot;
	UINT64 raw_input_timestamp, raw_input_count;

	UVC_OUTPUT uvc_output;

	RAW_INPUT_SLOT thermal_nuc_out;

	HD_COMMON_MEM_VB_BLK thermal_raw_scale_blk;
	UINTPTR thermal_raw_scale_pa;
	UINTPTR thermal_raw_scale_va;

	RAW_INPUT_SLOT thermal_tdc_out;

	HD_COMMON_MEM_VB_BLK thermal_k_frame_blk;
	UINTPTR thermal_k_frame_pa;
	UINTPTR thermal_k_frame_va;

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

	RAW_INPUT_SLOT thermal_ffc_out;
	/* Only the LUT worker may read this slot until the next loan. */
	RAW_INPUT_SLOT thermal_lut_source;
	HD_COMMON_MEM_VB_BLK thermal_ffc_b_plus_blk;
	UINTPTR thermal_ffc_b_plus_pa;
	UINTPTR thermal_ffc_b_plus_va;

	HD_COMMON_MEM_VB_BLK thermal_ffc_b_minus_blk;
	UINTPTR thermal_ffc_b_minus_pa;
	UINTPTR thermal_ffc_b_minus_va;

	HD_COMMON_MEM_VB_BLK thermal_nuc_ffc_minus_blk;
	UINTPTR thermal_nuc_ffc_minus_pa;
	UINTPTR thermal_nuc_ffc_minus_va;

	HD_COMMON_MEM_VB_BLK thermal_agc_histogram_p1_p99_out_blk;
	UINTPTR thermal_agc_histogram_p1_p99_out_pa;
	UINTPTR thermal_agc_histogram_p1_p99_out_va;
    UINTPTR raw_read_map_va;
    UINT32 raw_read_map_size;
    unsigned raw_history_generation, raw_correction_tag, raw_ffc_generation, raw_nuc_generation, raw_tdc_generation;
	AGC_WEIGHTED_WORKER *agc_weighted_worker;
	int corrected_q3; /* Current RAW worker frame, not the requested NUC switch. */
	UINT64 weighted_tone_revision;
	AGC_WEIGHTED_TONE weighted_tone;

} VIDEO_LIVEVIEW;

static inline int liveview_is_stopping(const VIDEO_LIVEVIEW *stream)
{
	return __atomic_load_n(&stream->stop_requested, __ATOMIC_RELAXED);
}

typedef struct {
	VIDEO_LIVEVIEW stream[1];
	int initialized;
	int running;
	int result;
	int common_inited;
	int mem_inited;
	unsigned modules_inited;
	int isp_inited;
	int thermal_frame_created;
	int module_open_attempted;
	int cap_thread_created;
	int proc_thread_created;
	int pseudo_started;
	int snapshot_writer_started;
	int cap_started;
	int proc_started;
} LIVEVIEW_CONTEXT;

typedef struct {
	pthread_t thread_id;
	pthread_mutex_t lock;
	pthread_cond_t cond;
	unsigned char *input_buffer;
	unsigned char *corrected_buffer;
	int corrected_q3;
	unsigned char *agc_output_buffer;
	UINT32 snapshot_id;
    uint32_t request_id, capture_id, link_session, stage_mask;
    UINT64 timestamp_us;
	int thread_created;
	int exit_requested;
	int pending;
	int busy;
} SNAPSHOT_WRITER;

enum { RAW_STAGE_COUNT = 3 };

/* Protected by g_snapshot_writer.lock. The RAW worker checks active
 * atomically before locking, then reserves input_buffer until PC ACK. */
static struct {
	int active, job, type;
	UINT64 started_ms;
	unsigned long long target_frames;
	unsigned long long saved, skipped, sequence;
	char path[160];
    uint32_t request_id, capture_id, link_session;
    UINT64 timestamp_us;
    int event_pending;
    int bpr_capture;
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
/* Pending operation: 0 idle, 1 reference capture, 2 shading calibration. */
static int g_ffc_test_pending = 0;
static int g_ffc_test_running = 0;
static int g_ffc_test_worker_active = 0;
static int g_ffc_test_result = -1;
static LIVEVIEW_FFC_RAW_CAPTURE *g_ffc_test_capture;
static int g_ffc_enable_after_test;
static int g_shutter_calibrating;

static HD_RESULT liveview_stop_pipeline(LIVEVIEW_CONTEXT *ctx);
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

static int liveview_ffc_request_pending(void)
{
	return __atomic_load_n(&g_ffc_test_pending, __ATOMIC_RELAXED);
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

static void liveview_set_ffc_test_worker_active(int active)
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

	__atomic_store_n(&stream->stop_requested, 1, __ATOMIC_RELAXED);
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

static HD_RESULT liveview_cap_release(VIDEO_LIVEVIEW *stream);

static HD_RESULT liveview_cap_pull(VIDEO_LIVEVIEW *stream,
	HD_VIDEO_FRAME *frame, INT32 wait_ms)
{
	HD_RESULT ret = frame_lease_pull(&stream->cap_lease, hd_videocap_pull_out_buf,
		stream->cap_path, frame, wait_ms);
	if (ret != HD_OK) return ret;
	/* Sample before preview rate limiting, calibration or early VCAP release. */
	if (vtemp_capture_frame(frame, VCAP_BLOCK_BYTES) != HD_OK) {
		printf("Invalid VCAP frame %ux%u, line offset %u\n",
		       (unsigned)frame->dim.w, (unsigned)frame->dim.h, (unsigned)frame->loff[0]);
		(void)liveview_cap_release(stream);
		liveview_request_fault_stop(stream, 0);
		return HD_ERR_NG;
	}
	return HD_OK;
}

static HD_RESULT liveview_cap_release(VIDEO_LIVEVIEW *stream)
{
	HD_RESULT ret = frame_lease_release(&stream->cap_lease,
		hd_videocap_release_out_buf, stream->cap_path);
	if (ret != HD_OK) {
		liveview_request_fault_stop(stream, 0);
		printf("VCAP release failed=%d; retaining frame\n", ret);
	}
	return ret;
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


static void liveview_on_shutter_failure(void)
{
	liveview_request_shutter_fault_stop(&g_liveview.stream[0]);
}

static int liveview_bpr_capture_active(void)
{
	return __atomic_load_n(&g_raw_recording.bpr_capture, __ATOMIC_ACQUIRE);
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
		g_shutter_reschedule = 0;
		__atomic_store_n(&g_manual_calibration_active, 1, __ATOMIC_RELEASE);
		if (shutter_calibration_enabled) {
			printf("Automatic shutter calibration paused for %s calibration\n",
			       calibration_name);
		}
	} else {
		g_shutter_reschedule = 1;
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

/* Only the RAW worker owns the deadline. Setters ask it to reschedule
 * under the same lock used to commit a shutter cycle. */
static int liveview_prepare_shutter_interval(UINT64 *next_ms)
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

typedef struct {
	const uint16_t *data;
	UINT32 stride;
	int temporary;
	RAW_INPUT_SLOT *correction;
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

static HD_RESULT raw_cpu_read_fixed(const HD_VIDEO_FRAME *frame, RAW_CPU_READ *read,
	UINTPTR pa, UINTPTR va, UINT32 plane_height, int sync_from_device)
{
	const UINT32 row_bytes = RAW_SIZE_W * sizeof(uint16_t);
	if (pa != frame->phy_addr[0] || !va || read->stride != row_bytes || plane_height != RAW_SIZE_H)
		return HD_ERR_NG;
	read->data = (const uint16_t *)va;
	return sync_from_device ? hd_common_mem_cache_sync((void *)va, row_bytes * RAW_SIZE_H,
		HD_COMMON_MEM_DMA_FROM_DEVICE) : HD_OK;
}

typedef enum {
	RAW_CPU_READ_DMA,
	RAW_CPU_PATCH,
	/* Valid only for AGC on the same frame immediately after successful BPR. */
	RAW_CPU_AFTER_BPR
} RAW_CPU_ACCESS;

static HD_RESULT raw_cpu_open(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame,
	RAW_CPU_READ *read, RAW_CPU_ACCESS access)
{
	const int patch = access == RAW_CPU_PATCH;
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

	/* Read only the address pair for the matching buffer. AGC output
	 * is still owned by the CPU; correction output was written by DMA. */
	const HD_COMMON_MEM_VB_BLK block = frame->blk;
	if (block) {
		/* A correction slot on loan belongs to the LUT worker. */
		if (access != RAW_CPU_READ_DMA && block == stream->thermal_lut_source.blk) return HD_ERR_NG;
		if (block == stream->thermal_agc_histogram_p1_p99_out_blk) {
			if (access != RAW_CPU_READ_DMA) return HD_ERR_NG;
			return raw_cpu_read_fixed(frame, read, stream->thermal_agc_histogram_p1_p99_out_pa,
				stream->thermal_agc_histogram_p1_p99_out_va, plane_height, 0);
		}
		if (block == stream->thermal_ffc_out.blk) read->correction = &stream->thermal_ffc_out;
		else if (block == stream->thermal_nuc_out.blk) read->correction = &stream->thermal_nuc_out;
		else if (block == stream->thermal_tdc_out.blk) read->correction = &stream->thermal_tdc_out;
		/* BPR already synchronized this fixed plane. No DMA writer runs
		 * between BPR and AGC. VCAP below gets a fresh cached mapping. */
		if (read->correction)
			return raw_cpu_read_fixed(frame, read, read->correction->pa,
				read->correction->va, plane_height, access != RAW_CPU_AFTER_BPR);
	}

	HD_RESULT ret = raw_cpu_unmap(stream);
	if (ret != HD_OK) return ret;
	UINTPTR map_pa = block ? hd_common_mem_blk2pa(block) : 0;
	if (!map_pa) map_pa = frame->phy_addr[0];
	if (frame->phy_addr[0] < map_pa) return HD_ERR_NG;
	UINTPTR offset = frame->phy_addr[0] - map_pa;
	UINT64 plane_size = (UINT64)stride * plane_height;
	if ((frame->phy_addr[0] & 1U) || (offset & 1U) || offset > UINT_MAX || plane_size > UINT_MAX - offset)
		return HD_ERR_NG;
	UINT32 map_size = (UINT32)(plane_size + offset);
	/* Sparse VCAP writes use a noncached map only for this lease. */
	UINTPTR va = (UINTPTR)hd_common_mem_mmap(patch ?
		HD_COMMON_MEM_MEM_TYPE_NONCACHE : HD_COMMON_MEM_MEM_TYPE_CACHE, map_pa, map_size);
	if (!va || va == (UINTPTR)-1) return HD_ERR_NG;
	stream->raw_read_map_va = va;
	stream->raw_read_map_size = map_size;
	ret = patch ? HD_OK : hd_common_mem_cache_sync((void *)va, map_size, HD_COMMON_MEM_DMA_FROM_DEVICE);
	if (ret != HD_OK) {
		raw_cpu_unmap(stream);
		return ret;
	}
	read->temporary = 1;
	read->data = (const uint16_t *)(va + offset);
	return HD_OK;
}

static HD_RESULT raw_cpu_read_open(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame,
	RAW_CPU_READ *read)
{
	return raw_cpu_open(stream, frame, read, RAW_CPU_READ_DMA);
}

static HD_RESULT raw_cpu_read_close(VIDEO_LIVEVIEW *stream, const RAW_CPU_READ *read)
{
	return read->temporary ? raw_cpu_unmap(stream) : HD_OK;
}

static const uint16_t *raw_active_row(const RAW_CPU_READ *read, UINT32 y)
{
	return (const uint16_t *)((const uint8_t *)read->data +
		(size_t)(RAW_ACTIVE_Y + y) * read->stride) + RAW_ACTIVE_X;
}

static void copy_active_rows(const RAW_CPU_READ *read, unsigned char *dst)
{
	const size_t row_bytes = RAW_ACTIVE_W * sizeof(uint16_t);
	if (read->stride == row_bytes) {
		memcpy(dst, raw_active_row(read, 0), SNAPSHOT_FRAME_BYTES);
		return;
	}
	for (UINT32 y = 0; y < RAW_ACTIVE_H; ++y)
		memcpy(dst + (size_t)y * row_bytes, raw_active_row(read, y), row_bytes);
}

static int copy_active_raw_frame(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *frame,
	unsigned char *dst, size_t dst_size, int repair_copy)
{
	RAW_CPU_READ read;
	if (!dst || dst_size < SNAPSHOT_FRAME_BYTES || (repair_copy && ((UINTPTR)dst & 1U)) ||
	    raw_cpu_read_open(stream, frame, &read) != HD_OK)
		return -1;
	copy_active_rows(&read, dst);
	if (raw_cpu_read_close(stream, &read) != HD_OK) return -1;
	/* Preserve Original and calibration RAW without feeding repaired values
	 * into the live correction pipeline. Only the packed copy is modified. */
	if (repair_copy) bpr_apply((uint16_t *)dst, RAW_ACTIVE_W);
	return 0;
}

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
		if (!dirty.count) return HD_OK;
		/* Publish the edited span in one call before GFX or slot reuse.
		 * Fixed correction planes have cache-line-aligned 1280-byte rows. */
		UINTPTR start = map.correction->va + (size_t)dirty.first * map.stride;
		return hd_common_mem_cache_sync((void *)start, dirty.count * map.stride,
			HD_COMMON_MEM_DMA_TO_DEVICE);
	}
	__sync_synchronize();
	return raw_cpu_read_close(stream, &map);
}

static int snapshot_get_next_id(UINT32 *id)
{
    if (!id || g_snapshot_count==UINT_MAX) return -1;
    *id=g_snapshot_count++; return 0;
}

static const char *raw_stage_name(int stage)
{
    static const char *const names[RAW_STAGE_COUNT] = {"original", "corrected", "agc"};
    return stage >= 0 && stage < RAW_STAGE_COUNT ? names[stage] : "unknown";
}
static int snapshot_write_job(UINT32 id)
{
    unsigned char *const buffers[RAW_STAGE_COUNT] = {
        g_snapshot_writer.input_buffer, g_snapshot_writer.corrected_buffer,
        g_snapshot_writer.agc_output_buffer
    };
    static const char *const tags[RAW_STAGE_COUNT] = {"input", "corrected", "agc_output"};
    for (int stage = 0; stage < RAW_STAGE_COUNT; ++stage) {
        if (!(g_snapshot_writer.stage_mask & (1U<<stage))) continue;
        char filename[128];
        snprintf(filename,sizeof(filename),"snapshot_%04u_%s_raw16_%ux%u.raw",id,
            stage == 1 && g_snapshot_writer.corrected_q3 ? "corrected_x8" : tags[stage],RAW_ACTIVE_W,RAW_ACTIVE_H);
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
		__atomic_store_n(&g_raw_recording.active, 0, __ATOMIC_RELEASE);
		g_raw_recording.reason = reason;
        g_raw_recording.event_pending=1;
        pthread_cond_signal(&g_snapshot_writer.cond);
		printf("RAW recording stopped: %s; saved=%llu, skipped=%llu%s\n",
			reason, g_raw_recording.saved, g_raw_recording.skipped,
			g_raw_recording.job ? "; finishing current file" : "");
	}
}

/* Finish before reporting completion so a new capture or file upload can start. */
static void raw_recording_finish_bpr_locked(void)
{
	if (!g_raw_recording.bpr_capture || g_raw_recording.active)
		return;
	__atomic_store_n(&g_raw_recording.bpr_capture, 0, __ATOMIC_RELEASE);
}

static int raw_recording_transfer_pending(void)
{
	int pending;
	pthread_mutex_lock(&g_snapshot_writer.lock);
	pending = g_raw_recording.job;
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	return pending;
}

/* Reserve before producing an optional RAW12 image. Busy is also the
 * start gate for new snapshots/recordings while this frame is prepared. */
static unsigned raw_recording_reserve(int bpr_bypassed)
{
	if (!__atomic_load_n(&g_raw_recording.active, __ATOMIC_ACQUIRE)) return 0;
	unsigned stage_mask = 0;
	pthread_mutex_lock(&g_snapshot_writer.lock);
	/* A new recording may have arrived after this frame was processed. */
	if (!g_raw_recording.active || g_raw_recording.bpr_capture != bpr_bypassed) goto done;
	if (bpr_bypassed && gpio_shutter_get_state() != GPIO_SHUTTER_OPEN) {
		raw_recording_stop_locked("Shutter closed during BPR capture");
		goto done;
	}
	if (g_snapshot_writer.busy) {
		g_raw_recording.skipped++;
		goto done;
	}
	g_snapshot_writer.busy = 1;
	stage_mask = 1U << (unsigned)g_raw_recording.type;
done:
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	return stage_mask;
}

static void raw_recording_cancel_reservation(void)
{
	pthread_mutex_lock(&g_snapshot_writer.lock);
	g_snapshot_writer.busy = 0;
	pthread_mutex_unlock(&g_snapshot_writer.lock);
}

/* VCAP owner only, before releasing any source buffer. No disk I/O here. */
static void raw_recording_queue(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *input,
	HD_VIDEO_FRAME *corrected, HD_VIDEO_FRAME *agc, int repair_original)
{
	pthread_mutex_lock(&g_snapshot_writer.lock);
	if (!g_raw_recording.active) goto cancel; /* STOP during frame preparation. */
	const HD_VIDEO_FRAME *selected = g_raw_recording.type == 0 ? input :
		(g_raw_recording.type == 1 ? corrected : agc);
	if (!selected) {
		raw_recording_stop_locked(g_raw_recording.type == 2 ?
			"AGC Output RAW unavailable during recording" : "selected RAW output unavailable");
		goto cancel;
	}
	if (copy_active_raw_frame(stream, selected, g_snapshot_writer.input_buffer,
				SNAPSHOT_FRAME_BYTES, g_raw_recording.type == 0 && repair_original) != 0) {
		raw_recording_stop_locked("RAW copy failed");
		goto cancel;
	}
	snprintf(g_raw_recording.path, sizeof(g_raw_recording.path),
		"frame_%06llu_t%llums_%s_raw16_%ux%u.raw",
		g_raw_recording.sequence++,
		(unsigned long long)(liveview_get_time_ms() - g_raw_recording.started_ms),
		g_raw_recording.type == 0 ? "original" :
			(g_raw_recording.type == 1 ? (stream->corrected_q3 ? "corrected_x8" : "corrected") : "agc_output"),
		RAW_ACTIVE_W, RAW_ACTIVE_H);
	g_raw_recording.timestamp_us=selected->timestamp;
	g_raw_recording.job = 1;
	g_snapshot_writer.pending = 1;
	pthread_cond_signal(&g_snapshot_writer.cond);
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	return;
cancel:
	g_snapshot_writer.busy = 0;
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
        int recording,ret;
        char event[384];
        pthread_mutex_lock(&g_snapshot_writer.lock);
        while (!g_snapshot_writer.pending && !g_raw_recording.event_pending && !g_snapshot_writer.exit_requested)
            pthread_cond_wait(&g_snapshot_writer.cond,&g_snapshot_writer.lock);
        if (!g_snapshot_writer.pending) {
            if (g_raw_recording.event_pending) {
                raw_recording_finish_bpr_locked();
                record_event_json(event,sizeof(event)); request_id=g_raw_recording.request_id;
                g_raw_recording.event_pending=0;
                pthread_mutex_unlock(&g_snapshot_writer.lock);
                virtual_com_event(request_id,event); continue;
            }
            pthread_mutex_unlock(&g_snapshot_writer.lock); break;
        }
        recording=g_raw_recording.job; id=g_snapshot_writer.snapshot_id;
        request_id=recording?g_raw_recording.request_id:g_snapshot_writer.request_id;
        g_snapshot_writer.pending=0;
        pthread_mutex_unlock(&g_snapshot_writer.lock);
        if (recording) ret=raw_recording_send(request_id);
        else ret=snapshot_write_job(id);
        pthread_mutex_lock(&g_snapshot_writer.lock);
        if (recording) {
            g_raw_recording.job=0;
            if (!ret) {
                if (++g_raw_recording.saved >= g_raw_recording.target_frames)
                    raw_recording_stop_locked("requested image count reached");
            } else if (ret != VCOM_RAW_RETRY) {
                const char *reason = raw_recording_transfer_error(ret);
                raw_recording_stop_locked(reason);
                /* The in-flight frame can fail after a Stop request. */
                g_raw_recording.reason = reason;
            }
            raw_recording_finish_bpr_locked();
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

static void snapshot_writer_free_buffers(void)
{
	free(g_snapshot_writer.agc_output_buffer);
	free(g_snapshot_writer.corrected_buffer);
	free(g_snapshot_writer.input_buffer);
	g_snapshot_writer.agc_output_buffer = NULL;
	g_snapshot_writer.corrected_buffer = NULL;
	g_snapshot_writer.input_buffer = NULL;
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
	if (g_snapshot_writer.input_buffer == NULL ||
	    g_snapshot_writer.corrected_buffer == NULL ||
	    g_snapshot_writer.agc_output_buffer == NULL) {
		printf("allocate snapshot writer buffers fail\n");
		snapshot_writer_free_buffers();
		return -1;
	}

	g_snapshot_writer.exit_requested = 0;
	g_snapshot_writer.pending = 0;
	g_snapshot_writer.busy = 0;
	ret = pthread_create(&g_snapshot_writer.thread_id, NULL,
			     snapshot_writer_thread, NULL);
	if (ret != 0) {
		printf("create snapshot_writer_thread failed=%d\n", ret);
		snapshot_writer_free_buffers();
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
	pthread_mutex_unlock(&g_snapshot_writer.lock);

	snapshot_writer_free_buffers();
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
	HD_VIDEO_FRAME *p_final_frame,
	HD_VIDEO_FRAME *p_agc_output_frame, int repair_original)
{
	UINT32 snapshot_id;
	const unsigned available = 3U | (p_agc_output_frame ? 4U : 0U);
	const unsigned stages = g_snapshot_writer.stage_mask & available;

    if (!stages) {
        snapshot_writer_cancel_request(); return -1;
    }
	if (snapshot_get_next_id(&snapshot_id) != 0) {
		snapshot_writer_cancel_request();
		return -1;
	}
	if ((stages & 1U) && copy_active_raw_frame(stream, p_input_frame,
				  g_snapshot_writer.input_buffer,
				  SNAPSHOT_FRAME_BYTES, repair_original) != 0) {
		printf("snapshot input frame copy fail\n");
		snapshot_writer_cancel_request();
		return -1;
	}
	if ((stages & 2U) && copy_active_raw_frame(stream, p_final_frame,
				  g_snapshot_writer.corrected_buffer,
				  SNAPSHOT_FRAME_BYTES, 0) != 0) {
		printf("snapshot corrected frame copy fail\n");
		snapshot_writer_cancel_request();
		return -1;
	}
	if ((stages & 4U) &&
	    copy_active_raw_frame(stream, p_agc_output_frame,
				  g_snapshot_writer.agc_output_buffer,
				  SNAPSHOT_FRAME_BYTES, 0) != 0) {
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
    g_snapshot_writer.corrected_q3 = stream->corrected_q3;
    g_snapshot_writer.timestamp_us=p_input_frame->timestamp;
	g_snapshot_writer.stage_mask = stages;
	g_snapshot_writer.pending = 1;
	pthread_cond_signal(&g_snapshot_writer.cond);
	pthread_mutex_unlock(&g_snapshot_writer.lock);

	printf("Snapshot %04u copied; Virtual COM transfer queued, AGC output=%s\n",
	       snapshot_id, p_agc_output_frame ? "yes" : "no");
	return 0;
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

typedef enum {
	THERMAL_ZERO,
	THERMAL_UNITY_GAIN,
	THERMAL_SCALE_PLANE,
	THERMAL_GFX_OUTPUT
} THERMAL_BUFFER_INIT;

typedef struct {
	HD_COMMON_MEM_VB_BLK *blk;
	UINTPTR *pa, *va;
	const char *name;
	THERMAL_BUFFER_INIT init;
} THERMAL_BUFFER;

/* Bind both allocation and cleanup to the same stream-owned handles. */
static void thermal_frame_buffers(VIDEO_LIVEVIEW *stream, THERMAL_BUFFER *buffers)
{
#define THERMAL_FRAME(field, init) \
	{ &stream->thermal_##field##_blk, &stream->thermal_##field##_pa, \
	  &stream->thermal_##field##_va, #field, init }
#define THERMAL_SLOT(field) \
	{ &stream->thermal_##field.blk, &stream->thermal_##field.pa, \
	  &stream->thermal_##field.va, #field, THERMAL_GFX_OUTPUT }
	const THERMAL_BUFFER fixed[] = {
		THERMAL_SLOT(tdc_out),
		THERMAL_FRAME(k_frame, THERMAL_UNITY_GAIN),
		THERMAL_FRAME(b_plus, THERMAL_ZERO),
		THERMAL_FRAME(b_minus, THERMAL_ZERO),
		THERMAL_FRAME(nuc_minus, THERMAL_ZERO),
		THERMAL_FRAME(nuc_plus, THERMAL_ZERO),
		THERMAL_SLOT(nuc_out),
		THERMAL_FRAME(raw_scale, THERMAL_SCALE_PLANE),
		THERMAL_FRAME(ffc_b_minus, THERMAL_ZERO),
		THERMAL_FRAME(ffc_b_plus, THERMAL_ZERO),
		THERMAL_FRAME(nuc_ffc_minus, THERMAL_ZERO),
		THERMAL_SLOT(ffc_out),
		THERMAL_SLOT(lut_source),
		THERMAL_FRAME(agc_histogram_p1_p99_out, THERMAL_ZERO),
	};
#undef THERMAL_SLOT
#undef THERMAL_FRAME
	_Static_assert(sizeof(fixed) / sizeof(fixed[0]) == THERMAL_BUFFER_COUNT,
		"RAW pool must match the thermal buffer list");
	memcpy(buffers, fixed, sizeof(fixed));
	for (UINT32 i = 0; i < RAW_INPUT_SLOT_COUNT; ++i) {
		RAW_INPUT_SLOT *slot = &stream->raw_input_slots[i];
		buffers[THERMAL_BUFFER_COUNT + i] = (THERMAL_BUFFER){
			&slot->blk, &slot->pa, &slot->va, "RAW input", THERMAL_ZERO
		};
	}
}

static HD_RESULT init_thermal_frame_buffer(const THERMAL_BUFFER *buffer, UINT32 blk_size)
{
	/* Publish each successful step so Stop can unwind a partial initialization. */
	HD_COMMON_MEM_VB_BLK blk = hd_common_mem_get_block(HD_COMMON_MEM_COMMON_POOL, blk_size, DDR_ID0);
	if (!blk || blk == HD_COMMON_MEM_VB_INVALID_BLK) {
		printf("get %s block failed\n", buffer->name);
		return HD_ERR_NG;
	}
	*buffer->blk = blk;
	*buffer->pa = hd_common_mem_blk2pa(blk);
	if (!*buffer->pa) {
		printf("blk2pa %s failed\n", buffer->name);
		return HD_ERR_NG;
	}
	void *va = hd_common_mem_mmap(HD_COMMON_MEM_MEM_TYPE_CACHE, *buffer->pa, blk_size);
	if (!va || (UINTPTR)va == (UINTPTR)-1) {
		printf("mmap %s failed\n", buffer->name);
		return HD_ERR_NG;
	}
	*buffer->va = (UINTPTR)va;

	if (buffer->init == THERMAL_SCALE_PLANE) {
		_Static_assert(RAW_SCALE_PLANE_BYTES <= VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT),
			"RAW scale allocation must hold the factor plane");
		memset(va, 16, RAW_SCALE_PLANE_BYTES);
		return hd_common_mem_cache_sync(va, RAW_SCALE_PLANE_BYTES, HD_COMMON_MEM_DMA_TO_DEVICE);
	}
	if (buffer->init == THERMAL_UNITY_GAIN) {
		UINT32 *gain = va;
		for (UINT32 i = 0; i < blk_size / sizeof(*gain); ++i)
			gain[i] = (NUC_GAIN_ONE << 16) | NUC_GAIN_ONE;
	} else if (buffer->init == THERMAL_ZERO) {
		memset(va, 0, blk_size);
	}
	/* The GFX output is overwritten in full before its first read. */
	return hd_common_mem_flush_cache(va, blk_size);
}

static HD_RESULT init_thermal_frame(VIDEO_LIVEVIEW *p_stream)
{
	const UINT32 blk_size = VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT);
	THERMAL_BUFFER buffers[THERMAL_BUFFER_COUNT + RAW_INPUT_SLOT_COUNT];

	thermal_frame_buffers(p_stream, buffers);
	for (UINT32 i = 0; i < THERMAL_BUFFER_COUNT + RAW_INPUT_SLOT_COUNT; ++i) {
		HD_RESULT ret = init_thermal_frame_buffer(&buffers[i], blk_size);
		if (ret != HD_OK) {
			printf("init thermal buffer %u (%s) failed=%d\n", i, buffers[i].name, ret);
			return ret;
		}
	}
	p_stream->agc_weighted_worker = agc_weighted_worker_start(RAW_SIZE_W, RAW_SIZE_H);
	if (!p_stream->agc_weighted_worker) {
		printf("start RAW AGC LUT worker failed\n");
		return HD_ERR_NG;
	}
	p_stream->weighted_tone_revision = 0;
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
	const UINT32 blk_size = VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT);
	THERMAL_BUFFER buffers[THERMAL_BUFFER_COUNT + RAW_INPUT_SLOT_COUNT];

	if (p_stream->raw_input_timestamp || p_stream->raw_input_count) {
		printf("RAWALL input still pending; retain thermal buffers\n");
		return HD_ERR_NG;
	}
	HD_RESULT ret = raw_cpu_unmap(p_stream);
	if (ret != HD_OK) return ret;

	agc_weighted_worker_stop(p_stream->agc_weighted_worker);
	p_stream->agc_weighted_worker = NULL;
	thermal_frame_buffers(p_stream, buffers);
	for (UINT32 i = 0; i < THERMAL_BUFFER_COUNT + RAW_INPUT_SLOT_COUNT; ++i) {
		const THERMAL_BUFFER *buffer = &buffers[i];
		ret = release_thermal_frame_buffer(buffer->va, buffer->blk, blk_size, buffer->name);
		if (ret != HD_OK) return ret;
		*buffer->pa = 0;
	}
	return HD_OK;
}

static void skip_vcap_frame(VIDEO_LIVEVIEW *stream, UINT32 skip_cnt)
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

/* Start acquires a prefix of this list. Stop unwinds it in reverse order,
 * retaining the failed step and its dependencies for a subsequent retry. */
static const struct {
	const char *name;
	HD_RESULT (*init)(void);
	HD_RESULT (*uninit)(void);
} pipeline_modules[] = {
	{ "videocap", hd_videocap_init, hd_videocap_uninit },
	{ "videoproc", hd_videoproc_init, hd_videoproc_uninit },
	{ "videoenc", hd_videoenc_init, hd_videoenc_uninit },
	{ "gfx", hd_gfx_init, hd_gfx_uninit },
};

static HD_RESULT init_module(unsigned *count)
{
	while (*count < sizeof(pipeline_modules) / sizeof(pipeline_modules[0])) {
		HD_RESULT ret = pipeline_modules[*count].init();
		if (ret != HD_OK) {
			printf("init %s failed=%d\n", pipeline_modules[*count].name, ret);
			return ret;
		}
		++*count;
	}
	return HD_OK;
}

static HD_RESULT exit_module(unsigned *count)
{
	while (*count) {
		unsigned i = *count - 1U;
		HD_RESULT ret = pipeline_modules[i].uninit();
		if (ret != HD_OK) {
			printf("uninit %s failed=%d; retry Stop\n", pipeline_modules[i].name, ret);
			return ret;
		}
		*count = i;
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
	ret = set_proc_cfg(&p_stream->proc_ctrl, p_proc_max_dim, (HD_OUT_ID)HD_VIDEOPROC_0_CTRL);
	if (ret != HD_OK) {
		printf("set proc-cfg fail=%d\n", ret);
		return ret;
	}
	if ((ret = hd_videocap_open(HD_VIDEOCAP_IN(g_thermal_pipeline_id, 0), HD_VIDEOCAP_OUT(g_thermal_pipeline_id, 0), &p_stream->cap_path)) != HD_OK)
		return ret;
	if ((ret = hd_videoproc_open(HD_VIDEOPROC_0_IN_0, HD_VIDEOPROC_0_OUT_0, &p_stream->proc_path)) != HD_OK)
		return ret;

	return uvc_output_open(&p_stream->uvc_output,
		RAW_ACTIVE_W, RAW_ACTIVE_H, g_fps, g_thermal_pipeline_id);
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

	close_ret = uvc_output_close(&p_stream->uvc_output);
	if (close_ret != HD_OK) return close_ret;
	CLOSE_PATH(p_stream->cap_path, hd_videocap_close, "videocap");
	CLOSE_PATH(p_stream->proc_path, hd_videoproc_close, "videoproc");
#undef CLOSE_PATH

	return ret;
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

static int liveview_poll_corrections(UINT64 *tdc_next_update_ms)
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
    LIVEVIEW_FFC_RAW_CAPTURE *capture)
{
    UINT32 *sum = calloc((size_t)RAW_ACTIVE_W * RAW_ACTIVE_H, sizeof(*sum));
    UINT32 frame;
    if (!sum) return NULL;
    if (capture && (!capture->frames || capture->frame_bytes != SNAPSHOT_FRAME_BYTES ||
                    frames > LIVEVIEW_FFC_RAW_COUNT)) goto done;
    liveview_sync_ffc_upstream();
    for (frame = 0; frame < frames && !liveview_is_stopping(stream); ++frame) {
        HD_VIDEO_FRAME captured = {0}, tdc_frame = {0}, nuc_frame = {0};
        HD_VIDEO_FRAME *current = &captured;
        HD_RESULT status = liveview_cap_pull(stream, &captured, 1000);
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
        HD_RESULT released = liveview_cap_release(stream);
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

static int liveview_wait_shutter(VIDEO_LIVEVIEW *stream, UINT64 switched_ms)
{
    UINT64 now = liveview_get_time_ms();
    UINT64 elapsed = switched_ms && now >= switched_ms ? now - switched_ms : 0;
    if (elapsed < g_shutter_close_wait_ms)
        liveview_sleep_ms(g_shutter_close_wait_ms - (UINT32)elapsed);
    return liveview_drain_shutter_queue(stream);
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
    const UINT16 *open_raw, int test_mode)
{
    const UINT64 opened_ms = liveview_get_time_ms();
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
    if (liveview_wait_shutter(stream, opened_ms) != 0) result = -1;
    if (result == 0) bpr_publish_runtime(pending);
    else bpr_discard_table(pending);
    if (opened_ms && computed_ms >= opened_ms)
        printf("FFC after reopen: processing=%llu ms, settle=%u ms, result=%d\n",
               (unsigned long long)(computed_ms - opened_ms), g_shutter_close_wait_ms, result);
    return result;
}

static int liveview_run_shading_calibration(VIDEO_LIVEVIEW *stream,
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
	if (gpio_shutter_open() != 0 || liveview_wait_shutter(stream, liveview_get_time_ms()) != 0)
		goto done;
	printf("Shading: capture uniform blackbody, 32 frames (NUC on, FFC bypassed)\n");
	sum = liveview_collect_ffc_sum(stream, 32U, NULL);
	if (!sum) goto done;
	open_raw = liveview_ffc_average(sum, 32U);
	free(sum);
	sum = NULL;
	if (!open_raw || gpio_shutter_close() != 0 ||
	    liveview_wait_shutter(stream, liveview_get_time_ms()) != 0) goto done;
	printf("Shading: capture closed shutter, 32 frames (same NUC/TDC)\n");
	sum = liveview_collect_ffc_sum(stream, 32U, NULL);
	if (gpio_shutter_open() != 0) goto done;
	shutter_touched = 0;
	if (liveview_finish_shutter(stream, sum, open_raw, 0) != 0) goto done;
	printf("Shading calibration complete. Enable ffc_shading_enable in Shutter / FFC setting.\n");
	result = 0;
done:
    /* Includes parameter changes after a failed acquisition. */
    __atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
	if (shutter_touched) {
		if (gpio_shutter_open() != 0) result = -1;
		else if (liveview_wait_shutter(stream, liveview_get_time_ms()) != 0) result = -1;
	}
	free(open_raw);
	free(sum);
	pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);
	return result;
}

static int liveview_run_shutter_calibration_cycle(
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

	if (liveview_wait_shutter(p_stream0, liveview_get_time_ms()) == 0)
		sum = liveview_collect_ffc_sum(p_stream0, FFC_AVERAGE_FRAME_COUNT, capture);

	/* Always try to reopen, even if the queue drain or capture failed. */
	if (gpio_shutter_open() != 0) {
		printf("Shutter calibration open shutter fail\n");
	} else {
		if (capture) capture->shutter_reopened = 1;
		shutter_result = liveview_finish_shutter(p_stream0, sum, NULL, test_mode);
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

static void raw_cpu_output_frame(HD_VIDEO_FRAME *out, const HD_VIDEO_FRAME *in,
	HD_COMMON_MEM_VB_BLK blk, UINTPTR pa)
{
	*out = *in;
	out->phy_addr[0] = pa;
	out->blk = blk;
	out->loff[0] = RAW_SIZE_W * sizeof(uint16_t);
	out->ph[0] = RAW_SIZE_H;
}

static int liveview_prepare_agc_lut(
	VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *input, int input_patched, HD_VIDEO_FRAME *output,
	const RAW_INPUT_SLOT *slot, HD_VIDEO_FRAME *scaled_input, int capture_raw,
	const AGC_WEIGHTED_PARAMS *params, const AGC_HISTOGRAM_P1_P99_PARAMS *histogram_params,
	const AGC_WEIGHTED_LUT **lut)
{
	const UINT32 output_stride = RAW_SIZE_W * sizeof(uint16_t);
	RAW_CPU_READ read;

	if (!stream->agc_weighted_worker || !slot->va || !slot->pa || !slot->blk ||
	    raw_cpu_open(stream, input, &read, input_patched ? RAW_CPU_AFTER_BPR : RAW_CPU_READ_DMA) != HD_OK)
		return AGC_HISTOGRAM_P1_P99_STATUS_INVALID_ARGUMENT;

	/* A pending export still needs the original correction descriptor.
	 * Temporary VCAP mappings must never escape raw_cpu_read_close(). */
	AGC_ISP_PREVIEW preview = {
		.pixels = (uint16_t *)slot->va,
		.input_q3 = stream->corrected_q3,
		.lend_input = !capture_raw && read.correction && !stream->cap_lease.held
	};
	const int use_lut = params || histogram_params;
	int status;
	if (use_lut) {
		status = agc_lut_worker_update_frame(stream->agc_weighted_worker, read.data, read.stride,
			params, histogram_params, lut, &preview);
	} else {
		/* AGC Off with display NR. No LUT job or AGC export for this path. */
		status = agc_pack_unmapped_preview(stream->agc_weighted_worker, read.data,
			read.stride, preview.pixels, preview.input_q3);
		preview.ready = status == 0;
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
			status = agc_lut_pack_preview(stream->agc_weighted_worker, read.data,
				read.stride, pixels, &(*lut)->tone);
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

/* Protected by g_raw_input_lock. Only the RAW worker prepares/submits slots.
 * Prepare N+1 while RAWALL reads N, then drain N immediately before pushing
 * N+1. At most one input is submitted, so no extra SDK queue depth is assumed. */
static int raw_input_pending_locked(const VIDEO_LIVEVIEW *stream)
{
    return stream->raw_input_timestamp || stream->raw_input_count;
}

static HD_RESULT raw_input_begin(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *input)
{
    HD_RESULT ret = HD_ERR_NG;
    pthread_mutex_lock(&g_raw_input_lock);
    if (!liveview_is_stopping(stream) && !raw_input_pending_locked(stream) &&
        (input->timestamp || input->count)) {
        stream->raw_input_timestamp = input->timestamp;
        stream->raw_input_count = input->timestamp ? 0 : input->count;
        stream->raw_input_next_slot = (stream->raw_input_next_slot + 1U) % RAW_INPUT_SLOT_COUNT;
        ret = HD_OK;
    }
    pthread_mutex_unlock(&g_raw_input_lock);
    return ret;
}

/* Called after a rejected push or after VideoProc has stopped successfully. */
static void raw_input_cancel(VIDEO_LIVEVIEW *stream)
{
    pthread_mutex_lock(&g_raw_input_lock);
    stream->raw_input_timestamp = stream->raw_input_count = 0;
    pthread_cond_broadcast(&g_raw_input_cond);
    pthread_mutex_unlock(&g_raw_input_lock);
}

/* Both workers joined and RAWALL stopped successfully before this is called. */
static void raw_input_reset_after_stop(VIDEO_LIVEVIEW *stream)
{
    raw_input_cancel(stream);
    stream->raw_input_next_slot = 0;
}

/* Match the VideoProc output before letting RAW reuse the input. */
static void raw_input_complete(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *output)
{
    pthread_mutex_lock(&g_raw_input_lock);
    if (stream->raw_input_timestamp ? output->timestamp == stream->raw_input_timestamp :
        stream->raw_input_count && output->count == stream->raw_input_count) {
        stream->raw_input_timestamp = stream->raw_input_count = 0;
        pthread_cond_broadcast(&g_raw_input_cond);
    }
    pthread_mutex_unlock(&g_raw_input_lock);
}

static HD_RESULT raw_input_wait(VIDEO_LIVEVIEW *stream)
{
    struct timespec deadline;
    int wait_ret = 0;
    pthread_mutex_lock(&g_raw_input_lock);
    int pending = raw_input_pending_locked(stream);
    if (!pending || liveview_is_stopping(stream)) {
        pthread_mutex_unlock(&g_raw_input_lock);
        return pending ? HD_ERR_NG : HD_OK;
    }
    if (clock_gettime(CLOCK_REALTIME, &deadline) != 0) {
        pthread_mutex_unlock(&g_raw_input_lock);
        return HD_ERR_NG;
    }
    deadline.tv_nsec += 500000000L;
    if (deadline.tv_nsec >= 1000000000L) { deadline.tv_sec++; deadline.tv_nsec -= 1000000000L; }
    while (raw_input_pending_locked(stream) && !liveview_is_stopping(stream) && wait_ret == 0)
        wait_ret = pthread_cond_timedwait(&g_raw_input_cond, &g_raw_input_lock, &deadline);
    pending = raw_input_pending_locked(stream);
    pthread_mutex_unlock(&g_raw_input_lock);
    return pending ? HD_ERR_NG : HD_OK;
}

static HD_RESULT raw_input_drain(VIDEO_LIVEVIEW *stream)
{
    HD_RESULT ret = raw_input_wait(stream);
    if (ret != HD_OK && !liveview_is_stopping(stream)) {
        printf("RAWALL completion not confirmed; retaining RAW input buffers and stopping\n");
        liveview_request_fault_stop(stream, 0);
    }
    return ret;
}

/* The RAW worker holds g_manual_calibration_lock through programming and submission. */
static HD_RESULT liveview_program_weighted_tone(VIDEO_LIVEVIEW *stream, const AGC_WEIGHTED_LUT *lut)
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
        agc_mode_set(mode);
    }
    pthread_mutex_unlock(&g_manual_calibration_lock);
    return ret;
}

static HD_RESULT liveview_apply_agc_request(VIDEO_LIVEVIEW *stream)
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
static void liveview_recover_agc_failure(VIDEO_LIVEVIEW *stream)
{
    agc_weighted_worker_reset(stream->agc_weighted_worker);
    if (raw_input_drain(stream) != HD_OK || liveview_is_stopping(stream)) return;
    if (liveview_commit_agc_mode(stream, AGC_MODE_OFF) != HD_OK) {
        printf("AGC recovery: tone restore failed; drop frame and retry AGC\n");
        return;
    }
    printf("AGC recovery: restored ISP tone, runtime AGC off; failed frame dropped (CFG unchanged)\n");
}

static void liveview_service_raw_copy(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *frame, int repair_copy)
{
	if (!__atomic_load_n(&g_raw_copy_pending, __ATOMIC_ACQUIRE))
		return;

	pthread_mutex_lock(&g_raw_copy_lock);
	if (__atomic_load_n(&g_raw_copy_pending, __ATOMIC_RELAXED) && !g_raw_copy_done) {
		/* NUC detects defects from this capture. Only TDC uses the active BPR table. */
		const int tdc = g_raw_copy_source == RAW_COPY_TDC;
		g_raw_copy_result = tdc && gpio_shutter_get_state() != GPIO_SHUTTER_OPEN
			? -1 : copy_active_raw_frame(stream, frame, (unsigned char *)g_raw_copy_dst_va,
				g_raw_copy_size, tdc && repair_copy);
		g_raw_copy_done = 1;
		pthread_cond_signal(&g_raw_copy_cond);
	}
	pthread_mutex_unlock(&g_raw_copy_lock);
}

typedef struct {
	UINT64 next_us;
	UINT64 previous_us;
	UINT32 period_us;
	int capture_clock;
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

/* Sample one in seven RAW attempts to cover both detail-filter phases.
 * Record successful submissions only. No printing or blocking on the RAW
 * thread; the menu copies the latest eight samples before formatting. */
enum { RAW_PROFILE_SAMPLES = 8, RAW_PROFILE_STAGES = 6 };
typedef struct {
    UINT64 us[RAW_PROFILE_SAMPLES][RAW_PROFILE_STAGES];
    unsigned count, next;
} RAW_PROFILE;
static RAW_PROFILE g_raw_profile;
static pthread_mutex_t g_raw_profile_lock = PTHREAD_MUTEX_INITIALIZER;

static UINT64 raw_profile_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts)) return 0;
    return (UINT64)ts.tv_sec * 1000000U + ts.tv_nsec / 1000U;
}

static void raw_profile_record(const UINT64 *times)
{
    if (!times[0]) return;
    for (unsigned i = 0; i < RAW_PROFILE_STAGES; ++i)
        if (times[i+1] < times[i]) return;
    if (pthread_mutex_trylock(&g_raw_profile_lock) != 0) return;
    RAW_PROFILE *p = &g_raw_profile;
    for (unsigned i = 0; i < RAW_PROFILE_STAGES; ++i)
        p->us[p->next][i] = times[i+1] - times[i];
    p->next = (p->next + 1U) % RAW_PROFILE_SAMPLES;
    if (p->count < RAW_PROFILE_SAMPLES) ++p->count;
    pthread_mutex_unlock(&g_raw_profile_lock);
}

static void raw_profile_print(void)
{
    pthread_mutex_lock(&g_raw_profile_lock);
    RAW_PROFILE p = g_raw_profile;
    pthread_mutex_unlock(&g_raw_profile_lock);
    if (!p.count) return;
    static const char *const labels[] = {"pull", "correct", "display", "export", "drain", "submit"};
    printf("RAW %u samples, mean/peak us:", p.count);
    for (unsigned i = 0; i < RAW_PROFILE_STAGES; ++i) {
        UINT64 sum = 0, peak = 0;
        for (unsigned j = 0; j < p.count; ++j) {
            UINT64 dt = p.us[j][i];
            sum += dt;
            if (dt > peak) peak = dt;
        }
        printf(" %s=%llu/%llu", labels[i], (unsigned long long)(sum/p.count),
            (unsigned long long)peak);
    }
    printf("\n");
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
	if (liveview_vcap_rate_skip(rate, &vcap_video_frame, bpr_bypassed || manual_calibration ||
	    __atomic_load_n(&g_raw_copy_pending, __ATOMIC_ACQUIRE))) {
		pthread_mutex_unlock(&g_manual_calibration_lock);
		return liveview_cap_release(p_stream0) == HD_OK;
	}

	const int bpr_active = !bpr_bypassed && bpr_cpu_active();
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
		if (apply_ffc && ffc_state.has_b_plus && nuc_has_negative_offset())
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

	/* A disabled or pass-through stage leaves current_frame at the last
	 * available plane. Repair there, including Q3, before any AGC read. */
	if (bpr_active && liveview_apply_bpr(p_stream0, current_frame) != HD_OK) {
		printf("CPU BPR could not access or synchronize the live frame\n");
		liveview_request_fault_stop(p_stream0, 0);
		goto release_vcap_frame;
	}
	/* When every correction passed through, VCAP itself is already repaired. */
	const int repair_original = bpr_active && current_frame != &vcap_video_frame;

    /* Corrected RAW is also the input to AGC or the display scale pass. */
    p_stream0->corrected_q3 = !manual_calibration && nuc_enabled;
    snapshot_final_frame = current_frame;
    AGC_MODE agc_mode = agc_mode_get();
    const int agc_enabled = agc_mode != AGC_MODE_OFF;
    /* Snapshot one preset for the whole frame. A calibration frame must never
     * seed the history used by the next live preview. */
    const unsigned nr = manual_calibration || bpr_bypassed ?
        TEMPORAL_NR_OFF : app_config_temporal_nr_strength();
    agc_lut_set_temporal_nr(p_stream0->agc_weighted_worker, nr);
    if (agc_enabled || nr) {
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
	if (agc_enabled || nr) {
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

release_vcap_frame:
	if (record_stages) raw_recording_cancel_reservation();
	if (correction_lock_held) {
		pthread_mutex_unlock(&g_manual_calibration_lock);
	}
	if (p_stream0->cap_lease.held) liveview_cap_release(p_stream0);
	return 0;
}

static void *raw_pipeline_thread(void *arg)
{
	VIDEO_LIVEVIEW* p_stream0 = (VIDEO_LIVEVIEW *)arg;
	UINT64 tdc_next_update_ms = 0;
	UINT64 next_shutter_ms = 0;
	VCAP_RATE_LIMIT rate = liveview_vcap_rate_init(g_fps);
	int startup_ffc_pending;

	// Skip unstable frames once when the liveview pipeline starts.
	printf("startup skip %u frame ++\r\n", g_startup_skip_frames);
	skip_vcap_frame(p_stream0, g_startup_skip_frames);
	printf("startup skip %u frame --\r\n", g_startup_skip_frames);

	/* Prepare TDC before the first FFC reference and before streaming RAW. */
	pthread_mutex_lock(&g_manual_calibration_lock);
	if (!liveview_is_stopping(p_stream0) && !g_manual_calibration_active &&
	    tdc_update_correction_table() == HD_OK) {
		tdc_next_update_ms = liveview_get_time_ms() + (UINT64)tdc_get_interval_sec() * 1000U;
	}
	pthread_mutex_unlock(&g_manual_calibration_lock);

	startup_ffc_pending = ffc_is_startup_enabled();
	while (!liveview_is_stopping(p_stream0)) {
		const int paused = liveview_prepare_shutter_interval(&next_shutter_ms);
		const int requested = !paused && liveview_ffc_request_pending();
		int force_ffc = 0;
		int operation = 0;
		LIVEVIEW_FFC_RAW_CAPTURE *capture = NULL;
		int result;

		/* Explicit requests take priority. Otherwise publish TDC before
		 * deciding whether the shutter must refresh its reference. */
		if (!requested) {
			int refresh = liveview_poll_corrections(&tdc_next_update_ms);
			force_ffc = startup_ffc_pending || refresh;
			const int due = !paused && (force_ffc ||
				(next_shutter_ms && liveview_get_time_ms() >= next_shutter_ms));
			if (!due) {
				/* VCAP paces successful frames. Back off only on failure. */
				if (!liveview_process_live_frame(p_stream0, &rate, 1))
					usleep(100);
				continue;
			}
		}

		/* Finish the current PC file without starting another transfer.
		 * Leave explicit requests queued until we can service them. */
		if (raw_recording_transfer_pending()) {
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
				pthread_mutex_lock(&g_snapshot_writer.lock);
				raw_recording_stop_locked("shutter calibration failed");
				pthread_mutex_unlock(&g_snapshot_writer.lock);
				liveview_request_fault_stop(p_stream0, 0);
				break;
			}
		}
		if (result == 0) startup_ffc_pending = 0;
		if (requested || result == 0) next_shutter_ms = 0;
		usleep(100);
	}

	pthread_mutex_lock(&g_snapshot_writer.lock);
	raw_recording_stop_locked("RAW pipeline stopped");
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	liveview_set_ffc_test_worker_active(0);
	return 0;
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

static void *display_pipeline_thread(void *arg)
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
		if (!host_session) {
			/* RAW completion and VideoProc release still run with only CDC open. */
			if (liveview_proc_release(stream) != HD_OK) break;
			if (liveview_retire_mirrored_jpeg(stream, &pending) != HD_OK) break;
			continue;
		}

		HD_VIDEO_FRAME *mirrored = NULL;
		HD_VIDEO_FRAME *display = &proc_frame;
		int separate_output = 0;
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
		int color_result = PseudoColor_YUV420(display);
		if (liveview_retire_mirrored_jpeg(stream, &pending) != HD_OK) break;
		if (color_result != 0) {
			printf("PseudoColor YUV processing failed; frame dropped\n");
		} else {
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
		if (mirrored && liveview_release_mirrored_frame(stream, mirrored) != HD_OK) break;
		if (liveview_proc_release(stream) != HD_OK) break;
	}

	/* Stop stops JPEG and VPE before returning any still-reserved buffers. */
	return NULL;
}

static void liveview_apply_startup_sensor(void)
{
	for (unsigned i = 0; i < ATTO_SENSOR_COUNT; ++i) {
		uint16_t previous, actual;
		int requested = app_config_startup_sensor(i);
		const char *label = atto_sensor_specs[i].label;

		if (requested < 0)
			continue;
		if (atto_sensor_read(i, &previous)) {
			printf("Startup %s 0x%04X skipped: read failed\n", label, (unsigned)requested);
			continue;
		}
		int result = atto_sensor_write(i, (uint16_t)requested, LIVEVIEW_CAPTURE_FPS);
		if (result == ATTO_RESTORE_FAILED) {
			printf("Startup %s restore failed. Restart Liveview.\n", label);
			break;
		}
		if (!result) {
			printf("Startup %s applied: 0x%04X\n", label, (unsigned)requested);
		} else if (!atto_sensor_write(i, previous, LIVEVIEW_CAPTURE_FPS)) {
			printf("Startup %s 0x%04X failed; restored 0x%04X\n",
			       label, (unsigned)requested, (unsigned)previous);
		} else if (!atto_sensor_read(i, &actual)) {
			printf("Startup %s 0x%04X failed; restore of 0x%04X failed, readback 0x%04X\n",
			       label, (unsigned)requested, (unsigned)previous, (unsigned)actual);
		} else {
			printf("Startup %s 0x%04X failed; restore of 0x%04X could not be verified\n",
			       label, (unsigned)requested, (unsigned)previous);
		}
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

	ret = init_module(&ctx->modules_inited);
	if (ret != HD_OK) goto exit;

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

	if (bpr_disable_isp() != 0) {
		printf("Cannot disable ISP DPC for CPU BPR\n");
		ret = HD_ERR_NG;
		goto exit;
	}
	if (bpr_load_table() != 0)
		printf("No static BPR points: missing or invalid %s\n", BPR_DPC_PATH);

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

	ctx->thermal_frame_created = 1;
	ret = init_thermal_frame(&stream[0]);
	if (ret != HD_OK) {
		printf("init thermal frame failed\n");
		goto exit;
	}
	nuc_bind_runtime(stream[0].thermal_k_frame_va,
			 stream[0].thermal_b_plus_va,
			 stream[0].thermal_b_minus_va,
			 VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT),
			 &nuc_layout);
	nuc_bind_capture_callback(liveview_copy_next_raw);
	nuc_bind_calibration_state_callback(
		liveview_on_manual_calibration_state);
	fprintf(stderr, "[BOOT-D2] NUC init begin\n");
	int nuc_status = nuc_init_table();
	fprintf(stderr, "[BOOT-D2] NUC returned %d; FFC bind begin\n", nuc_status);
	ffc_bind_runtime(stream[0].thermal_ffc_b_plus_va,
					 stream[0].thermal_ffc_b_minus_va,
			 VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT));
	fprintf(stderr, "[BOOT-D2] FFC bind returned; FFC init begin\n");
	int ffc_status = ffc_init_table();
	fprintf(stderr, "[BOOT-D2] FFC init returned %d; TDC init begin\n", ffc_status);
	ret = init_thermal_TDC_mem();
	fprintf(stderr, "[BOOT-D2] TDC init returned %d\n", (int)ret);
	if (ret != HD_OK) {
		printf("init thermal mem failed\n");
		goto exit;
	}

	fprintf(stderr, "[BOOT-D2] APP config begin\n");
	ret = app_config_load();
	fprintf(stderr, "[BOOT-D2] APP config returned %d\n", (int)ret);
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

	// set videocap parameter
	ret = set_cap_param(stream[0].cap_path);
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
	 * Start with tone bypassed until the RAW worker submits the first
	 * fitted AGC curve at the frame boundary. Runtime Off
	 * restores the original ISP settings without restarting Liveview.
	 */
	memset(&g_agc_baseline_tone, 0, sizeof(g_agc_baseline_tone));
	g_agc_baseline_tone.id = g_thermal_pipeline_id;
	g_agc_baseline_valid = vendor_isp_get_iq(
		IQT_ITEM_TONE_PARAM, &g_agc_baseline_tone) == HD_OK;
	agc_mode_begin_session();
	ret = liveview_bypass_initial_isp_tone();
	if (ret != HD_OK) {
		printf("%s: Tone Curve bypass unavailable; "
		       "disable AGC for this Liveview run\n",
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

	if (g_liveview_mirror) {
		ret = vpe_mirror_start(RAW_ACTIVE_W, RAW_ACTIVE_H,
			DBGINFO_BUFSIZE() + VDO_YUV_BUFSIZE(RAW_ACTIVE_W,
				RAW_ACTIVE_H, HD_VIDEO_PXLFMT_YUV420));
		if (ret != HD_OK) goto exit;
	}
	/* Pseudo_Uninit can also retry a partial allocation failure. */
	ctx->pseudo_started = 1;
	ret = Pseudo_Init(RAW_ACTIVE_W * RAW_ACTIVE_H);
	if (ret != HD_OK) {
		printf("Pseudo init failed=%d\n", ret);
		goto exit;
	}
	printf("Pseudo color mode=%d (%s)\n", pseudo_get_mode(),
	       pseudo_mode_name(pseudo_get_mode()));

	// start video_liveview modules (main)
	ret = hd_videocap_start(stream[0].cap_path);
	if (ret != HD_OK) {
		printf("videocap start failed=%d\n", ret);
		goto exit;
	}
	ctx->cap_started = 1;

	/* Apply sensor overrides after mode initialization, before RAW processing and startup FFC. */
	liveview_apply_startup_sensor();

	ret = hd_videoproc_start(stream[0].proc_path);
	if (ret != HD_OK) {
		printf("videoproc start failed=%d\n", ret);
		goto exit;
	}
	ctx->proc_started = 1;

	/* Sensor mode startup may have reloaded IQ settings. */
	if (bpr_disable_isp() != 0) {
		printf("ISP DPC still enabled after VCAP start\n");
		ret = HD_ERR_NG;
		goto exit;
	}

	// wait thermal stable
	sleep(2);
	ret = uvc_output_start(&stream[0].uvc_output);
	if (ret != HD_OK) {
		printf("UVC output start failed=%d\n", ret);
		goto exit;
	}

	/* Start the workers once capture, VideoProc and UVC are ready. */
	ret = pthread_create(&stream[0].proc_thread_id, NULL, display_pipeline_thread, &stream[0]);
	if (ret != 0) {
		printf("create display_pipeline_thread failed\n");
		goto exit;
	}
	ctx->proc_thread_created = 1;

	pthread_mutex_lock(&g_raw_profile_lock);
	memset(&g_raw_profile, 0, sizeof(g_raw_profile));
	pthread_mutex_unlock(&g_raw_profile_lock);
	liveview_set_ffc_test_worker_active(1);
	ret = pthread_create(&stream[0].cap_thread_id, NULL, raw_pipeline_thread, &stream[0]);
	if (ret != 0) {
		liveview_set_ffc_test_worker_active(0);
		printf("create raw_pipeline_thread failed\n");
		goto exit;
	}
	ctx->cap_thread_created = 1;

	ctx->running = 1;
	printf("Thermal UVC liveview started.\n");
	return 0;

exit:
	ctx->result = ret;
	liveview_stop_pipeline(ctx);
	return -1;
}

static HD_RESULT liveview_stop_pipeline(LIVEVIEW_CONTEXT *ctx)
{
	VIDEO_LIVEVIEW *stream = ctx->stream;
	HD_RESULT ret;

	nuc_calibration_cancel();
	pthread_mutex_lock(&g_snapshot_writer.lock);
	raw_recording_stop_locked("Liveview stopped");
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	ctx->running = 0; /* Retained resources block Start until cleanup succeeds. */
	__atomic_store_n(&stream[0].stop_requested, 1, __ATOMIC_RELAXED);
    pthread_mutex_lock(&g_raw_input_lock);
    pthread_cond_broadcast(&g_raw_input_cond);
    pthread_mutex_unlock(&g_raw_input_lock);
	uvc_output_request_stop(&stream[0].uvc_output);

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
	ret = vtemp_capture_stop();
	if (ret != HD_OK) { printf("VTEMP_D unmap failed=%d; retry Stop\n", ret); goto failed; }
    ret = uvc_output_stop(&stream[0].uvc_output);
    if (ret != HD_OK) { printf("UVC output stop failed=%d; retry Stop\n", ret); goto failed; }
	ret = vpe_mirror_stop();
	if (ret != HD_OK) {
		printf("VPE cleanup failed=%d; retain buffers, retry Liveview Stop\n", ret);
		goto failed;
	}
    ret = frame_lease_release(&stream[0].proc_lease, hd_videoproc_release_out_buf, stream[0].proc_path);
    if (ret != HD_OK) { printf("RAWALL frame retained; retry Stop\n"); goto failed; }
    ret = frame_lease_release(&stream[0].cap_lease, hd_videocap_release_out_buf, stream[0].cap_path);
    if (ret != HD_OK) { printf("VCAP frame retained; retry Stop\n"); goto failed; }
	if (ctx->pseudo_started) {
		ret = Pseudo_Uninit();
		if (ret != HD_OK) {
			printf("Pseudo uninit failed=%d; retry Stop\n", ret);
			goto failed;
		}
		ctx->pseudo_started = 0;
	}
	if (ctx->snapshot_writer_started) {
		snapshot_writer_stop();
		ctx->snapshot_writer_started = 0;
	}


	if (ctx->cap_started) {
		ret = hd_videocap_stop(stream[0].cap_path);
		if (ret != HD_OK) { printf("videocap stop failed=%d; retry Stop\n", ret); goto failed; }
		ctx->cap_started = 0;
	}
	if (ctx->proc_started) {
		ret = hd_videoproc_stop(stream[0].proc_path);
		if (ret != HD_OK) { printf("videoproc stop failed=%d; retry Stop\n", ret); goto failed; }
		ctx->proc_started = 0;
	}
	/* A timeout/Stop wakeup alone never makes a RAW input safe to reuse. */
	raw_input_reset_after_stop(&stream[0]);

	if (ctx->module_open_attempted) {
		ret = close_module(&stream[0]);
		if (ret != HD_OK) { printf("close module failed=%d; retry Stop\n", ret); goto failed; }
		ctx->module_open_attempted = 0;
	}

	nuc_bind_capture_callback(NULL);
	nuc_bind_calibration_state_callback(NULL);
	bpr_clear_table();
	nuc_bind_runtime(0, 0, 0, 0, NULL);
	ffc_bind_runtime(0, 0, 0);
	pthread_mutex_lock(&g_raw_copy_lock);
	if (__atomic_load_n(&g_raw_copy_pending, __ATOMIC_RELAXED) && !g_raw_copy_done) {
		g_raw_copy_result = -1;
		g_raw_copy_done = 1;
		pthread_cond_signal(&g_raw_copy_cond);
	}
	pthread_mutex_unlock(&g_raw_copy_lock);
	pthread_mutex_lock(&g_shutter_calibration_lock);
	pthread_mutex_lock(&g_manual_calibration_lock);
	__atomic_store_n(&g_manual_calibration_active, 0, __ATOMIC_RELEASE);
	g_shutter_reschedule = 0;
	pthread_mutex_unlock(&g_manual_calibration_lock);
	pthread_mutex_unlock(&g_shutter_calibration_lock);

	if (ctx->thermal_frame_created) {
		ret = exit_thermal_frame(&stream[0]);
		if (ret != HD_OK) { printf("exit thermal frame failed=%d; retry Stop\n", ret); goto failed; }
		ctx->thermal_frame_created = 0;
	}
	ret = exit_TDC_mem();
	if (ret != HD_OK) {
		printf("exit TDC mem failed=%d; retry Stop\n", ret);
		goto failed;
	}

	ret = exit_module(&ctx->modules_inited);
	if (ret != HD_OK) goto failed;

	if (ctx->isp_inited) {
		ret = vendor_isp_uninit();
		if (ret != HD_OK) {
			printf("vendor_isp_uninit failed=%d; retry Stop\n", ret);
			goto failed;
		}
		ctx->isp_inited = 0;
	}

	if (ctx->mem_inited) {
		ret = mem_exit();
		if (ret != HD_OK) {
			printf("mem exit failed=%d; retry Stop\n", ret);
			goto failed;
		}
		ctx->mem_inited = 0;
	}

	if (ctx->common_inited) {
		ret = hd_common_uninit();
		if (ret != HD_OK) {
			printf("common uninit failed=%d; retry Stop\n", ret);
			goto failed;
		}
		ctx->common_inited = 0;
	}

	memset(stream, 0, sizeof(ctx->stream));
	return HD_OK;

failed:
	ctx->result = ret;
	return ret;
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

	if (g_liveview.common_inited || g_liveview.mem_inited) {
		printf("Previous pipeline cleanup incomplete; retry Stop first\n");
		ret = -1;
		goto exit;
	}
	ret = liveview_start_pipeline(&g_liveview);

exit:
	pthread_mutex_unlock(&g_liveview_lifecycle_lock);
	return ret;
}

int liveview_stop(void)
{
	pthread_mutex_lock(&g_liveview_lifecycle_lock);
	int result = g_liveview.initialized ? liveview_stop_pipeline(&g_liveview) : HD_OK;
	pthread_mutex_unlock(&g_liveview_lifecycle_lock);
	return result;
}

int liveview_restart(void)
{
	int ret;

	pthread_mutex_lock(&g_liveview_lifecycle_lock);
	if (!g_liveview.initialized || liveview_stop_is_requested()) {
		ret = -1;
		goto exit;
	}

	ret = liveview_stop_pipeline(&g_liveview);
	if (ret != HD_OK) goto exit;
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
	return g_liveview.running && !liveview_is_stopping(&g_liveview.stream[0]);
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
	if (g_liveview.running && !liveview_is_stopping(&g_liveview.stream[0])) {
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
			int changed = bpr_is_enabled() != !!enabled;
			ret = g_raw_recording.bpr_capture ? -1 : bpr_set_enabled(enabled);
			/* The active coordinates may change even if Runtime BPR stays active. */
			if (ret == 0 && changed)
				__atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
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

void liveview_set_runtime_bpr_enabled(int enabled)
{
	/* Change the plan between frames, never in the middle of a shutter set. */
	pthread_mutex_lock(&g_manual_calibration_lock);
	if (bpr_runtime_is_enabled() != !!enabled) {
		bpr_set_runtime_enabled(enabled);
		__atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
	}
	pthread_mutex_unlock(&g_manual_calibration_lock);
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
		g_shutter_reschedule = 1;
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
	if (!virtual_com_ready() || !g_liveview.running || liveview_is_stopping(&g_liveview.stream[0]) ||
	    !g_snapshot_writer.thread_created || g_snapshot_writer.exit_requested)
		return LIVEVIEW_RAW_START_UNAVAILABLE;
	if (virtual_com_upload_busy() || liveview_manual_calibration_busy() ||
	    g_snapshot_writer.busy || g_raw_recording.active || g_raw_recording.job ||
	    g_raw_recording.bpr_capture || g_ffc_raw_owner)
		return LIVEVIEW_RAW_START_BUSY;
	if (stage == 2 && agc_mode_get() == AGC_MODE_OFF)
		return LIVEVIEW_RAW_START_AGC_DISABLED;
	return LIVEVIEW_RAW_START_OK;
}
int liveview_remote_snapshot(int stage,uint32_t request_id)
{
    if (stage < -1 || stage >= RAW_STAGE_COUNT) return LIVEVIEW_RAW_START_INVALID;
    liveview_control_lock();
    pthread_mutex_lock(&g_snapshot_writer.lock);
    int ret = raw_capture_start_check_locked(stage);
    if (ret == LIVEVIEW_RAW_START_OK) {
        g_snapshot_writer.busy=1;
        g_snapshot_writer.request_id=request_id;
        g_snapshot_writer.capture_id=virtual_com_capture_id();
        g_snapshot_writer.link_session=virtual_com_session();
        g_snapshot_writer.stage_mask = stage < 0 ? (1U << RAW_STAGE_COUNT) - 1U : 1U << (unsigned)stage;
        __atomic_store_n(&g_liveview.stream[0].cap_snap,g_snapshot_writer.stage_mask,__ATOMIC_RELEASE);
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
	if (!liveview_fps_supported(fps)) {
		printf("FPS must be 30 or 60\n");
		return -1;
	}

	g_fps = fps;
	return 0;
}

unsigned int liveview_get_fps(void)
{
	return g_fps;
}

void liveview_set_startup_skip_frames(unsigned int frame_count)
{
	g_startup_skip_frames = frame_count;
}

unsigned int liveview_get_startup_skip_frames(void)
{
	return g_startup_skip_frames;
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

		option = menu_read_option();
		switch (option) {
		case 1:
			ret = liveview_start();
			printf("Liveview start %s\n", ret == 0 ? "ok" : "fail");
			break;

		case 2:
			ret = liveview_stop();
			if (ret == HD_OK) printf("Liveview stopped\n");
			else printf("Liveview cleanup incomplete (%d); retry Stop\n", ret);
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

		option = menu_read_option();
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
	busy = g_raw_recording.active || g_raw_recording.job;
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	return busy;
}

static void raw_recording_print_status(void)
{
	UINT64 elapsed;
	pthread_mutex_lock(&g_snapshot_writer.lock);
	elapsed = g_raw_recording.started_ms ? liveview_get_time_ms() - g_raw_recording.started_ms : 0;
	printf("RAW Recording: %s, saved=%llu/%llu, skipped=%llu",
		g_raw_recording.active ? "Recording" : (g_raw_recording.job ? "Stopping" : "Stopped"),
		g_raw_recording.saved, g_raw_recording.target_frames, g_raw_recording.skipped);
	if (g_raw_recording.active) printf(", elapsed=%llu s", (unsigned long long)(elapsed / 1000));
	printf("\n");
	if (!g_raw_recording.active && g_raw_recording.reason)
		printf("Last stop: %s\n", g_raw_recording.reason);
	printf("Output: PC Virtual COM\n");
	pthread_mutex_unlock(&g_snapshot_writer.lock);
}
static int liveview_record_start(int stage,unsigned frames,uint32_t request_id,int bpr_capture)
{
    if (stage < 0 || stage >= RAW_STAGE_COUNT || !frames || frames > 1000000U) return LIVEVIEW_RAW_START_INVALID;
    liveview_control_lock();
    if (bpr_capture && pthread_mutex_trylock(&g_shutter_calibration_lock) != 0) {
        liveview_control_unlock();
        return LIVEVIEW_RAW_START_BUSY;
    }
    pthread_mutex_lock(&g_snapshot_writer.lock);
    int ret = raw_capture_start_check_locked(stage);
    /* The writer still needs the previous request ID and stop reason. */
    if (ret == LIVEVIEW_RAW_START_OK && g_raw_recording.event_pending)
        ret = LIVEVIEW_RAW_START_BUSY;
    if (ret == LIVEVIEW_RAW_START_OK && bpr_capture) {
        if (gpio_shutter_get_state() != GPIO_SHUTTER_OPEN)
            ret = LIVEVIEW_RAW_START_SHUTTER_CLOSED;
        else
            __atomic_store_n(&g_raw_recording.bpr_capture, 1, __ATOMIC_RELEASE);
    }
    if (ret == LIVEVIEW_RAW_START_OK) {
        g_raw_recording.type = stage;
        g_raw_recording.request_id=request_id;
        g_raw_recording.capture_id=virtual_com_capture_id();
        g_raw_recording.link_session=virtual_com_session();
        g_raw_recording.started_ms=liveview_get_time_ms(); g_raw_recording.target_frames=frames;
        g_raw_recording.saved=g_raw_recording.skipped=g_raw_recording.sequence=0;
        g_raw_recording.reason=NULL;
        __atomic_store_n(&g_raw_recording.active, 1, __ATOMIC_RELEASE);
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
    int n=snprintf(out,capacity,"{\"ok\":true,\"liveview\":%s,\"fps\":%u,\"liveview_mirror\":%d,\"pseudo_color_mode\":%d,\"agc\":\"%s\",\"gamma\":%s,\"ffc\":%s,\"ffc_ready\":%s,\"capture_busy\":%s,"
        "\"nuc_active\":%s,\"nuc_table_loaded\":%s,\"nuc_phase\":%d,"
        "\"recording\":%s,\"shutter\":\"%s\",\"shutter_calibrating\":%s,\"saved\":%llu,\"skipped\":%llu,\"target\":%llu,\"reason\":\"%s\"}",
        g_liveview.running?"true":"false",g_fps,g_liveview_mirror,pseudo_get_mode(),agc_mode_name(agc_mode_get()),gamma_is_enabled()?"true":"false",ffc_is_enabled()?"true":"false",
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
    } else if (!g_liveview.running || liveview_is_stopping(&g_liveview.stream[0])) {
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
	if (!g_liveview.running || liveview_is_stopping(&g_liveview.stream[0]))
		error = "TDC_LIVEVIEW_REQUIRED";
	else if (liveview_remote_capture_busy() || virtual_com_upload_busy() ||
	         liveview_ffc_request_pending() || __atomic_load_n(&g_shutter_calibrating, __ATOMIC_ACQUIRE))
		error = "TDC_BUSY";
	else if (gpio_shutter_get_state() != GPIO_SHUTTER_OPEN)
		error = "TDC_SHUTTER_CLOSED";
	else if (tdc_read_temperatures(sensor, lens) != 0)
		error = "TDC_TEMPERATURE_READ_FAILED";
	else if (liveview_request_raw_copy((UINTPTR)raw, TDC_RAW_BYTES, RAW_COPY_TDC) != 0)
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

int liveview_read_sensor(ATTO_SENSOR_FIELD field, uint16_t *value)
{
    liveview_control_lock();
    int result = atto_sensor_read(field, value);
    liveview_control_unlock();
    return result;
}

int liveview_write_sensor(ATTO_SENSOR_FIELD field, uint16_t value)
{
    int result = -1;

    liveview_control_lock();
    if (!liveview_manual_calibration_busy())
        result = atto_sensor_write(field, value, LIVEVIEW_CAPTURE_FPS);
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
		printf("0. Back\n");
		printf("----------------------------------------\n");
		option = menu_read_option();
		if (option >= 1 && option <= RAW_STAGE_COUNT) {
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
	static const char * const raw_type_names[RAW_STAGE_COUNT] = {
		"Original RAW", "Corrected RAW", "AGC output RAW"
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
		printf("AGC output RAW requires Histogram or Weighted Mapping.\n");

		option = menu_read_option();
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
			option = menu_read_option();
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
		printf("7. Read current Tone Curve\n");
		printf("0. Back\n");
		printf("----------------------------------------\n");
		printf("Settings: CFG Setting -> Liveview setting\n");
		raw_recording_print_status();

		option = menu_read_option();
		switch (option) {
		case 1:
			printf("UVC Liveview: %s, result=%d, shutter_fault=%s, fps=%u, startup_skip=%u\n",
			       liveview_is_running() ? "running" : "stopped",
			       liveview_get_result(),
			       liveview_get_shutter_fault() ? "yes" : "no", g_fps,
			       g_startup_skip_frames);
			raw_profile_print();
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

        case 7: {
            LIVEVIEW_TONE_CURVE curve;
            const char *error = liveview_read_tone_curve(&curve);
            if (error) {
                printf("%s\n", error);
                break;
            }
            printf("Tone Curve ISP API readback, pipeline=%u, enable=%u, mode=%u, auto_sel=%u\n",
                (unsigned)curve.pipeline_id, curve.enabled, curve.mode, curve.auto_select);
            printf("AGC=%s, revision=%" PRIu64 ", manual LUT active=%s\n", curve.agc,
                curve.revision, curve.enabled && curve.manual ? "yes" : "no");
            if (curve.enabled && curve.manual && curve.revision)
                printf("Input normalization: u12=clamp((RAW12-%u)*%u,0,4095), packed x16\n",
                    curve.normalization_offset_dn, curve.normalization_gain);
            printf("Input Y/V blend (0=Y, 63=V):");
            for (unsigned i = 0; i < 9; ++i) printf(" %u", (unsigned)curve.input_yv_blend[i]);
            printf("\nManual LUT, X in normalized RAW12 coordinates (before x16), Y in 0..4095\n");
            printf("Table  Index     X     Y\n");
            for (unsigned i = 0; i < 65; ++i)
                printf("Left   %5u %5u %5u\n", i, i * 32U, (unsigned)curve.left[i]);
            for (unsigned i = 0; i < 17; ++i)
                printf("Right  %5u %5u %5u\n", i, 2048U + i * 128U, (unsigned)curve.right[i]);
            break;
        }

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

	if (liveview_stop_pipeline(&g_liveview) != HD_OK)
		goto exit; /* Keep Stop available to retry incomplete cleanup. */
	ffc_bind_test_callback(NULL);
    ffc_bind_shading_callback(NULL);
	gpio_shutter_set_failure_callback(NULL);
	g_liveview.initialized = 0;

exit:
	pthread_mutex_unlock(&g_liveview_lifecycle_lock);
}

