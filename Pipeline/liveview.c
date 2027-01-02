/**
	@brief Thermal camera liveview.

	@file liveview.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "liveview_internal.h"
#include "Buffer/buffer_pool.h"
#include "Buffer/frame_sync.h"
#include "Buffer/thermal_buffer.h"
#include "Calibration/calibration_control.h"
#include "Calibration/ffc_sequence.h"
#include "Diagnostics/pipeline_profile.h"
#include "Export/raw_transfer.h"
#include "Export/recording.h"
#include "Input/video_capture.h"
#include "Processing/display_pipeline.h"
#include "Processing/raw_pipeline.h"
#include "Processing/tone_control.h"
#include "../ISP/Pseudo/pseudo.h"
#include "../ISP/VPE/vpe_mirror.h"
#include "vendor_videocapture.h"
#include "vendor_videoprocess.h"
#include "../Config/config_view.h"
#include "../Driver/I2C/i2c.h"
#include "../Correction/BPR/bpr_table.h"
#include "../Correction/FFC/ffc.h"
#include "../Correction/NUC/nuc.h"
#include "../Correction/TDC/tdc_files.h"
#include "../Enhancement/Gamma/gamma.h"
#include "../Device/Shutter/shutter.h"
#include "Output/output_route.h"
#include "Processing/test_pattern.h"
#include "vendor_gfx.h"

UINT32 g_fps = LIVEVIEW_MIN_UVC_FPS;
int g_liveview_mirror = 1;

UINT32 g_startup_skip_frames = DEFAULT_STARTUP_SKIP_FRAMES;
UINT32 g_shutter_close_wait_ms = DEFAULT_SHUTTER_CLOSE_WAIT_MS;

UINT64 liveview_get_time_ms(void)
{
	struct timespec ts;
	if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
	return (UINT64)ts.tv_sec * 1000U + (UINT64)ts.tv_nsec / 1000000U;
}

void liveview_sleep_ms(UINT32 duration_ms)
{
	while (duration_ms >= 500U) {
		usleep(500000U);
		duration_ms -= 500U;
	}
	if (duration_ms > 0) {
		usleep(duration_ms * 1000U);
	}
}

LIVEVIEW_CONTEXT g_liveview;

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

static int g_liveview_shutter_fault = 0;
static int g_liveview_stop_request = 0;
static int g_liveview_fault_stop_worker_active = 0;

static HD_RESULT liveview_stop_pipeline(LIVEVIEW_CONTEXT *ctx);

void liveview_set_shutter_fault(int fault)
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

void liveview_request_fault_stop(VIDEO_LIVEVIEW *stream, int shutter_fault)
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
    raw_input_wake();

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

static void liveview_on_shutter_failure(void)
{
	liveview_request_shutter_fault_stop(&g_liveview.stream[0]);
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
	return HD_OK;
}

static HD_RESULT liveview_finalize_usb(VIDEO_LIVEVIEW *p_stream)
{
	/* The applied profile is authoritative, even if it changed during startup. */
	if (p_stream->uvc_output.uvac_opened) {
		if (p_stream->uvc_output.fps == g_fps) return HD_OK;
		HD_RESULT ret = uvc_output_close(&p_stream->uvc_output);
		if (ret != HD_OK) return ret;
	}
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

static HD_RESULT liveview_prepare_usb(LIVEVIEW_CONTEXT *ctx, UINT64 setup_start_ms, UINT32 fps)
{
	UVC_OUTPUT *output = &ctx->stream[0].uvc_output;
	if (!fps) return HD_OK;

	ctx->module_open_attempted = 1;
	HD_RESULT ret = uvc_output_open(output, RAW_ACTIVE_W, RAW_ACTIVE_H, fps,
	                               g_thermal_pipeline_id);
	if (ret != HD_OK) {
		/* A partially released encoder must never be overwritten by a retry. */
		printf("Early UVC open failed=%d, deferring until video paths open\n", ret);
		return uvc_output_close(output);
	}
	printf("USB enumeration started at pipeline +%llu ms\n",
	       (unsigned long long)(liveview_get_time_ms() - setup_start_ms));
	return HD_OK;
}

static void liveview_apply_startup_sensor(const int *early_sensor)
{
	for (unsigned i = 0; i < ATTO_SENSOR_COUNT; ++i) {
		uint16_t previous, actual;
		int requested = early_sensor ? early_sensor[i] : app_config_startup_sensor(i);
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

static HD_RESULT liveview_start_capture(LIVEVIEW_CONTEXT *ctx, const int *early_sensor)
{
	HD_RESULT ret = hd_videocap_start(ctx->stream[0].cap_path);
	if (ret != HD_OK) {
		printf("videocap start failed=%d\n", ret);
		return ret;
	}
	ctx->cap_started = 1;
	/* Sensor mode initialization resets these registers. */
	liveview_apply_startup_sensor(early_sensor);
	return HD_OK;
}

static void *liveview_load_nuc(void *unused)
{
	const UINT64 start_ms = liveview_get_time_ms();
	(void)unused;
	int status = nuc_init_table();
	printf("NUC init result=%d, elapsed=%llu ms\n", status,
	       (unsigned long long)(liveview_get_time_ms() - start_ms));
	return NULL;
}

static void liveview_start_nuc(LIVEVIEW_CONTEXT *ctx)
{
	/* Only this loader touches the K/B buffers until the join. */
	int err = pthread_create(&ctx->nuc_thread_id, NULL, liveview_load_nuc, NULL);
	if (err == 0) {
		ctx->nuc_thread_created = 1;
	} else {
		printf("NUC worker unavailable=%d, loading synchronously\n", err);
		liveview_load_nuc(NULL);
	}
}

static void *liveview_load_ffc(void *arg)
{
	VIDEO_LIVEVIEW *stream = arg;
	const UINT64 start_ms = liveview_get_time_ms();
	ffc_bind_runtime(stream->thermal_ffc_b_plus_va, stream->thermal_ffc_b_minus_va,
	                 VDO_RAW_BUFSIZE(RAW_SIZE_W, RAW_SIZE_H, CAP_OUT_FMT));
	int status = ffc_init_table();
	printf("FFC init result=%d, elapsed=%llu ms\n", status,
	       (unsigned long long)(liveview_get_time_ms() - start_ms));
	return NULL;
}

static void liveview_start_ffc(LIVEVIEW_CONTEXT *ctx, int parallel)
{
	if (parallel) {
		int err = pthread_create(&ctx->ffc_thread_id, NULL, liveview_load_ffc, ctx->stream);
		if (!err) {
			ctx->ffc_thread_created = 1;
			return;
		}
		printf("FFC worker unavailable=%d, loading synchronously\n", err);
	}
	liveview_load_ffc(ctx->stream);
}

static HD_RESULT liveview_join_loader(pthread_t *id, int *created, const char *name)
{
	if (!*created) return HD_OK;
	int err = pthread_join(*id, NULL);
	if (err != 0) {
		printf("%s join failed=%d; retain buffers and retry Stop\n", name, err);
		return HD_ERR_NG;
	}
	*created = 0;
	return HD_OK;
}

static HD_RESULT liveview_wait_tables(LIVEVIEW_CONTEXT *ctx)
{
	HD_RESULT nuc = liveview_join_loader(&ctx->nuc_thread_id, &ctx->nuc_thread_created, "NUC");
	HD_RESULT ffc = liveview_join_loader(&ctx->ffc_thread_id, &ctx->ffc_thread_created, "FFC");
	return nuc != HD_OK ? nuc : ffc;
}

/* The lifecycle lock stays held during Start and Stop. The RAW worker must
 * be able to leave this one-time wait on either success or startup failure. */
static pthread_mutex_t g_startup_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_startup_cond = PTHREAD_COND_INITIALIZER;

void liveview_wait_for_outputs(VIDEO_LIVEVIEW *stream)
{
	pthread_mutex_lock(&g_startup_lock);
	while (!stream->outputs_ready && !liveview_is_stopping(stream))
		pthread_cond_wait(&g_startup_cond, &g_startup_lock);
	pthread_mutex_unlock(&g_startup_lock);
}

static void liveview_signal_outputs(VIDEO_LIVEVIEW *stream)
{
	pthread_mutex_lock(&g_startup_lock);
	stream->outputs_ready = !liveview_is_stopping(stream);
	pthread_cond_broadcast(&g_startup_cond);
	pthread_mutex_unlock(&g_startup_lock);
}

static int liveview_start_pipeline(LIVEVIEW_CONTEXT *ctx)
{
	const UINT64 setup_start_ms = liveview_get_time_ms();
	HD_RESULT ret = HD_OK;
	VIDEO_LIVEVIEW *stream = ctx->stream;
	APP_CONFIG_VALUES startup;
	STARTUP_FFC dark = {0};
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

	/* Begin host enumeration before allocating and populating correction planes. */
	const int early = cfg_read_startup(&startup);
	ret = liveview_prepare_usb(ctx, setup_start_ms, startup.fps);
	if (ret != HD_OK) goto exit;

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
	nuc_bind_calibration_state_callback(liveview_on_manual_calibration_state);
	liveview_start_nuc(ctx);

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

	liveview_start_ffc(ctx, early);
	ret = init_thermal_TDC_mem();
	if (ret != HD_OK) {
		printf("init thermal mem failed\n");
		goto exit;
	}

	stream[0].proc_max_dim.w = VDO_SIZE_W;
	stream[0].proc_max_dim.h = VDO_SIZE_H;
	ctx->module_open_attempted = 1;
	if (early) {
		/* VCAP has a fixed 60 Hz mode. No correction plane or VideoProc
		 * output is read while the two loaders own the calibration data. */
		ret = open_module(stream, &stream[0].proc_max_dim);
		if (ret != HD_OK) goto exit;
		ret = set_cap_param(stream[0].cap_path);
		if (ret != HD_OK) goto exit;
		ret = liveview_start_capture(ctx, startup.sensor);
		if (ret != HD_OK) goto exit;
		if (bpr_disable_isp() != 0) {
			printf("ISP DPC still enabled before startup dark frames\n");
			ret = HD_ERR_NG;
			goto exit;
		}
		printf("Early startup skip %u frames at pipeline +%llu ms\n",
		       startup.startup_skip_frames, (unsigned long long)(liveview_get_time_ms() - setup_start_ms));
		skip_vcap_frame(stream, startup.startup_skip_frames);
		if (liveview_is_stopping(stream) ||
		    liveview_capture_startup_ffc(stream, &dark, startup.shutter_close_wait_ms) != 0) {
			printf("Startup dark frame capture failed\n");
			ret = HD_ERR_NG;
			goto exit;
		}
		printf("Startup dark frames saved at pipeline +%llu ms\n",
		       (unsigned long long)(liveview_get_time_ms() - setup_start_ms));
	}

	/* CFG defaults must see the final table availability. */
	ret = liveview_wait_tables(ctx);
	if (ret != HD_OK) goto exit;
	ret = app_config_load();
	if (ret != 0) {
		printf("apply CFG settings failed; check the messages above\n");
		if (early) goto exit;
	}
	const APP_CONFIG_VALUES cfg = cfg_snapshot();
	if (early) {
		if (!cfg.ffc_startup_enable || cfg.startup_skip_frames != startup.startup_skip_frames ||
		    cfg.shutter_close_wait_ms != startup.shutter_close_wait_ms ||
		    memcmp(cfg.sensor, startup.sensor, sizeof(cfg.sensor)) != 0) {
			printf("Startup settings changed during capture. Restart Liveview.\n");
			ret = HD_ERR_NG;
			goto exit;
		}
	} else {
		ret = open_module(stream, &stream[0].proc_max_dim);
		if (ret != HD_OK) goto exit;
		ret = set_cap_param(stream[0].cap_path);
		if (ret != HD_OK) goto exit;
	}

	ret = liveview_finalize_usb(stream);
	if (ret != HD_OK) goto exit;

	// Keep VideoProc at camera resolution. Only the LCD0 branch expands the width.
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
	liveview_capture_baseline_tone();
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

	if (!early) {
		ret = liveview_start_capture(ctx, NULL);
		if (ret != HD_OK) goto exit;
	}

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

	if (early) {
		if (liveview_finish_startup_ffc(stream, &dark) != 0) {
			printf("Startup dark frame correction failed\n");
			ret = HD_ERR_NG;
			goto exit;
		}
		printf("Startup FFC complete at pipeline +%llu ms\n",
		       (unsigned long long)(liveview_get_time_ms() - setup_start_ms));
	}
	ret = uvc_output_enable_control(&stream[0].uvc_output);
	if (ret != HD_OK) {
		printf("CDC control start failed=%d\n", ret);
		goto exit;
	}
	ret = uvc_output_start(&stream[0].uvc_output);
	if (ret != HD_OK) {
		printf("UVC output start failed=%d\n", ret);
		goto exit;
	}

	/* Legacy profiles warm up in the RAW worker during display setup.
	 * No frame can reach VideoProc or a RAW output before the signal. */
	const int route = cfg.output_route;
	OUTPUT_ERROR error = {0};
	raw_profile_reset();
	liveview_set_ffc_test_worker_active(1);
	ret = pthread_create(&stream[0].cap_thread_id, NULL, raw_pipeline_thread, &stream[0]);
	if (ret != 0) {
		liveview_set_ffc_test_worker_active(0);
		printf("create raw_pipeline_thread failed\n");
		goto exit;
	}
	ctx->cap_thread_created = 1;

	if (route != LIVEVIEW_OUTPUT_UVC && output_route_set(route, cfg.mipi_source, &error) != HD_OK)
		printf("Saved output %d unavailable (%s). Using UVC.\n", route,
		       error.code ? error.code : "invalid setting");

	ret = pthread_create(&stream[0].proc_thread_id, NULL, display_pipeline_thread, &stream[0]);
	if (ret != 0) {
		printf("create display_pipeline_thread failed\n");
		goto exit;
	}
	ctx->proc_thread_created = 1;

	if (liveview_is_stopping(&stream[0])) {
		ret = HD_ERR_NG;
		goto exit;
	}
	ctx->running = 1;
	liveview_signal_outputs(&stream[0]);
	printf("Thermal liveview started, output route=%d, pipeline setup=%llu ms\n",
	       output_route_get(), (unsigned long long)(liveview_get_time_ms() - setup_start_ms));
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

	ret = liveview_wait_tables(ctx);
	if (ret != HD_OK) goto failed;
	output_route_request_stop();
	nuc_calibration_cancel();
	raw_recording_stop("Liveview stopped");
	ctx->running = 0; /* Retained resources block Start until cleanup succeeds. */
	__atomic_store_n(&stream[0].stop_requested, 1, __ATOMIC_RELAXED);
	liveview_signal_outputs(&stream[0]);
    raw_input_wake();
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
	ret = atto640_input_stop();
	if (ret != HD_OK) { printf("VTEMP_D unmap failed=%d; retry Stop\n", ret); goto failed; }
    ret = uvc_output_stop(&stream[0].uvc_output);
    if (ret != HD_OK) { printf("UVC output stop failed=%d; retry Stop\n", ret); goto failed; }
	ret = output_route_stop();
	if (ret != HD_OK) { printf("DSI stop failed=%d; retain buffers and retry Stop\n", ret); goto failed; }
	ret = display_test_pattern_stop();
	if (ret != HD_OK) { printf("Test pattern cleanup failed=%d; retry Stop\n", ret); goto failed; }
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
	liveview_cancel_raw_copy();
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

/* Applied from CFG before pipeline start; menu changes only pending CFG. */
void liveview_set_mirror(int enabled)
{
	g_liveview_mirror = enabled ? 1 : 0;
}

int liveview_get_mirror(void)
{
	return g_liveview_mirror;
}

int liveview_get_output_route(void)
{
	return output_route_get();
}

int liveview_set_output_route(int route, int source, OUTPUT_ERROR *error)
{
	/* Serialized against Start/Stop by the same lifecycle lock as CFG writes. */
	if (!g_liveview.running) return 0;
	return output_route_set(route, source, error) == HD_OK ? 0 : -1;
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
