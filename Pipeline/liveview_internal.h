#ifndef PIPELINE_LIVEVIEW_INTERNAL_H
#define PIPELINE_LIVEVIEW_INTERNAL_H

#include "liveview.h"

#include "Buffer/frame_lease.h"
#include "Input/atto640_input.h"

#include <stdio.h>
#include <unistd.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <limits.h>
#include <time.h>
#include "hdal.h"

#include "../Config/config_file.h"
#include "../Config/hardware_config.h"

#include "vendor_isp.h"

#include "../Correction/TDC/tdc.h"
#include "../Correction/TDC/tdc_files.h"

#include "../Enhancement/AGC/agc_histogram_p1_p99.h"
#include "../Enhancement/AGC/agc_mode.h"
#include "../Enhancement/AGC/agc_weighted.h"
#include "../Enhancement/Noise/nr_worker.h"
#include "../Enhancement/Noise/Temporal_NR/temporal_nr.h"

#include "Output/UVC/uvc_output.h"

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

/* Private to the running pipeline. The lifecycle lock serializes Start,
 * Stop and setting changes. Worker shutdown precedes buffer destruction.
 * No translation unit may own a second instance of the following state. */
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

_Static_assert(SENSOR_MODE_W == ATTO640_INPUT_ACTIVE_WIDTH, "Incorrect VTEMP_D tail offset");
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

#define VCAP_BLOCK_BYTES (DBGINFO_BUFSIZE() \
	+ VDO_CA_BUF_SIZE(CA_WIN_NUM_W, CA_WIN_NUM_H) \
	+ VDO_LA_BUF_SIZE(LA_WIN_NUM_W, LA_WIN_NUM_H) \
	+ VDO_RAW_BUFSIZE(ATTO640_INPUT_POOL_WIDTH, RAW_SIZE_H, CAP_OUT_FMT))

typedef enum { RAW_COPY_NUC, RAW_COPY_TDC } RAW_COPY_SOURCE;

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
	int outputs_ready;
	int startup_ffc_done;
	UINT64 startup_tdc_next_ms;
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
	NR_WORKER *nr_worker;
	TEMPORAL_NR *temporal_nr;
	unsigned spatial_nr_strength; /* Latched by the RAW worker for this frame. */
	int corrected_q3; /* Current RAW worker frame, not the requested NUC switch. */
	UINT64 weighted_tone_revision;
	AGC_WEIGHTED_TONE weighted_tone;

} VIDEO_LIVEVIEW;

static inline int liveview_is_stopping(const VIDEO_LIVEVIEW *stream)
{
	return __atomic_load_n(&stream->stop_requested, __ATOMIC_RELAXED);
}

void liveview_wait_for_outputs(VIDEO_LIVEVIEW *stream);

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
	pthread_t nuc_thread_id;
	int nuc_thread_created;
	pthread_t ffc_thread_id;
	int ffc_thread_created;
	int module_open_attempted;
	int cap_thread_created;
	int proc_thread_created;
	int pseudo_started;
	int snapshot_writer_started;
	int cap_started;
	int proc_started;
} LIVEVIEW_CONTEXT;

typedef struct {
	const uint16_t *data;
	UINT32 stride;
	int temporary;
	RAW_INPUT_SLOT *correction;
} RAW_CPU_READ;

typedef enum {
	RAW_CPU_READ_DMA,
	RAW_CPU_PATCH,
	/* Only for CPU reads of this plane after BPR and before another DMA write. */
	RAW_CPU_AFTER_BPR
} RAW_CPU_ACCESS;

extern UINT32 g_fps;
extern int g_liveview_mirror;
extern UINT32 g_startup_skip_frames;
extern UINT32 g_shutter_close_wait_ms;
extern LIVEVIEW_CONTEXT g_liveview;
extern int g_shutter_calibrating;
extern int g_manual_calibration_active;
extern unsigned g_weighted_history_generation;
extern unsigned g_correction_calibration_generation;
extern int g_shutter_reschedule;
extern pthread_mutex_t g_shutter_calibration_lock;
extern pthread_mutex_t g_manual_calibration_lock;
UINT64 liveview_get_time_ms(void);
void liveview_sleep_ms(UINT32 duration_ms);
void liveview_set_shutter_fault(int fault);
void liveview_request_fault_stop(VIDEO_LIVEVIEW *stream, int shutter_fault);

#endif
