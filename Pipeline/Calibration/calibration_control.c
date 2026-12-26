/**
	@brief Thermal camera calibration control.

	@file calibration_control.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "../Buffer/frame_sync.h"
#include "../Buffer/raw_buffer.h"
#include "calibration_control.h"
#include "ffc_sequence.h"
#include "../Export/raw_transfer.h"
#include "../Export/recording.h"
#include "../../Control/VirtualCOM/virtual_com.h"
#include "../../Correction/BPR/bpr_table.h"
#include "../../Correction/FFC/ffc.h"
#include "../../Correction/NUC/nuc.h"
#include "../../Correction/TDC/tdc_files.h"
#include "../../Device/Shutter/shutter.h"

static pthread_mutex_t g_raw_copy_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_raw_copy_cond = PTHREAD_COND_INITIALIZER;
static int g_raw_copy_pending, g_raw_copy_done, g_raw_copy_result;

static RAW_COPY_SOURCE g_raw_copy_source;
static UINTPTR g_raw_copy_dst_va = 0;
static UINT32 g_raw_copy_size = 0;
int g_manual_calibration_active = 0;
int liveview_manual_calibration_busy(void)
{
    return __atomic_load_n(&g_manual_calibration_active, __ATOMIC_ACQUIRE);
}

int liveview_shutter_calibrating(void)
{
    return __atomic_load_n(&g_shutter_calibrating, __ATOMIC_ACQUIRE);
}

unsigned g_weighted_history_generation;
unsigned g_correction_calibration_generation;
int g_shutter_reschedule = 0;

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

int liveview_copy_next_raw(UINTPTR dst_va, UINT32 size)
{
	return liveview_request_raw_copy(dst_va, size, RAW_COPY_NUC);
}

void liveview_service_raw_copy(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *frame, int repair_copy)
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

pthread_mutex_t g_shutter_calibration_lock = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t g_manual_calibration_lock = PTHREAD_MUTEX_INITIALIZER;

int liveview_manual_shutter_command(int open)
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

int liveview_on_manual_calibration_state(const char *name, int active)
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
	liveview_control_lock();
	if (g_liveview.running) {
		pthread_mutex_lock(&g_manual_calibration_lock);
		if (is_bpr) {
			ret = raw_recording_begin_bpr_update();
			if (ret == 0) {
				int changed = bpr_is_enabled() != !!enabled;
				ret = bpr_set_enabled(enabled);
				/* Coordinates may change even while Runtime BPR stays active. */
				if (ret == 0 && changed)
					__atomic_add_fetch(&g_weighted_history_generation, 1U, __ATOMIC_RELAXED);
				raw_recording_end_bpr_update();
			}
		} else {
			nuc_set_enabled(enabled);
			ret = nuc_is_enabled() == !!enabled ? 0 : -1;
		}
		pthread_mutex_unlock(&g_manual_calibration_lock);
	}
	liveview_control_unlock();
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

int liveview_apply_shutter_close_wait_ms(unsigned int wait_ms)
{
	int ret = 1;
	if (wait_ms == 0 || wait_ms > INT_MAX) return -1;
	liveview_control_lock();
	if (g_liveview.running) {
		pthread_mutex_lock(&g_shutter_calibration_lock);
		liveview_set_shutter_close_wait_ms(wait_ms);
		pthread_mutex_unlock(&g_shutter_calibration_lock);
		ret = 0;
	}
	liveview_control_unlock();
	return ret;
}

int liveview_set_shutter_interval_sec(unsigned int interval_sec)
{
	int ret = 1;
	if (interval_sec > INT_MAX) return -1;
	liveview_control_lock();
	if (g_liveview.running) {
		pthread_mutex_lock(&g_shutter_calibration_lock);
		ffc_set_shutter_interval_sec(interval_sec);
		g_shutter_reschedule = 1;
		pthread_mutex_unlock(&g_shutter_calibration_lock);
		ret = 0;
	}
	liveview_control_unlock();
	return ret;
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
    if (raw_export_claim_ffc(capture) != 0) return -1;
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
    raw_export_release_ffc(capture);
}

void liveview_cancel_raw_copy(void)
{
	pthread_mutex_lock(&g_raw_copy_lock);
	if (__atomic_load_n(&g_raw_copy_pending, __ATOMIC_RELAXED) && !g_raw_copy_done) {
		g_raw_copy_result = -1;
		g_raw_copy_done = 1;
		pthread_cond_signal(&g_raw_copy_cond);
	}
	pthread_mutex_unlock(&g_raw_copy_lock);
}

int liveview_raw_copy_pending(void)
{
    return __atomic_load_n(&g_raw_copy_pending, __ATOMIC_ACQUIRE);
}
