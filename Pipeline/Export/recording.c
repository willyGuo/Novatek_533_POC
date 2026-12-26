/**
	@brief Thermal camera recording.

	@file recording.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "../Buffer/raw_buffer.h"
#include "../Calibration/calibration_control.h"
#include "raw_transfer.h"
#include "recording.h"
#include "export_state.h"
#include "../../Control/VirtualCOM/virtual_com.h"
#include "../../Correction/BPR/bpr_table.h"
#include "../../Device/Shutter/shutter.h"

RAW_RECORDING g_raw_recording;

void raw_recording_stop_locked(const char *reason)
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

void raw_recording_stop(const char *reason)
{
	pthread_mutex_lock(&g_snapshot_writer.lock);
	raw_recording_stop_locked(reason);
	pthread_mutex_unlock(&g_snapshot_writer.lock);
}

int liveview_bpr_capture_active(void)
{
	return __atomic_load_n(&g_raw_recording.bpr_capture, __ATOMIC_ACQUIRE);
}

int raw_recording_begin_bpr_update(void)
{
	pthread_mutex_lock(&g_snapshot_writer.lock);
	if (g_raw_recording.bpr_capture) {
		pthread_mutex_unlock(&g_snapshot_writer.lock);
		return -1;
	}
	return 0;
}

void raw_recording_end_bpr_update(void)
{
	pthread_mutex_unlock(&g_snapshot_writer.lock);
}

/* Finish before reporting completion so a new capture or file upload can start. */
void raw_recording_finish_bpr_locked(void)
{
	if (!g_raw_recording.bpr_capture || g_raw_recording.active)
		return;
	__atomic_store_n(&g_raw_recording.bpr_capture, 0, __ATOMIC_RELEASE);
}

int raw_recording_transfer_pending(void)
{
	int pending;
	pthread_mutex_lock(&g_snapshot_writer.lock);
	pending = g_raw_recording.job;
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	return pending;
}

/* Reserve before producing an optional RAW12 image. Busy is also the
 * start gate for new snapshots/recordings while this frame is prepared. */
unsigned raw_recording_reserve(int bpr_bypassed)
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

void raw_recording_cancel_reservation(void)
{
	pthread_mutex_lock(&g_snapshot_writer.lock);
	g_snapshot_writer.busy = 0;
	pthread_mutex_unlock(&g_snapshot_writer.lock);
}

/* VCAP owner only, before releasing any source buffer. No disk I/O here. */
void raw_recording_queue(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *input,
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

void record_event_json(char *out,size_t size)
{
    snprintf(out,size,"{\"event\":\"recording\",\"active\":%s,\"saved\":%llu,\"skipped\":%llu,\"target\":%llu,\"session_id\":%u,\"link_session\":%u,\"reason\":\"%s\"}",
        g_raw_recording.active?"true":"false",g_raw_recording.saved,g_raw_recording.skipped,
        g_raw_recording.target_frames,g_raw_recording.capture_id,g_raw_recording.link_session,g_raw_recording.reason?g_raw_recording.reason:"");
}
const char *raw_recording_transfer_error(int result)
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
int raw_recording_send(uint32_t request_id)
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

int raw_recording_is_busy(void)
{
	int busy;
	pthread_mutex_lock(&g_snapshot_writer.lock);
	busy = g_raw_recording.active || g_raw_recording.job;
	pthread_mutex_unlock(&g_snapshot_writer.lock);
	return busy;
}

void raw_recording_print_status(void)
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
