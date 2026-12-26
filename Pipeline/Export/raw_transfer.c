/**
	@brief Thermal camera raw transfer.

	@file raw_transfer.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "../Calibration/calibration_control.h"
#include "raw_transfer.h"
#include "recording.h"
#include "snapshot.h"
#include "export_state.h"
#include "../../Control/VirtualCOM/virtual_com.h"
#include "../../Correction/BPR/bpr_table.h"
#include "../../Correction/FFC/ffc.h"

SNAPSHOT_WRITER g_snapshot_writer = {
	.lock = PTHREAD_MUTEX_INITIALIZER,
	.cond = PTHREAD_COND_INITIALIZER,
};
static LIVEVIEW_FFC_RAW_CAPTURE *g_ffc_raw_owner; /* Protected by g_snapshot_writer.lock. */

const char *raw_stage_name(int stage)
{
    static const char *const names[RAW_STAGE_COUNT] = {"original", "corrected", "agc"};
    return stage >= 0 && stage < RAW_STAGE_COUNT ? names[stage] : "unknown";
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

int snapshot_writer_start(void)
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

void snapshot_writer_stop(void)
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

/* Both callers hold the lifecycle and capture locks. Check the runtime mode,
 * since a stored AGC preference does not guarantee that the mode is active. */
int raw_capture_start_check_locked(int stage)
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

int raw_export_claim_ffc(LIVEVIEW_FFC_RAW_CAPTURE *capture)
{
    if (!capture) return -1;
    pthread_mutex_lock(&g_snapshot_writer.lock);
    int ready = raw_capture_start_check_locked(-1) == LIVEVIEW_RAW_START_OK;
    if (ready) g_ffc_raw_owner = capture;
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    return ready ? 0 : -1;
}

void raw_export_release_ffc(LIVEVIEW_FFC_RAW_CAPTURE *capture)
{
    pthread_mutex_lock(&g_snapshot_writer.lock);
    if (g_ffc_raw_owner == capture) g_ffc_raw_owner = NULL;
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

RAW_EXPORT_STATUS raw_export_status(void)
{
    pthread_mutex_lock(&g_snapshot_writer.lock);
    RAW_EXPORT_STATUS status = {
        .capture_busy = g_snapshot_writer.busy || g_ffc_raw_owner,
        .active = g_raw_recording.active,
        .saved = g_raw_recording.saved,
        .skipped = g_raw_recording.skipped,
        .target_frames = g_raw_recording.target_frames,
        .reason = g_raw_recording.reason ? g_raw_recording.reason : ""
    };
    pthread_mutex_unlock(&g_snapshot_writer.lock);
    return status;
}
