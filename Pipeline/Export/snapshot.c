/**
	@brief Thermal camera snapshot.

	@file snapshot.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "../Buffer/raw_buffer.h"
#include "raw_transfer.h"
#include "snapshot.h"
#include "export_state.h"
#include "../../Control/VirtualCOM/virtual_com.h"

static UINT32 g_snapshot_count = 0;

static int snapshot_get_next_id(UINT32 *id)
{
    if (!id || g_snapshot_count==UINT_MAX) return -1;
    *id=g_snapshot_count++; return 0;
}

int snapshot_write_job(UINT32 id)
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

int queue_pipeline_snapshot(VIDEO_LIVEVIEW *stream, HD_VIDEO_FRAME *p_input_frame,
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
