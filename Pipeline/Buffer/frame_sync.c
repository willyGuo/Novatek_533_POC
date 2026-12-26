/**
	@brief Thermal camera frame sync.

	@file frame_sync.c

	@author Willy Guo

	@ingroup mhdal

	@note This file is modified from video_liveview_with_mode.c.

	Copyright Novatek Microelectronics Corp. 2024.  All rights reserved.
*/
#include "../liveview_internal.h"
#include "frame_sync.h"

static pthread_mutex_t g_raw_input_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_raw_input_cond = PTHREAD_COND_INITIALIZER;

/* Protected by g_raw_input_lock. Only the RAW worker prepares/submits slots.
 * Prepare N+1 while RAWALL reads N, then drain N immediately before pushing
 * N+1. At most one input is submitted, so no extra SDK queue depth is assumed. */
static int raw_input_pending_locked(const VIDEO_LIVEVIEW *stream)
{
    return stream->raw_input_timestamp || stream->raw_input_count;
}

HD_RESULT raw_input_begin(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *input)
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
void raw_input_cancel(VIDEO_LIVEVIEW *stream)
{
    pthread_mutex_lock(&g_raw_input_lock);
    stream->raw_input_timestamp = stream->raw_input_count = 0;
    pthread_cond_broadcast(&g_raw_input_cond);
    pthread_mutex_unlock(&g_raw_input_lock);
}

/* Both workers joined and RAWALL stopped successfully before this is called. */
void raw_input_reset_after_stop(VIDEO_LIVEVIEW *stream)
{
    raw_input_cancel(stream);
    stream->raw_input_next_slot = 0;
}

/* Match the VideoProc output before letting RAW reuse the input. */
void raw_input_complete(VIDEO_LIVEVIEW *stream, const HD_VIDEO_FRAME *output)
{
    pthread_mutex_lock(&g_raw_input_lock);
    if (stream->raw_input_timestamp ? output->timestamp == stream->raw_input_timestamp :
        stream->raw_input_count && output->count == stream->raw_input_count) {
        stream->raw_input_timestamp = stream->raw_input_count = 0;
        pthread_cond_broadcast(&g_raw_input_cond);
    }
    pthread_mutex_unlock(&g_raw_input_lock);
}

HD_RESULT raw_input_wait(VIDEO_LIVEVIEW *stream)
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

HD_RESULT raw_input_drain(VIDEO_LIVEVIEW *stream)
{
    HD_RESULT ret = raw_input_wait(stream);
    if (ret != HD_OK && !liveview_is_stopping(stream)) {
        printf("RAWALL completion not confirmed; retaining RAW input buffers and stopping\n");
        liveview_request_fault_stop(stream, 0);
    }
    return ret;
}

void raw_input_wake(void)
{
    pthread_mutex_lock(&g_raw_input_lock);
    pthread_cond_broadcast(&g_raw_input_cond);
    pthread_mutex_unlock(&g_raw_input_lock);
}
