#include "mipi_raw.h"
#include "dsi_frame.h"
#include "../output_route.h"
#include <pthread.h>
#include <stdlib.h>

typedef struct {
    unsigned ticket;
    int copy_failed;
    uint64_t count, timestamp; /* HDAL descriptor only. */
    uint16_t pixels[MIPI_Y_BYTES / 2];
} RAW_JOB;

static struct {
    pthread_mutex_t mutex;
    pthread_cond_t ready;
    int running, stop, pending;
    unsigned next, skipped;
    RAW_JOB *jobs;
    /* Only the packer writes this surface. Stop retries cleanup after it exits. */
    DSI_FRAME output;
} queue = { .mutex = PTHREAD_MUTEX_INITIALIZER, .ready = PTHREAD_COND_INITIALIZER };

static void skip(void)
{
    __atomic_fetch_add(&queue.skipped, 1U, __ATOMIC_RELAXED);
}

unsigned mipi_raw_skipped(void)
{
    return __atomic_load_n(&queue.skipped, __ATOMIC_RELAXED);
}

void mipi_raw_reset_stats(void)
{
    /* Only after the producer and packer have both stopped. */
    queue.skipped = 0;
}

static int send_frame(const RAW_JOB *job)
{
    if (output_mipi_ticket() != job->ticket) return 0;
    DSI_FRAME *out = &queue.output;
    HD_RESULT ret = job->copy_failed ? HD_ERR_NG : dsi_frame_acquire(out);
    if (ret == HD_OK) {
        mipi_pack_raw16(out->pixels, job->pixels);
        ret = hd_common_mem_flush_cache(out->pixels, MIPI_NV12_BYTES);
    }
    if (ret != HD_OK) {
        output_route_raw_failed(job->ticket, ret);
        return 0;
    }
    out->frame.count = job->count;
    out->frame.timestamp = job->timestamp;
    return output_route_push_raw(&out->frame, job->ticket);
}

static void *pack_loop(void *unused)
{
    (void)unused;
    for (;;) {
        pthread_mutex_lock(&queue.mutex);
        while (!queue.stop && !queue.pending)
            pthread_cond_wait(&queue.ready, &queue.mutex);
        if (queue.stop) {
            /* On fallback there may never be another control request. Release
             * the slots here and wake anyone waiting to tear down the pools. */
            if (queue.pending) skip();
            queue.pending = 0;
            free(queue.jobs);
            queue.jobs = NULL;
            queue.running = 0;
            pthread_cond_broadcast(&queue.ready);
            pthread_mutex_unlock(&queue.mutex);
            return NULL;
        }
        RAW_JOB *job = &queue.jobs[queue.next];
        queue.next ^= 1U;
        queue.pending = 0;
        pthread_mutex_unlock(&queue.mutex);

        if (!send_frame(job)) skip();
        /* On success VideoOut holds its own VB reference. Never reuse the
         * memory in place while LCD0 might still be scanning it. */
        (void)dsi_frame_release(&queue.output);
    }
}

HD_RESULT mipi_raw_start(void)
{
    pthread_attr_t attr;
    pthread_t thread;
    if (pthread_attr_init(&attr)) return HD_ERR_NG;
    int err = pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_mutex_lock(&queue.mutex);
    if (!err && !queue.running) {
        queue.jobs = malloc(2 * sizeof(*queue.jobs));
        queue.stop = queue.pending = 0;
        queue.next = 0;
        if (queue.jobs && !pthread_create(&thread, &attr, pack_loop, NULL)) {
            queue.running = 1;
        } else {
            free(queue.jobs);
            queue.jobs = NULL;
            err = 1;
        }
    }
    pthread_mutex_unlock(&queue.mutex);
    pthread_attr_destroy(&attr);
    return err ? HD_ERR_NG : HD_OK;
}

void mipi_raw_request_stop(void)
{
    pthread_mutex_lock(&queue.mutex);
    queue.stop = 1;
    pthread_cond_signal(&queue.ready);
    pthread_mutex_unlock(&queue.mutex);
}

HD_RESULT mipi_raw_stop(void)
{
    mipi_raw_request_stop();
    pthread_mutex_lock(&queue.mutex);
    /* The worker only tries the output lock. It can finish while a control
     * request holds that lock, including immediately after a fallback. */
    while (queue.running) pthread_cond_wait(&queue.ready, &queue.mutex);
    pthread_mutex_unlock(&queue.mutex);
    return dsi_frame_release(&queue.output);
}

uint8_t *mipi_raw_reserve(unsigned ticket, const HD_VIDEO_FRAME *capture)
{
    if (pthread_mutex_trylock(&queue.mutex)) {
        skip();
        return NULL;
    }
    if (!queue.running || queue.stop || !ticket || ticket != output_mipi_ticket())
        goto unavailable;
    if (queue.pending) {
        skip();
        goto unavailable;
    }
    RAW_JOB *job = &queue.jobs[queue.next];
    job->ticket = ticket;
    job->count = capture->count;
    job->timestamp = capture->timestamp;
    return (uint8_t *)job->pixels;
unavailable:
    pthread_mutex_unlock(&queue.mutex);
    return NULL;
}

void mipi_raw_finish(int copy_result)
{
    /* Report an unsuccessful copy through the same ordered worker path as
     * VB and VideoOut failures, outside the capture/calibration locks. */
    RAW_JOB *job = &queue.jobs[queue.next];
    job->copy_failed = copy_result != 0;
    queue.pending = 1;
    pthread_cond_signal(&queue.ready);
    pthread_mutex_unlock(&queue.mutex);
}
