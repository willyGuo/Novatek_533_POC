#include "output_route.h"
#include "DSI/dsi_output.h"
#include "DSI/mipi_raw.h"
#include "../Processing/test_pattern.h"
#include "../../Device/CPLD/cpld.h"
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>

enum { DSI_FAILURE_LIMIT = 30, DSI_STALL_MS = 2000, DSI_MAX_GAP_MS = 1000 };

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t recovery_done = PTHREAD_COND_INITIALIZER;
static struct {
    unsigned submitted, dropped, overruns, restarts, consecutive_errors, generation;
    unsigned recovery_ticket;
    uint64_t full_since_ms, last_full_ms;
    HD_RESULT error;
} output;
static int active_route;
static unsigned active_ticket;

int output_route_get(void)
{
    return __atomic_load_n(&active_route, __ATOMIC_ACQUIRE);
}

unsigned output_mipi_ticket(void)
{
    return __atomic_load_n(&active_ticket, __ATOMIC_ACQUIRE);
}

static void publish(int route, unsigned source)
{
    output.generation += MIPI_GENERATION;
    /* Reserve zero for UVC only, even when the generation wraps. */
    if (!output.generation) output.generation = MIPI_GENERATION;
    unsigned ticket = route == LIVEVIEW_OUTPUT_UVC ? 0 :
                      output.generation | source;
    __atomic_store_n(&active_ticket, ticket, __ATOMIC_RELEASE);
    __atomic_store_n(&active_route, route, __ATOMIC_RELEASE);
}

void output_route_video_changed(void)
{
    pthread_mutex_lock(&lock);
    unsigned ticket = output_mipi_ticket();
    if (ticket && !(ticket & MIPI_SOURCE_MASK))
        publish(output_route_get(), 0);
    pthread_mutex_unlock(&lock);
}

OUTPUT_ROUTE_STATUS output_route_status(void)
{
    pthread_mutex_lock(&lock);
    OUTPUT_ROUTE_STATUS status = {
        output_route_get(), output.submitted, output.dropped, output.overruns, output.restarts, output.error,
        output_mipi_ticket() & MIPI_SOURCE_MASK, mipi_raw_skipped()
    };
    pthread_mutex_unlock(&lock);
    return status;
}

/* Stop scanout before releasing pools. The packer only tries the route
 * lock, so it can always finish while a control request waits for it. */
static HD_RESULT close_locked(void)
{
    output.last_full_ms = 0;
    HD_RESULT ret = dsi_output_stop();
    if (dsi_output_started()) return ret;
    publish(LIVEVIEW_OUTPUT_UVC, 0);
    HD_RESULT worker = mipi_raw_stop();
    return ret == HD_OK ? worker : ret;
}

/* Recovery runs outside both producers. A newer selection, Stop or a
 * successful frame cancels the request before the worker takes the lock. */
static void *recover_output(void *unused)
{
    (void)unused;
    pthread_detach(pthread_self());
    /* Pattern publication takes the pattern lock before the route lock. */
    const int pattern = display_test_pattern_active();
    pthread_mutex_lock(&lock);
    unsigned ticket = output.recovery_ticket;
    if (ticket == output_mipi_ticket() && output.last_full_ms &&
        output.last_full_ms - output.full_since_ms >= DSI_STALL_MS) {
        unsigned source = ticket & MIPI_SOURCE_MASK;
        OUTPUT_ERROR error = {0};
        output.last_full_ms = 0;
        HD_RESULT ret = dsi_output_stop();
        if (ret == HD_OK) ret = dsi_output_start(source != 0, pattern, &error);
        if (ret == HD_OK) {
            ++output.restarts;
            publish(output_route_get(), source);
            printf("DSI restarted after sustained queue overrun (%u)\n", output.restarts);
        } else {
            output.error = ret;
            publish(LIVEVIEW_OUTPUT_UVC, 0);
            /* Retire the packer even if the driver cannot stop scanout.
             * Keep failed HDAL releases for the next Stop or Write. */
            HD_RESULT cleanup = dsi_output_stop();
            HD_RESULT packer = mipi_raw_stop();
            printf("DSI recovery failed: %s (%d), UVC fallback, cleanup=%d packer=%d\n",
                   error.code ? error.code : "DSI_STOP_FAILED", ret, cleanup, packer);
        }
    }
    output.recovery_ticket = 0;
    pthread_cond_broadcast(&recovery_done);
    pthread_mutex_unlock(&lock);
    return NULL;
}

static void queue_full_locked(unsigned ticket)
{
    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now)) return;
    uint64_t ms = (uint64_t)now.tv_sec * 1000 + now.tv_nsec / 1000000;
    /* A long pause in capture is not evidence that LCD0 is stuck. */
    if (!output.last_full_ms || ms - output.last_full_ms > DSI_MAX_GAP_MS)
        output.full_since_ms = ms;
    output.last_full_ms = ms;
    if (output.recovery_ticket || ms - output.full_since_ms < DSI_STALL_MS) return;
    pthread_t worker;
    output.recovery_ticket = ticket;
    if (pthread_create(&worker, NULL, recover_output, NULL)) {
        output.recovery_ticket = 0;
        output.last_full_ms = 0;
        printf("Cannot start DSI recovery worker\n");
    }
}

/* All inputs have identical wire timing and VideoOut geometry. Prepare the
 * new producer before publishing its ticket. Old work can never be submitted
 * after publication, even if a RAW job was still being packed. */
static HD_RESULT select_locked(int route, unsigned source, int opening, int pattern, OUTPUT_ERROR *error)
{
    HD_RESULT ret;
    if (source) {
        ret = mipi_raw_start();
        if (ret != HD_OK) {
            *error = (OUTPUT_ERROR){"MIPI_WORKER_FAILED", ret, 0, 0};
            return ret;
        }
    }
    ret = opening ? dsi_output_start(source != 0, pattern, error)
                  : dsi_output_set_raw(source != 0, pattern, error);
    if (ret != HD_OK) {
        /* A failed open is cleaned up by close_locked() in the caller. */
        if (!opening && source) (void)mipi_raw_stop();
        return ret;
    }
    publish(route, source);
    if (!opening && !source) {
        /* The worker has stopped even if its final VB release failed. The
         * retained reference is retried by the next RAW acquire or Stop. */
        HD_RESULT cleanup = mipi_raw_stop();
        if (cleanup != HD_OK) printf("MIPI RAW release deferred=%d\n", cleanup);
    }
    return HD_OK;
}

HD_RESULT output_route_set(int route, int requested_source, OUTPUT_ERROR *error)
{
    *error = (OUTPUT_ERROR){0};
    if (route < LIVEVIEW_OUTPUT_UVC || route > LIVEVIEW_OUTPUT_BOTH ||
        requested_source < LIVEVIEW_MIPI_VIDEO || requested_source > LIVEVIEW_MIPI_BPR)
        return HD_ERR_NG;
    const unsigned source = route == LIVEVIEW_OUTPUT_UVC ? 0 : (unsigned)requested_source;
    /* Read before taking lock, including a pending RAW-to-pattern switch. */
    const int pattern = display_test_pattern_active();
    pthread_mutex_lock(&lock);
    const int previous = output_route_get();
    const unsigned previous_source = output_mipi_ticket() & MIPI_SOURCE_MASK;
    /* Keep queued frames and delivery errors on an unchanged Write. A failed
     * route is already UVC, so explicitly retrying DSI still opens LCD0. */
    if (previous == route && source == previous_source && route != LIVEVIEW_OUTPUT_UVC) {
        pthread_mutex_unlock(&lock);
        return HD_OK;
    }
    HD_RESULT ret = HD_OK;
    const int switching_dsi = route != LIVEVIEW_OUTPUT_UVC && previous != LIVEVIEW_OUTPUT_UVC;
    if (switching_dsi) {
        if ((source != 0) == (previous_source != 0))
            publish(route, source);
        else
            ret = select_locked(route, source, 0, pattern, error);
    } else {
        ret = close_locked();
        if (ret != HD_OK) {
            *error = (OUTPUT_ERROR){"DSI_STOP_FAILED", ret, 0, 0};
            /* Scanout stopped, but a later release failed. Retry the retained
             * resources before reopening the previous, still-saved route. */
            if (previous != LIVEVIEW_OUTPUT_UVC && !dsi_output_started()) {
                OUTPUT_ERROR restore = {0};
                HD_RESULT retry = close_locked();
                if (retry == HD_OK) retry = select_locked(previous, previous_source, 1, pattern, &restore);
                if (retry != HD_OK) {
                    *error = (OUTPUT_ERROR){"DSI_STOP_RESTORE_FAILED", retry, restore.width, restore.height};
                    ret = retry;
                    (void)close_locked();
                }
            }
        }
        if (ret == HD_OK && route != LIVEVIEW_OUTPUT_UVC) {
            ret = select_locked(route, source, 1, pattern, error);
            if (ret != HD_OK) {
                HD_RESULT cleanup = close_locked();
                if (cleanup != HD_OK) printf("DSI cleanup failed=%d\n", cleanup);
            }
        }
    }
    if (ret != HD_OK)
        printf("DSI switch failed: %s (%d), reported size %ux%u, active route %d\n",
               error->code, error->result, error->width, error->height, output_route_get());
    output.consecutive_errors = 0;
    output.error = ret;
    pthread_mutex_unlock(&lock);
    return ret;
}

static int deliver(const HD_VIDEO_FRAME *frame, unsigned ticket, unsigned pattern, HD_RESULT result)
{
    if (pthread_mutex_trylock(&lock) != 0) return 0;
    if (output_route_get() == LIVEVIEW_OUTPUT_UVC || ticket != output_mipi_ticket()) {
        pthread_mutex_unlock(&lock);
        return 0;
    }
    int queue_full = 0;
    HD_RESULT ret = result == HD_OK ? dsi_output_push(frame, pattern, &queue_full) : result;
    if (!queue_full) output.last_full_ms = 0;
    if (ret == HD_OK) {
        ++output.submitted;
        output.consecutive_errors = 0;
        output.error = HD_OK;
    } else {
        ++output.dropped;
        output.error = ret;
        if (queue_full) {
            /* A nonblocking push found a full queue. Keep the last scanout
             * and offer the next frame without blocking the UVC producer. */
            ++output.overruns;
            output.consecutive_errors = 0;
            queue_full_locked(ticket);
        } else if (++output.consecutive_errors >= DSI_FAILURE_LIMIT) {
            /* The packer can report its own failure. Signal it without
             * waiting here. It retires its last VB reference before exit. */
            publish(LIVEVIEW_OUTPUT_UVC, 0);
            if (ticket & MIPI_SOURCE_MASK) mipi_raw_request_stop();
            HD_RESULT cleanup = dsi_output_stop();
            printf("DSI delivery failed=%d, falling back to UVC (cleanup=%d)\n", ret, cleanup);
        }
    }
    pthread_mutex_unlock(&lock);
    return ret == HD_OK;
}

int output_route_push_dsi(const HD_VIDEO_FRAME *frame, unsigned ticket, unsigned pattern)
{
    return ticket && !(ticket & MIPI_SOURCE_MASK) && deliver(frame, ticket, pattern, HD_OK);
}

int output_route_push_raw(const HD_VIDEO_FRAME *frame, unsigned ticket)
{
    return (ticket & MIPI_SOURCE_MASK) && deliver(frame, ticket, 0, HD_OK);
}

void output_route_raw_failed(unsigned ticket, HD_RESULT error)
{
    if ((ticket & MIPI_SOURCE_MASK) && error != HD_OK) (void)deliver(NULL, ticket, 0, error);
}

void output_route_request_stop(void)
{
    pthread_mutex_lock(&lock);
    /* Invalidate in-flight frames so they cannot rearm the reset timer.
     * Keep scanout buffers until Stop and retry any failed GPIO write there. */
    __atomic_store_n(&active_ticket, 0, __ATOMIC_RELEASE);
    output.last_full_ms = 0;
    (void)cpld_dsi_stop();
    pthread_mutex_unlock(&lock);
}

HD_RESULT output_route_stop(void)
{
    pthread_mutex_lock(&lock);
    output.last_full_ms = 0;
    while (output.recovery_ticket) pthread_cond_wait(&recovery_done, &lock);
    HD_RESULT ret = close_locked();
    if (ret == HD_OK) {
        output.submitted = output.dropped = output.overruns = output.restarts = output.consecutive_errors = 0;
        output.error = HD_OK;
        mipi_raw_reset_stats();
    }
    pthread_mutex_unlock(&lock);
    return ret;
}
