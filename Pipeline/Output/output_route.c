#include "output_route.h"
#include "DSI/dsi_output.h"
#include "DSI/mipi_raw.h"
#include <pthread.h>
#include <stdio.h>

enum { DSI_FAILURE_LIMIT = 30 };

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static struct {
    unsigned submitted, dropped, consecutive_errors, generation;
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
        output_route_get(), output.submitted, output.dropped, output.error,
        output_mipi_ticket() & MIPI_SOURCE_MASK, mipi_raw_skipped()
    };
    pthread_mutex_unlock(&lock);
    return status;
}

/* Stop scanout before releasing pools. The packer only tries the route
 * lock, so it can always finish while a control request waits for it. */
static HD_RESULT close_locked(void)
{
    HD_RESULT ret = dsi_output_stop();
    if (dsi_output_started()) return ret;
    publish(LIVEVIEW_OUTPUT_UVC, 0);
    HD_RESULT worker = mipi_raw_stop();
    return ret == HD_OK ? worker : ret;
}

static HD_RESULT open_locked(int route, unsigned source, OUTPUT_ERROR *error)
{
    HD_RESULT ret = dsi_output_start(source != 0, error);
    if (ret == HD_OK && source) {
        ret = mipi_raw_start();
        if (ret != HD_OK) *error = (OUTPUT_ERROR){"MIPI_WORKER_FAILED", ret, 0, 0};
    }
    if (ret == HD_OK) publish(route, source);
    return ret;
}

HD_RESULT output_route_set(int route, int requested_source, OUTPUT_ERROR *error)
{
    *error = (OUTPUT_ERROR){0};
    if (route < LIVEVIEW_OUTPUT_UVC || route > LIVEVIEW_OUTPUT_BOTH ||
        requested_source < LIVEVIEW_MIPI_VIDEO || requested_source > LIVEVIEW_MIPI_BPR)
        return HD_ERR_NG;
    const unsigned source = route == LIVEVIEW_OUTPUT_UVC ? 0 : (unsigned)requested_source;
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
    if (switching_dsi && (source != 0) == (previous_source != 0)) {
        /* USB toggles and changes within one panel profile keep LCD0 open. */
        publish(route, source);
    } else if (switching_dsi && dsi_output_check_panel(error) != HD_OK) {
        /* Keep scanning out the current profile if the switch cannot start. */
        ret = error->result;
    } else {
        ret = close_locked();
        if (ret != HD_OK) *error = (OUTPUT_ERROR){"DSI_STOP_FAILED", ret, 0, 0};
        if (ret == HD_OK && route != LIVEVIEW_OUTPUT_UVC) {
            ret = open_locked(route, source, error);
            if (ret != HD_OK) {
                HD_RESULT cleanup = close_locked();
                if (cleanup == HD_OK && previous != LIVEVIEW_OUTPUT_UVC) {
                    OUTPUT_ERROR restore = {0};
                    if (open_locked(previous, previous_source, &restore) != HD_OK) {
                        printf("DSI restore failed: %s (%d)\n", restore.code, restore.result);
                        cleanup = close_locked();
                    }
                }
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
    HD_RESULT ret = result == HD_OK ? dsi_output_push(frame, pattern) : result;
    if (ret == HD_OK) {
        ++output.submitted;
        output.consecutive_errors = 0;
        output.error = HD_OK;
    } else {
        ++output.dropped;
        output.error = ret;
        if (++output.consecutive_errors >= DSI_FAILURE_LIMIT) {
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

HD_RESULT output_route_stop(void)
{
    pthread_mutex_lock(&lock);
    HD_RESULT ret = close_locked();
    if (ret == HD_OK) {
        output.submitted = output.dropped = output.consecutive_errors = 0;
        output.error = HD_OK;
        mipi_raw_reset_stats();
    }
    pthread_mutex_unlock(&lock);
    return ret;
}
