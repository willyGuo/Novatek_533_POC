#include "output_route.h"
#include "DSI/dsi_output.h"
#include <pthread.h>
#include <stdio.h>

enum { DSI_FAILURE_LIMIT = 30 };

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static struct {
    unsigned submitted, dropped, consecutive_errors;
    HD_RESULT error;
} output;
static int active_route;

int output_route_get(void)
{
    return __atomic_load_n(&active_route, __ATOMIC_ACQUIRE);
}

static void publish(int route)
{
    __atomic_store_n(&active_route, route, __ATOMIC_RELEASE);
}

OUTPUT_ROUTE_STATUS output_route_status(void)
{
    pthread_mutex_lock(&lock);
    OUTPUT_ROUTE_STATUS status = {
        output_route_get(), output.submitted, output.dropped, output.error
    };
    pthread_mutex_unlock(&lock);
    return status;
}

/* A failed hardware stop still owns the frame. A later close failure
 * only retains handles, so the active video route is then UVC. */
static HD_RESULT close_locked(void)
{
    HD_RESULT ret = dsi_output_stop();
    if (!dsi_output_started()) publish(LIVEVIEW_OUTPUT_UVC);
    return ret;
}

HD_RESULT output_route_set(int route)
{
    if (route < LIVEVIEW_OUTPUT_UVC || route > LIVEVIEW_OUTPUT_BOTH) return HD_ERR_NG;
    pthread_mutex_lock(&lock);
    HD_RESULT ret = HD_OK;
    if (route == LIVEVIEW_OUTPUT_UVC || output_route_get() == LIVEVIEW_OUTPUT_UVC) {
        ret = close_locked(); /* also retry a previously interrupted cleanup */
        if (ret == HD_OK && route != LIVEVIEW_OUTPUT_UVC) {
            ret = dsi_output_start();
            if (ret != HD_OK) {
                HD_RESULT cleanup = close_locked();
                if (cleanup != HD_OK) printf("DSI startup cleanup failed=%d\n", cleanup);
            }
        }
    }
    if (ret == HD_OK) {
        output.consecutive_errors = 0;
        publish(route);
    } else {
        printf("DSI route %d failed=%d, active output=%d\n", route, ret, output_route_get());
    }
    output.error = ret;
    pthread_mutex_unlock(&lock);
    return ret;
}

int output_route_push_dsi(const HD_VIDEO_FRAME *frame)
{
    /* Never queue behind a panel reconfiguration or a slow display sink. */
    if (pthread_mutex_trylock(&lock) != 0) return 0;
    if (output_route_get() == LIVEVIEW_OUTPUT_UVC) {
        pthread_mutex_unlock(&lock);
        return 0;
    }
    HD_RESULT ret = dsi_output_push(frame);
    if (ret == HD_OK) {
        ++output.submitted;
        output.consecutive_errors = 0;
        output.error = HD_OK;
    } else {
        ++output.dropped;
        output.error = ret;
        if (++output.consecutive_errors >= DSI_FAILURE_LIMIT) {
            /* USB/CDC is still live. Keep the preferred CFG for an explicit retry. */
            publish(LIVEVIEW_OUTPUT_UVC);
            HD_RESULT cleanup = close_locked();
            printf("DSI delivery failed=%d, falling back to UVC (cleanup=%d)\n", ret, cleanup);
        }
    }
    pthread_mutex_unlock(&lock);
    return ret == HD_OK;
}

HD_RESULT output_route_stop(void)
{
    pthread_mutex_lock(&lock);
    HD_RESULT ret = close_locked();
    if (ret == HD_OK) {
        output.submitted = output.dropped = output.consecutive_errors = 0;
        output.error = HD_OK;
    }
    pthread_mutex_unlock(&lock);
    return ret;
}
