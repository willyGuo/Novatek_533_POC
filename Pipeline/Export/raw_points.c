/* On-demand statistics. Only the RAW worker touches the captured plane. */
#include "raw_points.h"
#include "recording.h"
#include "../Buffer/raw_buffer.h"
#include "../../Device/Shutter/shutter.h"
#include "../../Correction/NUC/nuc.h"

#include <pthread.h>
#include <time.h>

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t changed = PTHREAD_COND_INITIALIZER;
static unsigned serial, pending;
static int busy;
static LIVEVIEW_RAW_POINTS sample;
static const char *failure;

unsigned raw_points_ticket(void)
{
    return __atomic_load_n(&pending, __ATOMIC_ACQUIRE);
}

/* Keep a late frame from satisfying a new request after a timeout. */
static void complete(unsigned ticket, const LIVEVIEW_RAW_POINTS *points, const char *error)
{
    pthread_mutex_lock(&lock);
    if (ticket == raw_points_ticket()) {
        if (points) sample = *points;
        failure = error;
        __atomic_store_n(&pending, 0, __ATOMIC_RELEASE);
        pthread_cond_signal(&changed);
    }
    pthread_mutex_unlock(&lock);
}

void raw_points_cancel(const char *reason)
{
    unsigned ticket = raw_points_ticket();
    if (ticket) complete(ticket, NULL, reason);
}

static const char *unavailable(void)
{
    if (liveview_shutter_calibrating() || liveview_manual_calibration_busy() ||
        liveview_bpr_capture_active()) return "CALIBRATION_BUSY";
    if (gpio_shutter_get_state() != GPIO_SHUTTER_OPEN) return "SHUTTER_NOT_OPEN";
    return NULL;
}

const char *liveview_read_raw_points(LIVEVIEW_RAW_POINTS *result)
{
    struct timespec deadline;
    liveview_control_lock();
    const char *error = !liveview_is_running() || liveview_is_stopping(&g_liveview.stream[0])
        ? "LIVEVIEW_REQUIRED" : unavailable();
    if (error) {
        liveview_control_unlock();
        return error;
    }
    pthread_mutex_lock(&lock);
    if (busy || clock_gettime(CLOCK_REALTIME, &deadline)) {
        pthread_mutex_unlock(&lock);
        liveview_control_unlock();
        return "RAW_POINTS_BUSY";
    }
    deadline.tv_nsec += 250000000L;
    if (deadline.tv_nsec >= 1000000000L) {
        ++deadline.tv_sec;
        deadline.tv_nsec -= 1000000000L;
    }
    busy = 1;
    if (!++serial) ++serial;
    __atomic_store_n(&pending, serial, __ATOMIC_RELEASE);
    liveview_control_unlock();
    while (raw_points_ticket() && !pthread_cond_timedwait(&changed, &lock, &deadline)) {}
    if (raw_points_ticket()) {
        __atomic_store_n(&pending, 0, __ATOMIC_RELEASE);
        error = "RAW_POINTS_TIMEOUT";
    } else {
        error = failure;
        if (!error) *result = sample;
    }
    busy = 0;
    pthread_mutex_unlock(&lock);
    return error;
}

void raw_points_service(unsigned ticket, VIDEO_LIVEVIEW *stream,
    const HD_VIDEO_FRAME *frame, int patched)
{
    if (!ticket || ticket != raw_points_ticket()) return;
    const char *error = unavailable();
    RAW_CPU_READ read;
    if (!error && raw_cpu_open(stream, frame, &read,
            patched ? RAW_CPU_AFTER_BPR : RAW_CPU_READ_DMA) != HD_OK)
        error = "RAW_POINTS_READ_FAILED";
    if (error) {
        complete(ticket, NULL, error);
        return;
    }

    /* Strict comparisons preserve the first occurrence in raster order.
     * Use the active rows, never DMA padding or the sensor telemetry. */
    LIVEVIEW_RAW_POINT low = {0, 0, raw_active_row(&read, 0)[0]}, high = low;
    const unsigned cx = RAW_ACTIVE_W / 2, cy = RAW_ACTIVE_H / 2;
    LIVEVIEW_RAW_POINT center = {cx, cy, raw_active_row(&read, cy)[cx]};
    for (unsigned y = 0; y < RAW_ACTIVE_H; ++y) {
        const uint16_t *row = raw_active_row(&read, y);
        for (unsigned x = 0; x < RAW_ACTIVE_W; ++x) {
            unsigned value = row[x];
            if (value < low.value) low = (LIVEVIEW_RAW_POINT){x, y, value};
            else if (value > high.value) high = (LIVEVIEW_RAW_POINT){x, y, value};
        }
    }
    LIVEVIEW_RAW_POINTS points = {low, high, center,
        stream->corrected_q3 ? 1U << NUC_OUTPUT_FRAC_BITS : 1U};
    if (raw_cpu_read_close(stream, &read) != HD_OK) error = "RAW_POINTS_READ_FAILED";
    if (liveview_is_stopping(stream)) error = "LIVEVIEW_REQUIRED";
    complete(ticket, &points, error);
}
